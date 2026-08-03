"""SwiFT core — calibration and data acquisition for 6-axis force/torque sensors.

Department of Orthodontics, Pusan National University Dental Hospital.

This module owns everything hardware- and math-related so the web layer
(``app.py``) can stay thin:

    * frame decoding                (decode_frame)
    * pure numeric helpers          (window_average)
    * per-sensor state              (Sensor)
    * background CAN acquisition,
      calibration and measurement   (Acquisition)
    * a virtual-bus simulator       (start_simulator) for hardware-free testing

Design notes vs. the original prototype:
    * bus.recv() runs in a daemon thread with a timeout, so a silent bus never
      blocks the program and a dropped frame never dereferences ``None``.
    * timestamps are ``time.monotonic()`` floats, not re-parsed datetime strings.
    * "connected" means "a frame arrived within CONNECTION_TIMEOUT", which is
      correct even when only force- or only torque-frames are present.
    * the averaged window is exactly [t0 + RECORD_BUFFER, t0 + RECORD_BUFFER +
      RECORD_TIME] measured from the seating moment (t0).
"""

from __future__ import annotations

import csv
import os
import threading
import time
from datetime import datetime

import numpy as np

try:
    import can
except ImportError:  # allow importing helpers/tests without python-can installed
    can = None


# ============================ Configuration =============================
SAVE_PATH           = "data"
NUM_FLOATING_POINT  = 2

CAN_INTERFACE       = "ixxat"
CAN_CHANNEL         = 0
BITRATE             = 1_000_000
RECV_TIMEOUT        = 0.1        # seconds; bounds bus.recv() so it never blocks forever

SAMPLING_RATE       = 0.1        # seconds between logical samples (10 Hz)
CALIBRATION_TIME    = 3.0        # seconds spent estimating offsets
RECORD_BUFFER       = 1.0        # discarded lead-in / lead-out around the window
RECORD_TIME         = 5.0        # averaged measurement window length

NUM_SENSORS         = 4
CONNECTION_TIMEOUT  = 0.5        # seconds since last frame to still count as "connected"

SIM_CHANNEL         = "swift-sim"

# ---- CAN protocol ----
FORCE, TORQUE = 0, 1
ID_TO_IDX = {
    0x1A: (0, FORCE), 0x1B: (0, TORQUE),
    0x2A: (1, FORCE), 0x2B: (1, TORQUE),
    0x3A: (2, FORCE), 0x3B: (2, TORQUE),
    0x4A: (3, FORCE), 0x4B: (3, TORQUE),
}
IDX_TO_ID = {v: k for k, v in ID_TO_IDX.items()}

FORCE_SCALE, FORCE_BIAS = 1 / 1000, 30.0            # N   = raw/1000 - 30
TORQUE_SCALE, TORQUE_BIAS, TORQUE_MILLI = 1 / 100000, 0.3, 1000.0  # mN*m
AXES = ("Fx", "Fy", "Fz", "Tx", "Ty", "Tz")


# ============================ Frame decoding ============================
def _u16(hi: int, lo: int) -> int:
    return (hi << 8) | lo


def decode_frame(can_id: int, data) -> tuple[int, int, tuple[float, float, float]] | None:
    """Decode a CAN frame into ``(sensor_idx, ft, (x, y, z))`` or ``None``.

    ``None`` is returned for unknown ids or short payloads so callers skip them.
    """
    mapping = ID_TO_IDX.get(can_id)
    if mapping is None or len(data) < 6:
        return None
    sensor_idx, ft = mapping
    if ft == FORCE:
        vals = tuple(_u16(data[2 * i], data[2 * i + 1]) * FORCE_SCALE - FORCE_BIAS
                     for i in range(3))
    else:
        vals = tuple((_u16(data[2 * i], data[2 * i + 1]) * TORQUE_SCALE - TORQUE_BIAS)
                     * TORQUE_MILLI for i in range(3))
    return sensor_idx, ft, vals


def encode_frame(ft: int, values) -> bytes:
    """Inverse of :func:`decode_frame` payload, for the simulator."""
    out = bytearray(8)
    for i, v in enumerate(values):
        if ft == FORCE:
            raw = round((v + FORCE_BIAS) / FORCE_SCALE)
        else:
            raw = round((v / TORQUE_MILLI + TORQUE_BIAS) / TORQUE_SCALE)
        raw = max(0, min(0xFFFF, raw))
        out[2 * i] = (raw >> 8) & 0xFF
        out[2 * i + 1] = raw & 0xFF
    return bytes(out)


# ============================ Numeric helper ============================
def window_average(samples, t_start: float, t_end: float):
    """Mean of the (x, y, z) rows whose timestamp lies in ``[t_start, t_end]``.

    ``samples`` is a list of ``(t, x, y, z)`` tuples. Returns a length-3
    ``numpy.ndarray`` or ``None`` when no sample falls inside the window (the
    caller decides how to report an empty window instead of crashing).
    """
    sel = [(x, y, z) for (t, x, y, z) in samples if t_start <= t <= t_end]
    if not sel:
        return None
    return np.asarray(sel, dtype=float).mean(axis=0)


# ============================ Sensor model =============================
class Sensor:
    """Buffers and latest values for one physical sensor. Timestamps are monotonic."""

    def __init__(self, idx: int):
        self.idx = idx
        self.force: list[tuple[float, float, float, float]] = []
        self.torque: list[tuple[float, float, float, float]] = []
        self.latest_force = (0.0, 0.0, 0.0)
        self.latest_torque = (0.0, 0.0, 0.0)
        self.offset_force = np.zeros(3)
        self.offset_torque = np.zeros(3)
        self.last_seen = 0.0  # monotonic time of most recent frame (0 = never)

    def connected(self, now: float) -> bool:
        return self.last_seen > 0 and (now - self.last_seen) <= CONNECTION_TIMEOUT

    def reset_buffers(self):
        self.force.clear()
        self.torque.clear()

    def reset_offsets(self):
        self.offset_force = np.zeros(3)
        self.offset_torque = np.zeros(3)


# ============================ Acquisition ==============================
class Acquisition:
    """Owns the CAN bus, the reader thread, and the measurement state machine.

    States: ``idle -> calibrating -> ready -> recording -> completed`` (and back
    to ``ready``/``recording`` for repeated trials). All bus reads happen on one
    daemon thread; buffers are guarded by a lock.
    """

    STATES = ("idle", "calibrating", "ready", "recording", "completed")

    def __init__(self, simulate: bool = False):
        self.simulate = simulate
        self.sensors = [Sensor(i) for i in range(NUM_SENSORS)]
        self.state = "idle"

        self._bus = None
        self._lock = threading.Lock()
        self._reader: threading.Thread | None = None
        self._sim = None
        self._running = threading.Event()
        self._recording = False
        self._calibrating = False
        self._cal_force = [[] for _ in range(NUM_SENSORS)]
        self._cal_torque = [[] for _ in range(NUM_SENSORS)]
        self._abort = threading.Event()
        self.last_result: dict | None = None
        # True once a calibration has run; offsets then stay valid across many
        # measurements, so finishing/aborting a run returns to "ready", not "idle".
        self._calibrated = False

        # Data are organised as SAVE_PATH/<project>/<case>/. A case accumulates
        # measurements as rows in its summary.csv; the case's variable value is
        # stored as a column so results can later be compared across cases.
        self.project = "project"
        self.case = "case"
        self.variable_name = ""
        self.variable_value = ""
        self.session_dir: str | None = None
        self.meas_count = 0
        self._result_saved = False

    # ---- lifecycle ----
    def start(self):
        """Open the bus and start the reader (and simulator, if requested)."""
        if can is None:
            raise RuntimeError("python-can is not installed")
        if self.simulate:
            self._bus = can.Bus(interface="virtual", channel=SIM_CHANNEL)
            self._sim = start_simulator()
        else:
            self._bus = can.Bus(interface=CAN_INTERFACE, channel=CAN_CHANNEL, bitrate=BITRATE)
        self._running.set()
        self._reader = threading.Thread(target=self._read_loop, name="can-reader", daemon=True)
        self._reader.start()

    def stop(self):
        self._running.clear()
        if self._reader:
            self._reader.join(timeout=1.0)
        if self._sim:
            self._sim.stop()
        if self._bus is not None:
            self._bus.shutdown()
            self._bus = None

    # ---- reader thread ----
    def _read_loop(self):
        while self._running.is_set():
            msg = self._bus.recv(timeout=RECV_TIMEOUT)
            if msg is None:
                continue
            decoded = decode_frame(msg.arbitration_id, msg.data)
            if decoded is None:
                continue
            idx, ft, vals = decoded
            now = time.monotonic()
            sensor = self.sensors[idx]
            with self._lock:
                sensor.last_seen = now
                if self._calibrating:
                    # raw (offset-free) values feed the offset estimate
                    (self._cal_force if ft == FORCE else self._cal_torque)[idx].append(vals)
                v = np.asarray(vals)
                if ft == FORCE:
                    v = v - sensor.offset_force
                    sensor.latest_force = tuple(v)
                    if self._recording:
                        sensor.force.append((now, v[0], v[1], v[2]))
                else:
                    v = v - sensor.offset_torque
                    sensor.latest_torque = tuple(v)
                    if self._recording:
                        sensor.torque.append((now, v[0], v[1], v[2]))

    # ---- session ----
    def set_target(self, project: str, case: str,
                   variable_name: str = "", variable_value: str = "") -> None:
        """Set the project/case/variable used by the next calibration + saves.

        Raises ``ValueError`` for a name :func:`is_valid_name` refuses, so the
        caller can report it. Measuring into a silently altered folder name is
        worse than not measuring at all.
        """
        if not is_valid_name(project) or not is_valid_name(case):
            raise ValueError(f"invalid project/case name: {project!r} / {case!r}")
        self.project = project
        self.case = case
        self.variable_name = (variable_name or "").strip()
        self.variable_value = (variable_value or "").strip()

    def start_session(self) -> str:
        """Resolve the SAVE_PATH/<project>/<case> directory for the next saves.

        The directory is intentionally *not* created here — only its path and
        the running measurement index are established. This way calibrating (or
        just selecting a target) never litters the disk with empty folders; the
        directory is created lazily by :meth:`save` when there is actually data
        to write. Reopening an existing case continues its measurement numbering
        so raw files never collide and summary rows keep accumulating.
        """
        self.session_dir = os.path.join(SAVE_PATH, self.project, self.case)
        self.meas_count = _existing_rows(os.path.join(self.session_dir, "summary.csv"))
        return self.session_dir

    # ---- calibration ----
    def calibrate(self) -> dict:
        """Estimate per-sensor offsets over CALIBRATION_TIME. Blocking (~3 s)."""
        self.start_session()
        with self._lock:
            for s in self.sensors:
                s.reset_offsets()
            self._cal_force = [[] for _ in range(NUM_SENSORS)]
            self._cal_torque = [[] for _ in range(NUM_SENSORS)]
            self._calibrating = True
        self.state = "calibrating"

        time.sleep(CALIBRATION_TIME)

        with self._lock:
            self._calibrating = False
            report = {}
            for i, s in enumerate(self.sensors):
                if self._cal_force[i] and self._cal_torque[i]:
                    s.offset_force = np.mean(self._cal_force[i], axis=0)
                    s.offset_torque = np.mean(self._cal_torque[i], axis=0)
                    report[i] = {
                        "connected": True,
                        "force_offset": s.offset_force.tolist(),
                        "torque_offset": s.offset_torque.tolist(),
                    }
                else:
                    report[i] = {"connected": False}
        # Persist the offsets into the case folder so every calibration is
        # recorded alongside its measurements (appends one timestamped block).
        os.makedirs(self.session_dir, exist_ok=True)
        _append_calibration(os.path.join(self.session_dir, "calibration.csv"), report)
        self._calibrated = True
        self.state = "ready"
        return report

    # ---- measurement ----
    def record(self) -> dict:
        """Record for the full capture window, then average [t0+buffer, t0+buffer+time].

        Blocking (~total capture time). Returns the per-sensor result dict, which
        is also stored in ``self.last_result``.
        """
        with self._lock:
            for s in self.sensors:
                s.reset_buffers()
        self._abort.clear()
        self._result_saved = False
        self.state = "recording"
        t0 = time.monotonic()
        self._recording = True

        deadline = t0 + total_capture_time()
        while time.monotonic() < deadline and not self._abort.is_set():
            time.sleep(0.02)

        self._recording = False
        aborted = self._abort.is_set()

        win_start, win_end = t0 + RECORD_BUFFER, t0 + RECORD_BUFFER + RECORD_TIME
        result = {"aborted": aborted, "sensors": {}}
        with self._lock:
            for i, s in enumerate(self.sensors):
                favg = window_average(s.force, win_start, win_end)
                tavg = window_average(s.torque, win_start, win_end)
                if favg is None and tavg is None:
                    result["sensors"][i] = {"connected": False}
                    continue
                result["sensors"][i] = {
                    "connected": True,
                    "force": favg.tolist() if favg is not None else None,
                    "torque": tavg.tolist() if tavg is not None else None,
                    "samples": len(s.force),
                }
        # An aborted run keeps nothing; if still calibrated, go back to "ready"
        # for another Start. A good run stays "completed" only until save()
        # persists it and returns to "ready".
        if aborted:
            self.state = "ready" if self._calibrated else "idle"
        else:
            self.state = "completed"
        self.last_result = result
        return result

    def abort(self):
        self._abort.set()

    def reset(self) -> None:
        """Abandon the current calibration/session and return to idle.

        Used by "Start New": clears the calibration offsets and result so the
        next experiment must calibrate again from a clean state.
        """
        with self._lock:
            for s in self.sensors:
                s.reset_offsets()
        self._calibrated = False
        self.last_result = None
        self._result_saved = False
        self.session_dir = None
        self.state = "idle"

    # ---- live snapshot for the web layer ----
    def snapshot(self) -> dict:
        now = time.monotonic()
        with self._lock:
            sensors = []
            for s in self.sensors:
                sensors.append({
                    "idx": s.idx,
                    "connected": s.connected(now),
                    "force": [round(float(v), NUM_FLOATING_POINT) for v in s.latest_force],
                    "torque": [round(float(v), NUM_FLOATING_POINT) for v in s.latest_torque],
                })
        return {"state": self.state, "sensors": sensors}

    # ---- persistence ----
    def save(self) -> str:
        """Append the last measurement to the session's summary.csv (idempotent).

        Per-measurement raw logs are written as ``m<NNN>_sensorX_{force,torque}.csv``
        and the windowed average is appended as one row to ``summary.csv`` inside
        the current session directory. Calling twice for the same measurement does
        not duplicate the row.
        """
        if self.session_dir is None:
            self.start_session()
        if self._result_saved or self.last_result is None:
            return self.session_dir

        # Create the directory only now, when there is real data to write.
        os.makedirs(self.session_dir, exist_ok=True)
        self.meas_count += 1
        idx = self.meas_count
        with self._lock:
            for i, s in enumerate(self.sensors, 1):
                if not s.force and not s.torque:
                    continue
                _write_raw(os.path.join(self.session_dir, f"m{idx:03d}_sensor{i}_force.csv"), s.force)
                _write_raw(os.path.join(self.session_dir, f"m{idx:03d}_sensor{i}_torque.csv"), s.torque)

        _append_summary(os.path.join(self.session_dir, "summary.csv"),
                        self.last_result, self.variable_name, self.variable_value)
        self._result_saved = True
        # Calibration stays valid across measurements → back to "ready" for the
        # next Start (calibrate once, record many), not "idle".
        self.state = "ready" if self._calibrated else "idle"
        return self.session_dir


def total_capture_time() -> float:
    return RECORD_BUFFER + RECORD_TIME + RECORD_BUFFER


def _fmt(x: float) -> str:
    return f"{x:.{NUM_FLOATING_POINT}f}"


def _write_raw(path: str, rows) -> None:
    t0 = rows[0][0] if rows else 0.0  # write time relative to the first sample
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "z"])
        for t, x, y, z in rows:
            w.writerow([f"{t - t0:.3f}", _fmt(x), _fmt(y), _fmt(z)])


def _append_summary(path: str, result: dict, var_name: str = "", var_value: str = "") -> None:
    new_file = not os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if new_file:
            header = ["timestamp", var_name or "variable"]
            for i in range(1, NUM_SENSORS + 1):
                header += [f"s{i}_{ax}" for ax in AXES]
            w.writerow(header)
        row = [datetime.now().strftime("%Y-%m-%d %H:%M:%S"), var_value]
        for i in range(NUM_SENSORS):
            info = result["sensors"].get(i, {})
            force = info.get("force") or [None, None, None]
            torque = info.get("torque") or [None, None, None]
            row += [_fmt(v) if v is not None else "" for v in list(force) + list(torque)]
        w.writerow(row)


def _append_calibration(path: str, report: dict) -> None:
    """Append one timestamped block of per-sensor calibration offsets.

    One row per sensor: the estimated zero-offset for each axis (blank for a
    disconnected sensor). Appends so re-calibrating a case keeps the history.
    """
    new_file = not os.path.exists(path)
    ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if new_file:
            w.writerow(["timestamp", "sensor", "connected"]
                       + [f"{ax}_offset" for ax in AXES])
        for i in range(NUM_SENSORS):
            info = report.get(i, {})
            if info.get("connected"):
                offsets = list(info.get("force_offset", [])) + list(info.get("torque_offset", []))
                w.writerow([ts, i + 1, "connected"] + [_fmt(v) for v in offsets])
            else:
                w.writerow([ts, i + 1, "disconnected"] + [""] * len(AXES))


def _existing_rows(path: str) -> int:
    """Number of data rows (excluding header) already in a summary.csv."""
    if not os.path.isfile(path):
        return 0
    with open(path, encoding="utf-8") as f:
        return max(0, sum(1 for _ in f) - 1)


# Path separators, the characters Windows forbids in a filename, and (below)
# control characters. Rejected rather than stripped — see is_valid_name.
_INVALID_NAME_CHARS = frozenset('/\\:*?"<>|')


def is_valid_name(s: str) -> bool:
    """Whether ``s`` can be used verbatim as a project/case folder name.

    Names are *validated, never rewritten*. Rewriting is what breaks this
    application: the Setup tab creates ``<name>`` on disk and shows it in the
    tree, so if a measurement were saved under a sanitised ``<name'>`` instead,
    the data would silently land in a folder the user is not looking at.
    Anything not usable as-is is refused here, at both entry points.

    A leading ``.`` is refused so a name can never be ``.``/``..`` or a hidden
    folder; surrounding whitespace and a trailing ``.`` are refused because the
    browser and Windows respectively strip them, which would reintroduce the
    same created-here/written-there mismatch.
    """
    if not s or s != s.strip() or s.startswith(".") or s.endswith("."):
        return False
    return not any(c in _INVALID_NAME_CHARS or ord(c) < 32 for c in s)


# ============================ Simulator ================================
class _Simulator:
    """Streams synthetic sensor frames onto a virtual CAN bus for testing."""

    def __init__(self):
        self._bus = can.Bus(interface="virtual", channel=SIM_CHANNEL)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="can-sim", daemon=True)

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._bus.shutdown()

    def _run(self):
        phase = 0.0
        while not self._stop.wait(SAMPLING_RATE):
            phase += 0.1
            for sidx in range(NUM_SENSORS):
                fx = 5 * np.sin(phase + sidx)
                fy = 5 * np.cos(phase + sidx)
                fz = 10 + 2 * np.sin(phase * 0.5 + sidx)
                tx = 20 * np.sin(phase + sidx)
                ty = 20 * np.cos(phase + sidx)
                tz = 5 * np.sin(phase * 0.3 + sidx)
                noise = np.random.normal(0, 0.2, 6)
                f = (fx + noise[0], fy + noise[1], fz + noise[2])
                t = (tx + noise[3], ty + noise[4], tz + noise[5])
                self._send(sidx, FORCE, f)
                self._send(sidx, TORQUE, t)

    def _send(self, sidx: int, ft: int, values):
        can_id = IDX_TO_ID[(sidx, ft)]
        msg = can.Message(arbitration_id=can_id, data=encode_frame(ft, values),
                          is_extended_id=False)
        try:
            self._bus.send(msg)
        except can.CanError:
            pass


def start_simulator() -> "_Simulator":
    return _Simulator().start()
