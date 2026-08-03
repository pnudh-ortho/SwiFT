"""SwiFT web dashboard — Flask + Socket.IO.

Thin presentation layer over ``swift.Acquisition``. It:

    * serves the single-page dashboard,
    * pushes a live snapshot (connection status + latest 6-axis values) at
      STREAM_HZ over a WebSocket, decoupled from the CAN receive rate,
    * turns button/keyboard events into calibrate / start / stop / save calls,
      each run on a background task so the server stays responsive.

Run:
    python app.py                # real IXXAT hardware
    python app.py --simulate     # synthetic CAN traffic, no hardware needed
"""

from __future__ import annotations

import argparse
import csv
import os

from flask import Flask, abort, jsonify, render_template, request
from flask_socketio import SocketIO

import swift

STREAM_HZ = 25.0

app = Flask(__name__)
# Re-read index.html on each request so template edits show on a plain refresh.
app.config["TEMPLATES_AUTO_RELOAD"] = True
app.jinja_env.auto_reload = True
socketio = SocketIO(app, async_mode="threading", cors_allowed_origins="*")

acq: swift.Acquisition | None = None
_busy = False  # guards against overlapping calibrate/record runs


# ------------------------------- routes --------------------------------
@app.route("/")
def index():
    return render_template(
        "index.html",
        num_sensors=swift.NUM_SENSORS,
        axes=swift.AXES,
        calibration_time=swift.CALIBRATION_TIME,
        record_buffer=swift.RECORD_BUFFER,
        record_time=swift.RECORD_TIME,
        save_path=swift.SAVE_PATH,
    )


# ----------------------- results-browsing API --------------------------
# Project/case names are validated by swift.is_valid_name — the same rule the
# acquisition layer applies when it resolves the save directory. Keeping a
# second, looser rule here is what let a name pass creation and then be
# rewritten on save, so the measurement went to a different folder.


@app.route("/api/tree")
def api_tree():
    """Project -> cases tree of every directory under SAVE_PATH.

    Cases with a summary.csv report their measurement row count; freshly
    created (empty) projects/cases are included with a row count of 0 so the
    Setup tab and Measurement dropdowns can see them before any data exists.
    """
    root = swift.SAVE_PATH
    out = []
    if os.path.isdir(root):
        for proj in sorted(os.listdir(root)):
            ppath = os.path.join(root, proj)
            if not os.path.isdir(ppath):
                continue
            cases = []
            for case in sorted(os.listdir(ppath)):
                cpath = os.path.join(ppath, case)
                if not os.path.isdir(cpath):
                    continue
                summary = os.path.join(cpath, "summary.csv")
                rows = 0
                if os.path.isfile(summary):
                    with open(summary, encoding="utf-8") as f:
                        rows = max(0, sum(1 for _ in f) - 1)
                cases.append({"name": case, "rows": rows})
            out.append({"name": proj, "cases": cases})
    return jsonify(out)


@app.route("/api/create", methods=["POST"])
def api_create():
    """Create an empty project (or project/case) directory under SAVE_PATH."""
    data = request.get_json(silent=True) or {}
    proj, case = data.get("project", ""), data.get("case", "")
    if not swift.is_valid_name(proj):
        abort(400)
    path = os.path.join(swift.SAVE_PATH, proj)
    if case:
        if not swift.is_valid_name(case):
            abort(400)
        path = os.path.join(path, case)
    os.makedirs(path, exist_ok=True)
    return jsonify({"ok": True})


@app.route("/api/summary")
def api_summary():
    """Return the parsed summary.csv for ?project=..&case=.."""
    proj, case = request.args.get("project", ""), request.args.get("case", "")
    if not (swift.is_valid_name(proj) and swift.is_valid_name(case)):
        abort(400)
    path = os.path.join(swift.SAVE_PATH, proj, case, "summary.csv")
    if not os.path.isfile(path):
        # Empty (freshly created) case with no data yet.
        return jsonify({"project": proj, "case": case, "header": [], "rows": []})
    with open(path, encoding="utf-8") as f:
        reader = list(csv.reader(f))
    return jsonify({
        "project": proj, "case": case,
        "header": reader[0] if reader else [],
        "rows": reader[1:] if len(reader) > 1 else [],
    })


# --------------------------- socket.io events --------------------------
@socketio.on("connect")
def on_connect():
    socketio.emit("snapshot", acq.snapshot())


@socketio.on("calibrate")
def on_calibrate(data=None):
    if data and acq is not None:
        try:
            acq.set_target(data.get("project", ""), data.get("case", ""),
                           data.get("variable_name", ""), data.get("variable_value", ""))
        except ValueError as exc:
            # Refuse the run rather than record into a different folder.
            socketio.emit("log", {"msg": f"Cannot calibrate: {exc}"})
            return
    _run(_do_calibrate)


@socketio.on("start")
def on_start():
    _run(_do_record)


@socketio.on("reset")
def on_reset():
    """Start New: drop calibration/session and return to idle."""
    if acq is not None:
        acq.reset()
        socketio.emit("log", {"msg": "Started a new session. Calibrate to begin."})
        socketio.emit("snapshot", acq.snapshot())


@socketio.on("stop")
def on_stop():
    if acq is not None:
        acq.abort()


@socketio.on("save")
def on_save():
    if acq is None or acq.last_result is None:
        socketio.emit("log", {"msg": "No completed measurement to save yet."})
        return
    directory = acq.save()
    socketio.emit("log", {"msg": f"Saved to {directory}"})
    socketio.emit("results_changed")


# ----------------------------- background ------------------------------
def _run(fn):
    """Run a blocking acquisition step once at a time on a background task."""
    global _busy
    if _busy:
        socketio.emit("log", {"msg": "Busy — a step is already running."})
        return
    _busy = True
    socketio.start_background_task(_guarded, fn)


def _guarded(fn):
    global _busy
    try:
        fn()
    except Exception as exc:  # surface errors to the UI instead of dying silently
        socketio.emit("log", {"msg": f"Error: {exc}"})
    finally:
        _busy = False
        socketio.emit("snapshot", acq.snapshot())


def _do_calibrate():
    socketio.emit("log", {"msg": f"Calibrating for {swift.CALIBRATION_TIME:.0f}s..."})
    report = acq.calibrate()
    connected = sum(1 for v in report.values() if v.get("connected"))
    socketio.emit("calibrated", report)
    socketio.emit("log", {"msg": f"Calibration done. {connected}/{swift.NUM_SENSORS} sensors connected. "
                                 f"Seat the aligner, then Start."})


def _do_record():
    total = swift.total_capture_time()
    socketio.emit("log", {"msg": f"Recording {total:.0f}s "
                                 f"(window = seating+{swift.RECORD_BUFFER:.0f}s ~ "
                                 f"seating+{swift.RECORD_BUFFER + swift.RECORD_TIME:.0f}s)..."})
    result = acq.record()
    socketio.emit("result", result)
    if result["aborted"]:
        socketio.emit("log", {"msg": "Recording aborted by user."})
    else:
        directory = acq.save()
        socketio.emit("log", {"msg": f"Recording complete. Auto-saved to {directory}"})
        socketio.emit("results_changed")


def _stream_loop():
    """Push a snapshot to all clients at STREAM_HZ."""
    interval = 1.0 / STREAM_HZ
    while True:
        socketio.sleep(interval)
        if acq is not None:
            socketio.emit("snapshot", acq.snapshot())


# ------------------------------- main ----------------------------------
def main():
    global acq
    parser = argparse.ArgumentParser(description="SwiFT live dashboard")
    parser.add_argument("--simulate", action="store_true",
                        help="use a synthetic virtual CAN bus (no hardware)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5000)
    args = parser.parse_args()

    acq = swift.Acquisition(simulate=args.simulate)
    acq.start()
    socketio.start_background_task(_stream_loop)
    try:
        socketio.run(app, host=args.host, port=args.port, allow_unsafe_werkzeug=True)
    finally:
        acq.stop()


if __name__ == "__main__":
    main()
