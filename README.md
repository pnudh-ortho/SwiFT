<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/logo-dark.png">
  <img alt="SwiFT Logo" src="assets/logo.png">
</picture>

# SwiFT, **S**implified Data Collector **wi**th 6-Axis **F**orce/**T**orque Sensors

**SwiFT** is a lightweight tool for the calibration and data acquisition of 6-axis force/torque sensors, aimed at simplifying and optimizing experimental workflows. This project was developed at the Department of Orthodontics, Pusan National University Dental Hospital.

by Hyeonjin Jo\* and Yongil Kim<sup>+</sup>

\* Graduate Student @School of Dentistry, Pusan National University, Republic of Korea
<sup>+</sup> Professor @Department of Orthodontics, Pusan National University Dental Hospital, Republic of Korea

-----

## What it does

SwiFT reads up to **4 six-axis force/torque sensors** (AFT20-D15) over a CAN bus and
serves a local **web dashboard** (Flask + Socket.IO). From the browser you can:

- see live per-sensor connection status and real-time Force / Torque charts,
- zero the sensors (**calibrate**) and record fixed-length measurement windows,
- organise results into a `project / case` tree on disk,
- and review saved cases as scatter plots and as an average / SD table.

A built-in **simulator** streams synthetic CAN traffic, so the whole application can
be run and evaluated without any hardware attached.

-----

## Prerequisites

1. **Download and install Miniconda**

   * **Option A: Direct download (recommended)**
     Go to the [Miniconda repository](https://repo.anaconda.com/miniconda/) and download the
     installer for your operating system (`.exe` for Windows, `.sh` for Linux, `.pkg` for macOS).

   * **Option B: Command line (Windows)**

     ```bash
     curl https://repo.anaconda.com/miniconda/Miniconda3-latest-Windows-x86_64.exe --output Miniconda3-installer.exe
     ```

   > After downloading, **run the installer** and follow the on-screen instructions.

2. **Set up the Conda environment**

   ```bash
   conda init
   conda create -n SwiFT python=3.12
   conda activate SwiFT
   ```

3. **Install dependencies**

   ```bash
   pip install -r requirements.txt
   ```

4. **CAN hardware driver** — *only for real measurements*

   The default backend is `ixxat`, which requires the vendor **IXXAT VCI driver** to be
   installed on the machine. This is a system driver and is *not* installed by `pip`.
   Skip this step if you only intend to run `--simulate`.

-----

## Running

```bash
chmod +x run.sh        # first time only, on Linux/macOS

./run.sh               # real IXXAT hardware
./run.sh --simulate    # synthetic CAN traffic, no hardware needed
```

`run.sh` activates the `SwiFT` Conda environment and launches `code/app.py`. On Windows,
or in an already-activated environment, run it directly:

```bash
python code/app.py --simulate
```

Then open <http://127.0.0.1:5000>.

| Flag | Default | Meaning |
| :--- | :--- | :--- |
| `--simulate` | off | Use a synthetic virtual CAN bus instead of real hardware |
| `--host` | `127.0.0.1` | Interface to bind |
| `--port` | `5000` | Port to bind |

-----

## Workflow

The sidebar has four views. A normal experiment moves through them in order:
**Setup → Measurement → Result / Statistics**.

### 1. Setup — create the storage tree

Measurements are filed as `data/<project>/<case>/`. A *case* accumulates repeated
measurements as rows in its own `summary.csv`, so cases are the unit you later compare.

![Setup view](assets/ui-setup.png)

Add a project, then add one or more cases under it. The storage tree below shows every
project/case and how many measurement rows each case already holds.

### 2. Measurement — calibrate and record

![Measurement view](assets/ui-measurement.png)

1. Pick the target **Project** and **Case**. Optionally name a **Variable** and its
   **Value** (e.g. `thickness` = `0.5`) — this is stored as a column in `summary.csv`.
   *The target and variable are applied on the next **Calibrate**, not immediately.*
2. **Calibrate** — offsets are averaged over `CALIBRATION_TIME` seconds and subtracted
   from every subsequent reading. They are also appended to `calibration.csv`.
3. Seat the clear aligner over the experimental apparatus, then **Start**.
4. Recording runs automatically for `RECORD_BUFFER + RECORD_TIME + RECORD_BUFFER` seconds
   and auto-saves. Calibration stays valid across measurements, so you can calibrate once
   and record many times.

The reported value is the **average over `[seating + RECORD_BUFFER, seating + RECORD_BUFFER + RECORD_TIME]`** —
the leading and trailing `RECORD_BUFFER` seconds are discarded so only the settled
portion is averaged.

> With `CALIBRATION_TIME = 3`, `RECORD_BUFFER = 1`, `RECORD_TIME = 5`:
> **Calibrate (3 s) → [seat aligner → Start] → discard 1 s → average 5 s → discard 1 s**

**Controls** (buttons, or keyboard shortcuts — shortcuts are active in the Measurement view only):

| Action | Key | Notes |
| :--- | :--- | :--- |
| Calibrate | `R` | Requires a selected project + case |
| Start measurement | `Space` | Blocking for the full capture window |
| Stop | `E` | Aborts the run; nothing is saved |
| Save | `S` | Idempotent; each run is also auto-saved on completion |
| Switch charted sensor | `1`–`4` | Only connected sensors can be selected |
| Start New | — | Drops the calibration, clears the session plot, and returns you to **Setup** |

Calibrate, Start and Save all require a project and case to be selected; they stay
disabled otherwise.

The **Live Sensors** tab charts the selected sensor's Force (Fx/Fy/Fz) and Torque
(Tx/Ty/Tz) traces side by side, on the same fixed ±10 N / ±100 N·mm scales used by the
Result and Statistics views, with a six-tile numeric readout underneath.

The **Results** tab on the same page plots the measurements recorded so far in the
current session, one point per measurement. Note that an aborted (**Stop**) run still
adds a point to this session plot even though nothing was written to disk — only
`summary.csv` is authoritative.

### 3. Result — plot a saved case

![Result view](assets/ui-result.png)

Load any `project / case` and inspect its measurements as Force (N) and Torque (N·mm)
scatter plots, per sensor. Fixed axes: ±10 N and ±100 N·mm.

### 4. Statistics — average and SD

![Statistics view](assets/ui-statistics.png)

The same case as a table, one row per measurement. Untick outlier rows to exclude them;
the **average** and **sample standard deviation** in the footer update live.

-----

## Output layout

```
data/
└── <project>/
    └── <case>/
        ├── summary.csv                  # one row per measurement (the deliverable)
        ├── calibration.csv              # one timestamped block per calibration
        ├── m001_sensor1_force.csv       # raw per-sample logs
        ├── m001_sensor1_torque.csv
        └── ...
```

| File | Columns |
| :--- | :--- |
| `summary.csv` | `timestamp`, `<variable>`, then `s1_Fx … s4_Tz` (24 windowed averages) |
| `calibration.csv` | `timestamp`, `sensor`, `connected`, `Fx_offset … Tz_offset` |
| `m<NNN>_sensorN_force.csv` | `t`, `x`, `y`, `z` — `t` is seconds relative to the first sample |
| `m<NNN>_sensorN_torque.csv` | `t`, `x`, `y`, `z` |

Forces are in **N**, torques in **N·mm**. Selecting a target in the Measurement view does
not touch the disk — the case directory is created on the first **Calibrate**, which also
writes `calibration.csv`.

-----

## Configuration

All acquisition parameters live at the top of `code/swift.py`:

```python
SAVE_PATH          = "data"
NUM_FLOATING_POINT = 2

CAN_INTERFACE      = "ixxat"
CAN_CHANNEL        = 0
BITRATE            = 1_000_000
RECV_TIMEOUT       = 0.1    # bounds bus.recv() so a silent bus never blocks

SAMPLING_RATE      = 0.1    # seconds (10 Hz)
CALIBRATION_TIME   = 3.0    # seconds spent estimating offsets
RECORD_BUFFER      = 1.0    # discarded lead-in / lead-out
RECORD_TIME        = 5.0    # averaged window length

NUM_SENSORS        = 4
CONNECTION_TIMEOUT = 0.5    # a sensor is "connected" if a frame arrived this recently

SIM_CHANNEL        = "swift-sim"   # virtual bus channel used by --simulate
```

`STREAM_HZ` in `code/app.py` (default `25.0`) sets how often the dashboard is pushed a
snapshot; it is independent of the CAN receive rate.

-----

## Project structure

```
code/
├── swift.py            # hardware + math: frame decoding, Sensor, Acquisition, simulator
├── app.py              # Flask + Socket.IO layer: routes, events, background tasks
└── templates/
    └── index.html      # single-page dashboard (no build step, no framework)
run.sh                  # conda activate + launch
requirements.txt
assets/                 # logo and documentation screenshots
data/                   # acquired measurements (git-ignored)
LICENSE
```

`swift.py` owns everything hardware- and math-related; `app.py` stays a thin presentation
layer. All bus reads happen on a single daemon thread, and buffers are guarded by a lock.

### CAN protocol

Each sensor emits two standard-ID frames:

| Sensor | Force ID | Torque ID |
| :--- | :--- | :--- |
| 1 | `0x1A` | `0x1B` |
| 2 | `0x2A` | `0x2B` |
| 3 | `0x3A` | `0x3B` |
| 4 | `0x4A` | `0x4B` |

Each payload carries three big-endian `uint16` values, decoded as:

- **force** — `raw / 1000 − 30` → N
- **torque** — `(raw / 100000 − 0.3) × 1000` → N·mm

### HTTP API

| Route | Method | Purpose |
| :--- | :--- | :--- |
| `/api/tree` | GET | Project → cases tree with per-case row counts |
| `/api/create` | POST | Create an empty `project` (and optional `case`) directory |
| `/api/summary` | GET | Parsed `summary.csv` for `?project=…&case=…` |

Socket.IO events: `calibrate`, `start`, `stop`, `save`, `reset` (client → server);
`snapshot`, `calibrated`, `result`, `results_changed`, `log` (server → client).

-----

## License

See [LICENSE](LICENSE).
