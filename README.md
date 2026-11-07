# Crazyformation

RIS-VII final project (Swarup Patil). Four Crazyflie 2.1 drones, positioned by a
Lighthouse V2 system with 4 base stations, are flown in formations from one
central ground station: shapes, optimal assignment, synchronized moves, a CBF
safety filter against collisions, and a supervisory safety layer.

Client and project manager: Prof. Shashank Tamaskar. Course instructor: Prof. Sunita.

## Setup (once per Mac)

```bash
conda create -y -n crazyformation -c conda-forge python=3.11 libusb git
conda activate crazyformation
pip install -r requirements.txt
python -m scripts.check_setup
```

Run everything from the repo root as `python -m scripts.<name>`.

## Quick start

```bash
python -m unittest discover -s tests             # 49 tests, about 20 s
python -m scripts.run_show --sim                 # full shape show, 4 virtual drones
python -m scripts.run_show --sim --sequence cross --no-cbf   # what happens without the CBF
python -m scripts.make_figures                   # rebuild docs/figures
```

## 3D view

```bash
python -m scripts.view3d --sim                                   # fly it yourself: Take off, pick shapes, Land
python -m scripts.view3d --sim --sequence cross --no-cbf         # see why the CBF is needed
python -m scripts.view3d --sim --inject lighthouse:cf2@20        # failure injection
python -m scripts.view3d --replay logs/<run>_summary.json        # replay any logged run
python -m scripts.view3d --replay logs/<run>_summary.json --save show_3d.gif
```

Shows the 6 x 6 x 6 m cage, the geofence, the 4 base stations with their fields of
view, drones with trails, setpoints (x) and slots (rings), the Lighthouse fix of
every drone and the closest pair over time. Controls: Play/Pause (freezes the
simulation clock), a timeline to look back, speed 0.5x to 4x, Take off / Reset, shape
buttons and Land, a CBF on/off switch, and fault buttons for a chosen drone. With
`--sequence show` (or `run_show --sim --view`) the run is scripted instead.

## Today's lab setup

Until all 4 base stations are mounted, `config/lighthouse.py` (`INSTALLED`) lists the
two that are up and `config/arena.py` (`FLIGHT_BOX`) keeps every flight in a 2 x 2 m
box at the centre. The simulator and the tests still use the final design; add
`--today` to `run_show --sim` or `view3d --sim` to rehearse the lab setup. Runbook for
the first flights: [docs/hardware/FLIGHT_DAY_2BS.md](docs/hardware/FLIGHT_DAY_2BS.md).

## Test ladder and the script for each step

| Step | What | Command |
|---|---|---|
| 1 | Simulation, 4 virtual drones | `python -m scripts.run_show --sim [--sequence show/sync/cross] [--inject link:cf2@25]` |
| 2 | Bench: all drones on one radio | `python -m scripts.bench_link_test --sweep` |
| 2 | Ground test of the full GCS, nothing flies | `python -m scripts.run_show --ground --inject link:cf2@20` |
| 3 | One drone, Lighthouse hover | `python -m scripts.run_show --real --only cf1 --sequence hover --hold 30` |
| 4 | Two drones | `python -m scripts.run_show --real --only cf1 cf2 --sequence show` |
| 5 | Sync check | `python -m scripts.run_show --real --sequence sync` |
| 6 | Four drones, shapes and failure injection | `python -m scripts.run_show --real --sequence show --inject flyaway:cf3@40` |
| 7 | Final show | `python -m scripts.run_show --real --sequence show` |

Lighthouse and characterization tools: `lh_set_geometry` (4 base stations to all
drones), `lh_check`, `lh_calibrate verify` (static accuracy), `lh_volume_map`
(usable volume), `downwash_test` (sets R_Z), `analyze_run` (metrics and figures).

Every real flight asks for `yes` before takeoff. During a flight: SPACE = land
all, K = cut motors, Ctrl+C = land all (again = cut motors).

## Layout

| Folder | Contents |
|---|---|
| `config/` | `arena.py` (every number: arena, keep-out, limits, timeouts), `lighthouse.py` (base station poses), `drones.py` (radio addresses) |
| `gcs/` | `state_server`, `swarm_manager`, `planner/` (shapes, assignment, trajectory, cbf), `safety`, `mission`, `faults`, `keyboard`, `run_log` |
| `sim/` | Virtual Crazyflies behind the same interface as the real swarm |
| `scripts/` | Hardware tools, the show runner, analysis |
| `tests/` | Unit and end-to-end simulation tests |
| `docs/` | Problem statement, plan, report draft, check-in slides, figures |
| `logs/` | Every run writes timestamped CSV, events and summary files here |

Hardware setup scripts were copied from the independent study repo (hardware
only, no RL code). See CLAUDE.md for the rules of this project.
