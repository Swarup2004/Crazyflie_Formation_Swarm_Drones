# Flight day with two base stations (8 November 2026)

Two Lighthouse base stations hang on two ADJACENT walls. The other two follow
when the aluminium profiles arrive. Only cf1 has a Lighthouse deck, so only cf1
flies. This is test ladder step 3 (one drone, Lighthouse hover) plus the bench
test of step 2.

Run every command from the repo root in the `crazyformation` env:

```bash
conda activate crazyformation
```

## What the software assumes today

- `config/lighthouse.py`, `INSTALLED = {'W': 1, 'S': 2}`: one station on the
  -x wall (W) on channel 1, one on the -y wall (S) on channel 2.
- `config/arena.py`, `FLIGHT_BOX`: every flight stays inside a 2 x 2 m box
  around the arena centre, up to 1.5 m. The geofence is this box. In the
  simulator, two adjacent stations give a good fix in 97 % of this box and
  100 % of the centre 1.5 x 1.5 m (`python -m scripts.lh_coverage`, figure
  `docs/figures/lh_coverage_2bs.png`).
- A sequence whose targets leave the box is refused before takeoff.
- The simulator and the tests still use the final 4-station design. Add
  `--today` to rehearse today's setup.

## The world frame (decide this before you start)

The origin is the floor at the arena centre. Stand there:

1. Face AWAY from one base station (call it A). You are looking along +x.
2. The other base station (B) must be on your RIGHT. That is -y.
3. If B is on your left, swap: call the other one A.

Then A is on the W wall and B on the S wall. Write their channels (shown in
cfclient, or on the back of each base station) into `config/lighthouse.py`:
`INSTALLED = {'W': <channel of A>, 'S': <channel of B>}`.

Mark the floor with tape: the centre cross, a point 1 m along +x, and the
corners of the 2 x 2 m box. Put a 3 x 3 grid of marks at 0.5 m spacing around
the centre for the accuracy check.

## Before going to the lab

- [ ] Charge all batteries.
- [ ] Unit tests pass: `python -m unittest discover -s tests`
- [ ] Rehearse in simulation (no hardware):
  `python -m scripts.run_show --sim --today --only cf1 --sequence hover`
  and the same with `--sequence show`, then `--sequence sync`. All three end
  with `outcome: completed`.
- [ ] Optional, to watch it: `python -m scripts.view3d --sim --today --drones 1`

## In the lab, in this order

Nothing flies until step 8. Each step has a pass rule. Stop at the first step
that fails and fix only that.

| # | Step | Command | Pass if |
|---|---|---|---|
| 1 | Bench: all 3 drones on the one radio, on the table (FR2) | `python -m scripts.bench_link_test --sweep` | 20 Hz or more per drone, loss 2 % or less |
| 2 | Both base stations seen | `python -m scripts.lh_check --uri cf1` | Deck YES, 2 base stations active |
| 3 | Geometry | cfclient, Lighthouse tab, "Manage geometry": origin sample at the centre cross, x-axis sample on the +x mark, then xy-plane and space samples. Then "Save system config" as `config/lighthouse_system.yaml` | The wizard solves with both stations |
| 4 | Write and verify the geometry | `python -m scripts.lh_set_geometry --only cf1` | "geometry written and verified" |
| 5 | Frame check | `python -m scripts.lh_check --uri cf1` with cf1 on the centre cross, then on the +x mark | About (0, 0, 0), then about (1, 0, 0) |
| 6 | Accuracy at the 9 marks (FR1) | `python -m scripts.lh_calibrate verify` | Mean 5 cm or less, worst 10 cm or less |
| 7 | Ground test of the full ground station, nothing flies | `python -m scripts.run_show --ground --only cf1 --sequence hover`, and carry cf1 out of the box once | Telemetry about 20 Hz, age about 50 ms; carrying it out fires the geofence |
| 8 | **Flight 1**: hover 30 s at 0.5 m | `python -m scripts.run_show --real --only cf1 --sequence hover --hold 30` | Completed, hold RMS 5 cm or less, no safety event |
| 9 | **Flight 2**: moves inside the box | `python -m scripts.run_show --real --only cf1 --sequence show` | Completed, no safety event |
| 10 | **Flight 3**: sync moves | `python -m scripts.run_show --real --only cf1 --sequence sync` | Completed, no safety event |
| 11 | Usable volume, carried by hand (optional) | `python -m scripts.lh_volume_map --uri cf1 --seconds 180` | The 2+ stations box covers the flight box |

Put cf1 inside the taped box, nose along +x, before every flight. The pre-flight
check refuses a start outside the box. Every real flight asks for a typed `yes`.
During a flight: SPACE = land, K = cut motors, Ctrl+C = land (twice = cut).

## After the flights

```bash
python -m scripts.analyze_run --hover logs/<stamp>_hover_real_cbf_summary.json
```

```bash
python -m scripts.compare_to_reference --scenario hover logs/*_hover_real_cbf_summary.json
```

The first gives the hover jitter for FR1. The second puts the real numbers next
to the simulation reference for the V-model. Keep the logs folder; every run
wrote a CSV, an events file and a summary.

## If something goes wrong

- **Only 1 base station active:** the drone is outside one station's view, or
  the station is on the wrong channel. Move the drone to the centre; check both
  channels in cfclient.
- **Position jumps or drifts while sitting still:** redo the geometry (step 3).
  A base station that was bumped after the geometry was taken moves the whole
  frame.
- **Position correct but x and y swapped or mirrored:** the x-axis sample was
  not on the +x mark. Redo step 3.
- **Pre-flight says the start is outside the geofence:** the drone is outside
  the taped box, or the frame is not centred. Check with step 5.
- **A run is refused before takeoff ("outside the geofence"):** the sequence
  does not fit the box. With one drone all three sequences fit; more drones
  need all 4 base stations (or a smaller `SHOW_SCALE`).

## When all 4 base stations are up

In `config/lighthouse.py` set `INSTALLED` to all four walls with their
channels, and in `config/arena.py` set `FLIGHT_BOX = None`. Redo the geometry
with all four stations, then `python -m scripts.lh_coverage`.
