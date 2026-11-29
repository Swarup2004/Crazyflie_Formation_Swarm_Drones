# Flight day with two base stations (8 November 2026)

Two Lighthouse base stations hang on two ADJACENT walls. The other two follow
when the aluminium profiles arrive. cf1, cf2 and cf3 all have Lighthouse decks now, but
only cf1 has flown, so cf1 flies first. This is test ladder step 3 (one drone, Lighthouse hover) plus the bench
test of step 2.

Run every command from the repo root in the `crazyformation` env:

```bash
conda activate crazyformation
```

## What the software assumes today

- `config/lighthouse.py`, `INSTALLED = {'N': 1, 'W': 2}`: one station on the
  +y wall (N) on channel 1, one on the -x wall (W) on channel 2.
- `config/arena.py`, `FLIGHT_BOX`: every flight stays inside a 2 x 2 m box
  around the arena centre, up to 1.5 m. The geofence is this box. With the real
  station poses (4 m up), the coverage model uses both stations everywhere in
  the box. It rates about 67 % of the whole box as a good fix. The rest is "weak":
  the corners far from both stations and below 1 m are past the model's 5 m confidence
  range
  (`python -m scripts.lh_coverage`, figure `docs/figures/lh_coverage_2bs.png`).
  On 9 November cf1 read within 0.5 cm at the (+/-1, +/-1) corners by hand. cf1 mostly
  hears only channel 2 at the centre (0, 0), so watch it there.
- A sequence whose targets leave the box is refused before takeoff.
- The simulator and the tests still use the final 4-station design. Add
  `--today` to rehearse today's setup.

## The world frame (recalibrated 10 November)

The soft mat was removed and the stations were re-fixed on 9 November, and on 10 November
the front station (LH1) was swapped for another unit, so older calibrations are void. The new one is in `config/lighthouse_system.yaml`, a copy of
`~/Edu/lab_shared/lighthouse_system.yaml`, and all three drones already hold it. Channel 1
is on the N wall at (-0.06, 2.95, 4.16) and channel 2 is on the W wall at (-2.97, -0.14, 4.10).
It came from 13 floor marks, worst fit 3.8 mm. Both projects use this frame, so a drone needs
no reload between them.

| Axis | Direction |
|---|---|
| +x | to the drone's right |
| +y | forward, the way the nose points |
| z | up |

**The nose always points along +y** (a yaw of 90 degrees). Floor marks are named directly in
these axes, so the old "tape y reversed" rule no longer applies. Stand clear of the lines to
the stations, because a person can block a station.

If a station is moved or bumped, the calibration is void. Run
`python -m scripts.lh_calibrate calibrate --uri cf1` on the marks, then follow "After any
recalibration" in `~/Edu/lab_shared/LAB_STATE.md`.

## Before going to the lab

- [ ] Charge all batteries.
- [ ] Unit tests pass: `python -m unittest discover -s tests`
- [ ] Rehearse in simulation (no hardware):
  `python -m scripts.run_show --sim --today --only cf1 --sequence hover`
  and the same with `--sequence show`, then `--sequence sync`. All three end
  with `outcome: completed`.
- [ ] Optional, to watch it: `python -m scripts.view3d --sim --today --drones 1`

## In the lab, in this order

Nothing flies until step 7. Each step has a pass rule. Stop at the first step
that fails and fix only that.

| # | Step | Command | Pass if |
|---|---|---|---|
| 1 | Bench: all 3 drones on the one radio, on the table (FR2) | `python -m scripts.bench_link_test --sweep` | 20 Hz or more per drone, loss 2 % or less |
| 2 | Both base stations seen | `python -m scripts.lh_check --uri cf1` | Deck YES, 2 base stations active |
| 3 | Check cf1 has the calibration (no flying). Only if not, load it: `python -m scripts.lh_set_geometry --only cf1` | `python -m scripts.lh_set_geometry --dry-run`, then step 4 | Step 4 passes |
| 4 | Frame check | `python -m scripts.lh_check --uri cf1` with cf1 on the centre mark, then on mark (0.5, 0.5) | About (0, 0, 0), then about (0.5, 0.5, 0) |
| 5 | Accuracy at the 9 marks (FR1) | `python -m scripts.lh_calibrate verify --uri cf1` | Mean 5 cm or less, worst 10 cm or less |
| 6 | Ground test of the full ground station, nothing flies | `python -m scripts.run_show --ground --only cf1 --sequence hover`, and carry cf1 out of the box once | Telemetry about 20 Hz, age about 50 ms; carrying it out fires the geofence |
| 6b | **Check flight**: 4 tape marks, dips low over each (confirms the calibration by eye) | `python -m scripts.fly_marks` | Over the right marks, 5 cm or less from target |
| 7 | **Flight 1**: hover 30 s at 0.5 m | `python -m scripts.run_show --real --only cf1 --sequence hover --hold 30` | Completed, hold RMS 5 cm or less, no safety event |
| 8 | **Flight 2**: moves inside the box | `python -m scripts.run_show --real --only cf1 --sequence show` | Completed, no safety event |
| 9 | **Flight 3**: sync moves | `python -m scripts.run_show --real --only cf1 --sequence sync` | Completed, no safety event |
| 10 | Usable volume, carried by hand (optional) | `python -m scripts.lh_volume_map --uri cf1 --seconds 180` | The 2+ stations box covers the flight box |

Put cf1 inside the taped box, nose along +y, before every flight. The pre-flight
check refuses a start outside the box. Every real flight asks for a typed `yes`.
During a flight: SPACE = land, K = cut motors, Ctrl+C = land (twice = cut).

LEDs in `run_show`: all dark in flight. After a safety stop, both front LEDs go solid
red on the drone that caused it, and the other drones return to their normal LEDs.
The red stays on until the next run or a power cycle. A drone that lost its radio link
cannot be told to light up, so a dark drone after a link stop may be the faulty one.

## Three drones: shapes

All three have the 9 November calibration. **cf2 is grounded**, see
`~/Edu/lab_shared/LAB_STATE.md`. Batteries must read 3.4 V or more at rest, and a low pack
gives a short flight. Nose along +y, spots at least 0.5 m apart. These spots are 1 m apart
or more:

| Drone | Floor mark |
|---|---|
| cf1 | (-0.5, -0.5) |
| cf2 | (-0.5, +0.5) |
| cf3 | (+0.5, 0) |

Run in this order. Each step needs the one before it to pass:

```bash
python -m scripts.run_show --ground --only cf1 cf2 cf3 --sequence show --hold 5
```

```bash
python -m scripts.run_show --real --only cf1 cf2 cf3 --sequence hover --hold 10
```

```bash
python -m scripts.run_show --real --only cf1 cf2 cf3 --sequence show --hold 5
```

The show is line, flat triangle, vertical triangle (3D, centre at 0.9 m),
rotating triangle, line, at up to 1.4 m. Sync and cross are not set up for
three drones in this box.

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
- **Position jumps or drifts while sitting still:** reload the file (`python -m scripts.lh_set_geometry --only cf1`). If it
  stays wrong, a station moved, so recalibrate (see the world frame section).
  A base station that was bumped after the calibration moves the whole
  frame.
- **Pre-flight says the start is outside the geofence:** the drone is outside
  the taped box, or the frame is not centred. Check with step 4.
- **A run is refused before takeoff ("outside the geofence"):** the sequence
  does not fit the box. With one drone all three sequences fit; more drones
  need all 4 base stations (or a smaller `SHOW_SCALE`).

## When all 4 base stations are up

In `config/lighthouse.py` set `INSTALLED` to all four walls with their
channels, and in `config/arena.py` set `FLIGHT_BOX = None`. Redo the calibration
with all four stations (`python -m scripts.lh_calibrate calibrate --uri cf1`; the
cfclient geometry wizard stalls on cf1's firmware), then `python -m scripts.lh_coverage`.
