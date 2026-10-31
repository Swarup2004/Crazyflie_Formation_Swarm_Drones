# Project plan and check-ins (1 to 30 November 2026)

RIS-VII final project, Swarup Patil. Client: Prof. Shashank Tamaskar. Instructor: Prof. Sunita.

## The idea of the plan

The month is split in two halves.

- **First half: software, then ground testing.** Week 1 finishes and demonstrates
  all the software in simulation. Week 2 tests everything on the real drones while
  they stay on the ground: radio, Lighthouse, telemetry and the whole safety
  layer. Nothing flies in the first half.
- **Second half: flying.** Week 3 flies one and then two drones and measures what
  the configuration still needs (hover jitter, tracking lag, downwash). Week 4 flies
  all four drones, injects failures and repeats the trials for statistics.

The software for all of it is already written and tested in simulation. Each
check-in presents one part of it. If something does not work on the hardware,
only that part is fixed and checked again (see "If something fails" at the end).

## Overview

| Check-in | Date | Theme | Main deliverable |
|---|---|---|---|
| 1 | Fri 6 Nov | Software complete | Architecture, simulation demo, CBF vs baseline in simulation |
| 2 | Fri 13 Nov | Ground testing | Lighthouse accuracy and volume, radio table for 1 to 4 drones, failsafe detection on the real radio |
| 3 | Fri 20 Nov | First flights, 1 and 2 drones | Hover jitter, downwash result (R_Z), 2-drone shapes with the CBF |
| 4 | Fri 27 Nov | Four drones | Full shape sequence, sync check, failure injection, repeated trials |
| Final | Mon 30 Nov | Demonstration and report | Live demo, final report, code and documentation |

## Slides for each check-in

Each deck is a private Claude slides artifact (downloadable as PowerPoint or PDF);
the source of every slide is in docs/slides/<deck>/. Hardware numbers are marked
[__] and are filled in after each week. Share a deck from its Share menu before
sending the link to anyone.

| Check-in | Deck |
|---|---|
| 1, Fri 6 Nov | https://claude.ai/artifact/6XyJF5rZSEJzHebH3UvvZW |
| 2, Fri 13 Nov | https://claude.ai/artifact/YPyDd7o7QAprhNWa2tuhPD |
| 3, Fri 20 Nov | https://claude.ai/artifact/AscmmUv5SzdYqtBgKc4pEr |
| 4, Fri 27 Nov | https://claude.ai/artifact/DK7NMGpDEq39WWy3Kz2Lur |
| Final, Mon 30 Nov | https://claude.ai/artifact/L8VRrnnoBQJTSvqMGfbyHn |

## Week 1 (2 to 6 Nov): software complete

Status on 31 Oct: done in simulation, see the report draft, section 7.

| Task | Done when | Status |
|---|---|---|
| State server, swarm manager on one radio | Real backend and simulator behind one interface | done |
| Shape library: line, square, diamond, tetrahedron, rotating square | Unit tests pass, all slots outside the keep-out | done |
| Hungarian assignment, synchronized min-jerk moves | Matches brute force, planning under 100 ms | done (0.05 ms) |
| CBF safety filter (QP) | Cross test safe with CBF, unsafe without | done |
| Safety monitor, E-stop keys, failure injection | All 4 faults detected and land all in simulation | done |
| Logging and analysis, figures for the report | `make_figures` rebuilds all figures | done |
| Base station poses into `config/lighthouse.py` | Poses received from the lab | **waiting for poses** |
| Assign radio addresses to all 4 drones | `swarm_check` shows cf1 to cf4 | to do on hardware |

Check-in 1 demo: `python -m scripts.run_show --sim --realtime`, then the cross test
with and without the CBF. Show the comparison figure and the test results.

## Week 2 (9 to 13 Nov): ground testing, nothing flies

| Day | Task | Command | Result for the report |
|---|---|---|---|
| Mon | Radio addresses for 4 drones, check decks and batteries | `set_address 4`, `swarm_check` | Table of drones, decks, batteries |
| Mon | Write 4 base station geometry to all drones | `lh_set_geometry` then `lh_check` | Every drone uses at least 2 base stations |
| Tue | Static accuracy at surveyed floor points (9 points, then at 1 m height on a stand) | `lh_calibrate verify` | Mean and max error per drone (R1) |
| Tue | Map the usable volume, carry a drone around low, middle and high | `lh_volume_map --seconds 300` | Top and side view, box with at least 2 base stations (R1) |
| Wed | Radio: 1, 2, 3, 4 drones, 60 s each | `bench_link_test --sweep --seconds 60` | Rate, loss, latency per drone count (R2) |
| Thu | Full ground station on real telemetry | `run_show --ground --sequence show` | Telemetry age and rate during a run (FR3) |
| Thu | Failsafe detection on the real radio | `run_show --ground --inject link:cf2@20` (also battery, flyaway, jump), switch one drone off, carry one out of the fence and next to another | Detection time and land command time per fault (FR6) |
| Fri | E-stop keys, Ctrl+C handling | `run_show --ground`, press SPACE and K | All commands swallowed, events logged |

Check-in 2 shows: accuracy table, volume map, radio table, failsafe table.

## Week 3 (16 to 20 Nov): first flights, one and two drones

Every flight: net closed, someone at the keyboard, battery at least 3.7 V.

| Day | Task | Command | Result |
|---|---|---|---|
| Mon | One drone hover, 30 s, three times | `run_show --real --only cf1 --sequence hover --hold 30` | Hover jitter per axis (R1) |
| Mon | Same for cf2, cf3, cf4 | `--only cf2` and so on | Jitter for every drone |
| Tue | Tracking and setpoint lead: one drone through the show with a line formation | `run_show --real --only cf1 --sequence show` | Tracking error; tune `SETPOINT_LEAD` in `config/arena.py` |
| Wed | Downwash test, gaps 0.9 m down to 0.35 m | `downwash_test --real --only cf1 cf2` | Recommended R_Z, update `config/arena.py` |
| Thu | Two drones, shapes with the CBF | `run_show --real --only cf1 cf2 --sequence show` | Transitions, separation, arrival spread |
| Fri | Two drones, head-on swap with the CBF | `run_show --real --only cf1 cf2 --sequence cross` | CBF on hardware (never run this one without the CBF) |

Check-in 3 shows: hover jitter table, downwash plot and the chosen R_Z, 2-drone videos.

## Week 4 (23 to 27 Nov): four drones

| Day | Task | Command | Result |
|---|---|---|---|
| Mon | Four drones hover, then sync check | `run_show --real --sequence hover`, then `--sequence sync` | Parallel moves, arrival spread (FR5) |
| Tue | Full show, CBF on, 5 trials | `run_show --real --sequence show` | Formation accuracy, separation, transition time (Section 5) |
| Wed | Baseline, CBF off, same show, 5 trials | `run_show --real --sequence show --no-cbf` | Baseline vs CBF table (R5) |
| Thu | Failure injection in flight: link, battery, flyaway, jump (injected in the telemetry at the ground station, so the drone itself stays healthy). A real link loss is only tested on the ground in week 2 (drone switched off), never in flight | `run_show --real --inject link:cf2@40` and so on | Correct response every time (Section 5 failsafe) |
| Fri | Rehearse the final show, fix what is left | | Final video |

Check-in 4 shows: all Section 5 metrics with real numbers, failure videos.

## Final (Mon 30 Nov)

Live demo: full shape sequence with 4 drones (about 2 minutes), then one injected
failure. Submit the final report (docs/report_draft.md filled in), the code
repository and the documentation.

## Hardware still needed

| Item | Needed by | Note |
|---|---|---|
| 3 more Lighthouse decks | Mon 9 Nov | Without them only one drone can be positioned |
| Base station poses (4) | Fri 6 Nov | Or use cfclient's geometry estimation and save the system config |
| 4th flyable Crazyflie | Mon 23 Nov | 3 are flyable now; the software also runs with 3 drones (line shapes) |
| Spare batteries and propellers | Week 3 | Flight time is 5 to 7 minutes per battery |

## If something fails

The software is split so each part can be fixed on its own and checked again
without touching the rest.

| If this fails | Then | Fallback |
|---|---|---|
| Fewer than 4 decks arrive | Run every week with the drones that have decks | 2 or 3 drone shows; line shapes work for any number |
| Radio rate under 20 Hz with 4 drones | Raise `TELEMETRY_PERIOD_MS` to 100 | Lower control rate, slower moves (`V_MAX`) |
| Tracking error too large | Tune `SETPOINT_LEAD`, lower `V_MAX` | Slower show |
| Downwash larger than expected | Raise `R_Z` | Tetrahedron with a larger scale |
| CBF too conservative (drones stop) | Lower `CBF_MARGIN`, raise `DEADLOCK_NUDGE` | Keep assignment-only moves, which were already conflict free in simulation |
| A drone drops on link loss | Expected firmware behaviour (it cuts motors after 2 s without setpoints) | Fly at 0.5 to 1.2 m over the net only |
