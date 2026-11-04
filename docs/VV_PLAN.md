# Verification and Validation (V&V) plan with quantified tests

RIS-VII final project, Swarup Patil. Version of 3 November 2026.

## 1. What V&V means in this project

- **Verification: did we build it right?** Each requirement is checked against a
  number, with a test that can pass or fail. Done mostly by automated tests and
  simulation, then repeated on the real radio and drones.
- **Validation: did we build the right thing?** The integrated system does what
  the client asked ("make them form shapes without colliding") in the real arena,
  judged against Section 5 of the problem statement, with repeated trials.

Every test below has: an ID, the requirement it checks, **the exact quantity
measured**, a **numeric pass criterion**, the **method** (T = test,
A = analysis, I = inspection, D = demonstration), the **level** where it runs
(Unit, Sim, Ground, Flight), the command that produces the evidence, and the
current result.

## 2. Rules that apply to every test

1. **Pass is decided on the worst case**, not the average. Mean, standard
   deviation and worst value are all reported.
2. **Repetitions:** simulation 20 random seeds (10 for fault tests); hardware
   characterization 3 trials; Section 5 flight metrics 5 trials.
3. **Evidence:** every run writes a timestamped CSV, an events file and a
   summary file to logs/. A result without its log does not count.
4. **Gates:** a step of the test ladder starts only when every test of the step
   before it has passed (Section 5 of this plan).
5. **Targets marked (proposed)** are our proposal; the brief says the final
   targets are fixed after the Milestone 1 characterization (week 2 and 3).

## 3. Test matrix: functional requirements

| ID | Req. | Quantity measured | Pass criterion | M | Level | Evidence (command) | Result so far |
|---|---|---|---|---|---|---|---|
| V1.1 | FR1 | Base station geometry read back from each drone vs the file written | all 4 drones identical, within 1 mm | I/T | Ground | lh_set_geometry | needs base station poses |
| V1.2 | FR1, R1 | Horizontal error at 9 surveyed floor points, after the estimate settles | mean at most 5 cm, max at most 10 cm (proposed) | T | Ground | lh_calibrate verify | week 2 |
| V1.3 | FR1, R1 | Share of samples inside the geofence volume that see at least 2 base stations | at least 95 % | T | Sim, Ground | lh_coverage (sim), lh_volume_map (ground) | sim, planned layout: 100 % see 2+, 90 % good fix, all shape slots good: PASS; ground in week 2 |
| V1.4 | FR1, R1 | Hover jitter: standard deviation of position over 30 s at 0.5 m, per axis | at most 2 cm (proposed) | T | Flight | run_show --sequence hover --hold 30, analyze_run --hover | sim 4.9 mm (only the simulated noise) |
| V2.1 | FR2 | Drones connected over one radio, one channel | 4 of 4 connect within 10 s, in 5 of 5 attempts | T | Ground | swarm_check | week 2 |
| V2.2 | FR2, R2 | Telemetry rate per drone and packet loss, with 1, 2, 3 and 4 drones, 60 s each | at least 20 Hz per drone with 4 drones; loss at most 2 % | T | Ground | bench_link_test --sweep | week 2 |
| V3.1 | FR3 | Age of the oldest drone's state when the control loop uses it, every cycle | 95th percentile at most 50 ms; never above 300 ms except during a detected link loss | T | Sim, Ground, Flight | run_show (summary: telemetry_age_ms) | sim reference worst: show 50 ms, sync and crossing 90 ms, FAIL (findings F2, F4) |
| V4.1 | FR4 | Shapes in the library; slot spacing as ellipsoidal distance (keep-out plus 10 cm margin); slots inside the geofence | at least 4 shapes, 1 of them 3D; every pair above 1; all inside | T/I | Unit | unittest (test_planner) | 5 shapes incl. tetrahedron, PASS |
| V4.2 | FR4, Sec. 5 | Formation accuracy: RMS of distance to slot over a 10 s hold, all drones | at most 5 cm | T | Sim, Flight | run_show, analyze_run | sim worst 3.0 cm over 20 seeds (rotating square), PASS |
| V5.1 | FR5 | Planning time per transition (assignment plus trajectory) | at most 100 ms, worst case | T | Unit, Sim | unittest, run_show | worst 0.31 ms over 80 runs, PASS |
| V5.2 | FR5, R3 | Assignment cost vs brute force over all 24 orderings | equal in 50 of 50 random cases | T | Unit | unittest (test_planner) | 50/50, PASS |
| V5.3 | FR5 | Arrival spread: time between first and last drone covering 95 % of its path and being within 10 cm | at most 0.5 s, worst transition | T | Sim, Flight | run_show summary | sim reference with the Lighthouse model: worst 0.55 s, FAIL (finding F1) |
| V5.4 | R4 | Peak speed and acceleration of planned moves | at most 0.5 m/s and 0.6 m/s² | T/A | Unit | unittest (test_planner) | PASS |
| V6.1 | FR6, Sec. 5 | Smallest ellipsoidal distance between any pair over a whole run (true position in sim, estimate in flight) | at least 1, in every run (0 breaches) | T | Sim, Flight | run_show summary | sim 1.99 worst over 80 runs with CBF, PASS |
| V6.2 | R5 | Same crossing transitions with CBF on vs off (baseline) | CBF on: at least 1; baseline: reported | T | Sim | run_show --sequence cross [--no-cbf] | CBF 1.99, baseline 0.33 (collision); CBF needed, PASS |
| V6.3 | FR6, R6 | Fault detection: injected link loss, low battery, flyaway, estimate jump, Lighthouse loss | detected in 100 % of runs, by the right check | T | Sim, Ground, Flight | run_show --inject KIND:cf2@20 | 50 of 50 in sim, PASS |
| V6.4 | FR6 | Time from detection to land-all command | at most 300 ms (target: same 50 ms cycle) | T | Sim, Ground, Flight | events file: land_all response_ms | 0 ms (same cycle) in all 40, PASS |
| V6.5 | FR6, R6 | Link loss detection delay after the last packet | at most 300 ms timeout + one 50 ms telemetry period | T/A | Sim, Ground | run_show --inject link | 0.35 s worst, PASS |
| V6.6 | FR6 | Geofence: CBF keeps references inside; monitor fires when a drone is outside | reference never outside; monitor fires in 100 % of tests | T | Unit, Ground | unittest; carry a drone out in ground mode | unit PASS; ground in week 2 |
| V6.7 | R6 | E-stop keys: SPACE lands all, K cuts motors | command sent within one 50 ms cycle, 5 of 5 presses | T/D | Ground | run_show --ground, press keys | week 2 |

## 4. Test matrix: non-functional requirements, made measurable

| ID | NFR | Quantity measured | Pass criterion | Level | Result so far |
|---|---|---|---|---|---|
| N1 | Responsiveness | Control loop period; CBF solve time | 20 Hz loop; CBF worst solve at most 25 ms (half a cycle) | Sim, Flight | CBF worst 10.2 ms over 80 runs, PASS |
| N2 | Accuracy | V1.2, V1.4, V4.2 | as listed | Ground, Flight | V4.2 PASS in sim |
| N3 | Safety | Collisions (true distance below 1) across all CBF runs; real breaches in flight | 0 in 80 sim runs; 0 in all flights | Sim, Flight | 0 of 80, PASS |
| N4 | Robustness | Show completion rate under disturbance: 1 % and 5 % packet loss, 5 mm and 15 mm position noise, 20 seeds each | 100 % completed, 0 collisions | Sim | 80 of 80 completed, 0 collisions, PASS (but see F1, F2) |
| N5 | Usability | Commands per test step; keys to stop; automatic pre-flight checks | 1 command per ladder step; 1 key to land all; takeoff refused if any of 5 checks fails | I, Ground | 1 command and 1 key: PASS; refusal demo in week 2 |
| N6 | Maintainability | Automated tests and their run time; where numbers live; code shared by sim and real | at least 30 tests, under 10 s; every number in config/arena.py; one code path | I, Unit | 32 tests in 2 s, PASS |

## 5. Test ladder gates (entry and exit criteria)

| Step | Enter when | Exit (pass) when |
|---|---|---|
| 1 Simulation | always | all unit tests pass; V4 to V6 pass in sim over 20 seeds |
| 2 Bench and ground | step 1 passed | V1.1 to V1.3, V2.1, V2.2, V3.1, V6.3 to V6.7 pass on the real radio |
| 3 One drone hover | step 2 passed; battery at least 3.7 V; estimate settled | V1.4 passes, 3 trials per drone |
| 4 Two drones | step 3 passed for both | V4.2, V5.3, V6.1 pass with 2 drones, 3 trials; downwash test gives R_Z |
| 5 Sync check | step 4 passed | V5.3 passes for parallel and pair moves |
| 6 Four drones | step 5 passed | V4.2, V5.3, V6.1 pass in 5 trials; V6.3 and V6.4 pass for every fault in flight; CBF vs baseline reported |
| 7 Final show | step 6 passed | the live sequence completes once with 0 breaches |

## 6. Findings from the robustness sweep (3 Nov) and actions

The sweep ran the full show 20 times each with different random seeds under 4
conditions, plus 10 runs per fault type (120 runs, all logged).

| ID | Finding | Why | Action |
|---|---|---|---|
| F1 | Arrival spread is 0.50 s nominal (exactly at the limit) and 0.70 s with 15 mm position noise | the arrival check uses single noisy samples, and the 50 ms loop gives 0.05 s resolution | measure real Lighthouse noise in week 2 (V1.2, V1.4); if above 5 mm, require 3 consecutive samples for "arrived" and re-run V5.3 |
| F2 | With 5 % packet loss the state is 90 ms old at the 95th percentile (FR3 limit 50 ms) | each lost packet doubles the age; at 50 ms telemetry there is no slack | V2.2 in week 2 measures the real loss; if above 2 %, raise the telemetry rate to 40 Hz (25 ms) and re-test, or agree an FR3 target that allows one lost packet |
| F3 | A drone that ignores its setpoints (flyaway) cannot be seen by the CBF | the CBF works on the setpoints | fixed: tracking check added, V6.3 now catches flyaways in 10 of 10 runs |

| F5 | Lighthouse loss on one drone: caught in 0.55 s in 10 of 10 runs, but while everyone lands the blind drone drifts; closest pair 1.18 (just outside the keep-out) | with no base station the estimate runs on the IMU and drifts, and the blind drone steers by that estimate | decide with the client: land the blind drone faster than the others, or have the others first climb or move away from it; re-run V6.3 |
| F4 | Telemetry rate per drone is 19.7 Hz in simulation (R2 target 20 Hz), and the state age reaches 90 ms in some 4-drone runs even at 1 % loss | streaming at exactly 20 Hz leaves no margin: any lost packet puts the received rate under 20 Hz | same action as F2: confirm with V2.2 in week 2; if confirmed, stream at 40 Hz |

## 7. Simulation reference and the V-model

Simulation is the reference for every hardware result (the "integration in
simulation" level of the V-model, docs/figures/vmodel.png).

1. `python -m scripts.sim_reference` runs every scenario of the test ladder in
   the simulator over 20 random seeds (5 for hover, 10 per fault) and stores
   mean, standard deviation and worst value of every metric in
   docs/figures/sim_reference.json and docs/SIM_REFERENCE.md.
2. The hardware runs of weeks 2 to 4 produce the same summary files.
3. `python -m scripts.compare_to_reference --scenario show_cbf logs/<runs>_summary.json`
   puts each hardware value next to its simulation value and says whether it
   meets the target and whether it lies inside the simulated range. Both sides
   are computed by the same code (scripts/vv_metrics.py).
4. A hardware value outside the simulated range means the simulator is too
   optimistic for that metric; the report must explain why (for example real
   Lighthouse noise, real radio loss, real downwash).

The replay page (docs/replay/index.html, built by scripts/build_replay_page)
plays the reference runs back for demonstrations.

## 8. Status of the implementation

- **Done and verified in simulation:** ground station (state server, swarm
  manager, planner with Hungarian assignment and synchronized minimum-jerk
  moves, CBF filter, safety monitor), simulator, failure injection, ground mode,
  logging and analysis, 32 automated tests.
- **Ready but not yet run on hardware:** Lighthouse geometry, accuracy and
  volume tools, radio sweep, downwash test, flight runner with pre-flight checks.
- **Blocked on:** the 4 base station poses and 3 more Lighthouse decks.
