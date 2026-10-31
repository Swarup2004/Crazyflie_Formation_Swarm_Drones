# Centralized Formation Control and Collision-Free Shape Transitions for a Team of Four Nano-Quadrotors under Lighthouse Positioning

**RIS-VII Final Project Report (DRAFT, 31 October 2026)**

Student: Swarup Patil. Client and project manager: Prof. Shashank Tamaskar. Course instructor: Prof. Sunita.

> Draft status: the software is complete and every result in this draft comes from
> the simulator. Hardware results are marked **TBD** and are filled in during
> weeks 2 to 4 (see docs/PLAN.md). Simulation numbers are produced by
> `python -m scripts.make_figures` and stored in docs/figures/sim_results.json.

---

## Abstract

We built a centralized ground control station (GCS) that flies four Crazyflie 2.1
nano-quadrotors in geometric formations inside a Lighthouse-covered indoor arena.
Every drone estimates its own pose with its onboard extended Kalman filter, fusing
Lighthouse sweep angles with its IMU, and streams it to the GCS over one Crazyradio.
The GCS keeps a global state, assigns drones to the slots of the next shape with
the Hungarian algorithm (minimum total squared distance), moves all drones on
synchronized straight-line minimum-jerk paths, and passes the result through a
control barrier function (CBF) safety filter that keeps every pair outside an
ellipsoidal keep-out region elongated against downwash. A separate supervisory
monitor checks separation, geofence, link, battery, estimate jumps and tracking
every cycle and lands all drones on any failure. In simulation the full sequence of
five shapes (including a 3D tetrahedron and a rotating square) completes with
formation errors under 1 cm (3 cm for the rotating square), arrival spread under
0.5 s and planning under 0.1 ms. In a crossing stress test the CBF keeps the
smallest ellipsoidal distance at 1.99 while the unfiltered baseline reaches 0.33,
a collision. Hardware results: **TBD**.

## 1. Introduction

Prof. Tamaskar's problem statement: "We have 4 quadrotors (Crazyflie 2.1) and a
Lighthouse setup. Using both, make the quadrotors communicate with each other, do
the positioning at a central system, and make them form shapes without colliding."

The project brief (docs/RIS7_Problem_Statement_Swarup_Patil.pdf) turns this into a
mathematical problem. For N = 4 drones with positions p_i(t), and a target shape
S = {s_1, ..., s_4} placed with centre c, rotation R and scale k, find an assignment
sigma and trajectories p_i(t) on [0, T] such that:

- **Terminal:** ||p_i(T) - (c + k R s_sigma(i))|| <= eps_f for all i.
- **Safety:** ||E^-1 (p_i(t) - p_j(t))|| >= 1 for all i != j and all t, with
  E = diag(r_xy, r_xy, r_z) and r_z > r_xy (downwash).
- **Workspace:** p_i(t) stays inside the Lighthouse-covered volume W.
- **Dynamic feasibility:** velocity and acceleration limits of the Crazyflie.

The low-level stack (onboard EKF and controllers, Lighthouse, radio drivers) is used
as it is. The contribution is the multi-agent layer on top. Learning-based methods
are out of scope; this keeps the project separate from the student's independent
study on reinforcement learning with Prof. Sandeep Manjanna. Everything here is
classical.

## 2. Requirements

| ID | Requirement | Target | Brief | How it is verified |
|---|---|---|---|---|
| FR1 | Localize all drones in one world frame | 4 drones, 6 x 6 x 6 m arena | R1 | Shared geometry on all drones; static accuracy; volume map |
| FR2 | Command all drones through one radio | 4 drones, 1 radio, 1 channel | R2 | Bench sweep 1 to 4 drones |
| FR3 | Live state of every drone at the GCS | At most 50 ms old | R2 | Telemetry age logged every cycle |
| FR4 | Shape library | 4 shapes, 1 of them 3D | R3 | Line, square, diamond, tetrahedron, plus rotating square |
| FR5 | Assignment and synchronized arrival | Plan in 100 ms, arrival within 0.5 s | R3, R4 | Plan time and arrival spread per transition |
| FR6 | Separation, geofence and failsafe | 0 breaches, land all within 300 ms | R5, R6 | Separation log, failure injection |

Non-functional: responsiveness, accuracy, safety, robustness, usability,
maintainability. Success criteria from the brief (Section 5): formation RMS
<= 5 cm, minimum ellipsoidal distance >= 1, >= 5 transitions through 4 shapes in
>= 5 trials, transition time reported against the baseline, >= 20 Hz per drone,
correct failsafe response in every test.

## 3. Background and related work

**Platform.** Crazyswarm showed that a central computer can fly tens of
Crazyflies from shared positioning with a radio star topology [1]. The Lighthouse
positioning system used here was characterized by Taffanel et al. [2]; the onboard
estimator is an extended Kalman filter derived from Mueller et al. [3].

**Formation control.** Oh, Park and Ahn [4] survey formation control by the kind of
sensing and interaction. Our setup is the position-based, centralized case: every
drone knows its position in a common frame and a central planner commands it.

**Assignment.** The Hungarian method [5] solves the linear assignment problem in
polynomial time. Turpin, Michael and Kumar (CAPT) [6] showed that minimizing the sum
of squared distances, combined with synchronized straight-line trajectories, gives
paths that do not collide when starts and goals are far enough apart. We use exactly
this combination as the nominal planner.

**Smooth trajectories.** Minimum-jerk profiles [7] give zero velocity and zero
acceleration at both ends and are easy to time against speed and acceleration limits.

**Collision avoidance with guarantees.** Control barrier functions [8] turn a safety
set into a linear constraint on the control input, solved as a quadratic program
every cycle. Wang, Ames and Egerstedt [9] applied this to pairs of robots (safety
barrier certificates). Buffered Voronoi cells [10] are the other method the brief
names; each robot stays in its own cell. We chose the CBF because it is a small
centralized QP that fits the star architecture directly, and because the brief's
ellipsoid fits straight into the barrier function.

**Downwash.** Hönig et al. [11] model the downwash zone of a Crazyflie as an
ellipsoid stretched along z, which is the keep-out shape required by the brief.

## 4. System architecture

![architecture](figures/architecture.png)

*Figure 1. Centralized star: one ground station, one radio, four drones that each estimate their own pose.*

- **Drones.** Each Crazyflie runs its onboard EKF (Lighthouse deck + IMU) and its
  position controller. It receives position setpoints and sends its state.
- **Radio.** One Crazyradio, channel 80 at 2 Mbit/s, addresses E7E7E7E701 to
  E7E7E7E704. All four links share the channel; cflib schedules them.
- **GCS modules** (Python, cflib):
  - `gcs/state_server`: latest position, velocity, battery, link quality and
    arrival time per drone; a consistent snapshot per control cycle.
  - `gcs/swarm_manager`: connect, pre-flight checks, telemetry, commands. The
    same interface is implemented by the simulator (`sim/sim_swarm`).
  - `gcs/planner`: shape library, Hungarian assignment, synchronized min-jerk moves,
    CBF safety filter.
  - `gcs/safety`: supervisory monitor and responses.
  - `gcs/mission`: the 20 Hz control loop that ties everything together.

**Why a star through the GCS and not peer-to-peer.** The brief asks every drone to
have the states of the others (R2). In the star, the GCS holds all four states and
computes all commands, so each drone's command is already based on the others'
states. Peer-to-peer broadcast would only be needed for onboard decisions, which
this design does not make. The star also gives one place for logging, one clock for
measuring delays, and one E-stop.

**Command path.** Takeoff and landing use the onboard high-level commander, which
keeps flying on its own if the link drops. Formation flight streams position
setpoints at 20 Hz. A new set of setpoints is computed every cycle from the
measured states, which is what makes the CBF and the monitor closed loop.

## 5. Methods

### 5.1 Localization (FR1)

Four Lighthouse V2 base stations, poses written to every drone with
`scripts/lh_set_geometry.py` (from cfclient's saved system config or from measured
poses in `config/lighthouse.py`). All drones therefore share one world frame. A
drone may take off only if it uses at least 2 base stations, its battery is at least
3.7 V, its estimate has settled (variances converged and position still for 2 s),
and it sits on the floor inside the geofence.

### 5.2 Communication and the state server (FR2, FR3)

Each drone streams position, velocity and battery every 50 ms (as one packet with
the compressed `stateEstimateZ` variables when the firmware has them, otherwise in
two blocks). The state server stamps each packet with the GCS clock on arrival,
so the age of every state is known in every cycle.

### 5.3 Shape library (FR4)

Slots are defined around the origin and placed with centre c, scale k and yaw:
line (any N), square, diamond (rhombus with diagonals 1.6 and 1.0), regular
tetrahedron (edge 1, three drones in a triangle and one above its centre, so no
drone is directly above another), and a rotating square (0.25 rad/s). Default
centre (0, 0, 1.2) m, scale 1.0 m. Every shape is checked before takeoff to keep
all slots outside the keep-out plus margin.

### 5.4 Assignment and synchronized moves (FR5)

The assignment minimizes sum_i ||p_i - s_sigma(i)||^2 with
`scipy.optimize.linear_sum_assignment`. All drones then move on straight lines with
the minimum-jerk profile s(u) = 10u^3 - 15u^4 + 6u^5 and the SAME duration T:

T = max(T_min, 1.875 d_max / v_max, sqrt(5.7735 d_max / a_max))

where d_max is the longest move, so the fastest drone respects the limits and all
drones start and arrive together. Limits: v_max = 0.5 m/s, a_max = 0.6 m/s^2,
T_min = 2 s.

### 5.5 CBF safety filter (R5)

The GCS integrates one reference r_i per drone, r_i <- r_i + u_i dt, and sends it as
the setpoint, so the references follow a single integrator. The nominal input is
u_nom = v_d(t) + K (p_d(t) - r) (feed-forward plus a pull back onto the path,
K = 2 1/s). For every pair, with W = diag(1/a^2, 1/a^2, 1/c^2),
a = r_xy + m, c = r_z + m and margin m = 0.10 m for tracking error:

h_ij = (r_i - r_j)^T W (r_i - r_j) - 1,  dh_ij/dt = 2 (r_i - r_j)^T W (u_i - u_j) >= -gamma h_ij

and for the geofence, per axis, u_ik >= -gamma (r_ik - lo_k) and
-u_ik >= -gamma (hi_k - r_ik). The filter solves

min sum_i ||u_i - u_nom,i||^2 subject to the constraints above and |u| <= v_max

with gamma = 2 1/s (SLSQP, warm path skipped when u_nom already satisfies all
constraints).

**Guarantee.** If all h >= 0 at the start, the constraint keeps them >= 0 (forward
invariance of the safe set). u = 0 always satisfies every constraint inside the safe
set, so the QP is always feasible; if the solver ever fails the filter returns u = 0
(hold), which is safe for the same reason.

**Deadlock.** Two drones flying head on would stop at the barrier. A small sideways
velocity (0.15 m/s, the same rotational direction for every pair) is added to the
nominal input of pairs that are close and closing. It changes only the nominal input,
so the guarantee is unchanged.

**Setpoint lead.** The position controller lags a moving setpoint. The setpoint sent
is r + 0.15 s * u, which removes most of that lag. |0.15 u| <= 7.5 cm is inside the
10 cm margin. The lead is tuned on hardware in week 3.

### 5.6 Supervisory safety (FR6, R6)

Every cycle, on the measured states:

| Check | Trigger | Response |
|---|---|---|
| Separation | ||E^-1 (p_i - p_j)|| < 1 for a pair (r_xy = 0.15 m, r_z = 0.30 m) | hover all 1 s, then land all |
| Geofence | outside the arena shrunk by 0.4 m, ceiling 2.5 m | land all |
| Link | no telemetry for 300 ms | land all |
| Battery | below 3.2 V for 0.5 s (ignores short sags under load) | land all |
| Estimate jump | more than 0.25 m between two samples | land all |
| Tracking | more than 0.30 m from its setpoint for 0.3 s | land all |
| E-stop | SPACE (land all), K (cut motors), Ctrl+C (land all, again: cut) | as named |

The tracking check was added after a simulated flyaway: a drone that ignores its
setpoints is invisible to the CBF (which works on setpoints) and reached another
drone before the geofence. With the tracking check it is caught in under 1 s.

### 5.7 Simulator and failure injection

The simulator implements the swarm manager's interface: second-order tracking of
the setpoint (6 rad/s), 5 mm position noise, 50 ms telemetry with 1 % packet loss,
the firmware's setpoint watchdog (level after 0.5 s, motors off after 2 s), a
simple downwash push, battery drain, and four injectable faults (link loss, low
battery, flyaway, estimate jump). On real drones the same faults are injected in the
telemetry at the GCS, so the monitor's response is tested without harming a drone.
A ground mode (`run_show --ground`) runs the complete GCS on the real radio while
all motor commands are swallowed.

## 6. Implementation

Python 3.11, cflib 0.1.34, numpy, scipy, matplotlib. About 3000 lines including
tests. 32 unit and end-to-end tests run in about 2 s. Every run writes a
timestamped CSV (one row per drone per cycle), an events file and a summary file to
logs/. See README.md for the layout and commands.

## 7. Results

### 7.1 Simulation

**Full shape sequence** (4 drones, CBF on, 10 s hold per shape):

| Transition | Plan time | Planned T | Arrival spread | All within eps_f after | Hold RMS | Min ellipsoid distance |
|---|---|---|---|---|---|---|
| ground to line | 0.04 ms | 11.2 s | 0.45 s | 9.65 s | 0.9 cm | 4.63 |
| line to square | 0.03 ms | 4.2 s | 0.05 s | 3.40 s | 0.9 cm | 4.61 |
| square to diamond | 0.03 ms | 2.4 s | 0.05 s | 1.85 s | 0.9 cm | 5.59 |
| diamond to tetrahedron (3D) | 0.03 ms | 3.8 s | 0.10 s | 3.05 s | 0.8 cm | 3.77 |
| to rotating square | 0.02 ms | 3.5 s | 0.05 s | 2.80 s | 3.0 cm | 3.78 |
| to line | 0.03 ms | 3.0 s | 0.05 s | 2.45 s | 0.9 cm | 5.80 |

Telemetry age at the GCS: mean 42 ms, 95th percentile 40 ms (FR3). The CBF was
never active in this sequence: the assignment alone kept every path conflict free,
as CAPT predicts. The baseline (CBF off) gives the same numbers for this sequence.

![show paths](figures/sim_show_paths.png)

*Figure 2. Paths of the four drones through the full sequence (simulation).*

**Crossing stress test** (assignment off, every drone flies through the centre to
the opposite corner at the same height):

| | CBF on | CBF off (baseline) |
|---|---|---|
| Outcome | completed, 3 of 3 transitions | stopped by the monitor at the first crossing |
| Min ellipsoid distance, measured | 1.93 | 0.93 (breach) |
| Min ellipsoid distance, true | 1.99 | 0.33 (collision) |
| CBF active | 52 of 545 cycles, solve 0.10 ms mean, 0.52 ms max | not used |

![cross compare](figures/sim_cross_compare.png)

*Figure 3. Smallest ellipsoidal distance over time, with and without the CBF.*

The baseline shows why the monitor alone is not enough: it saw the breach at 0.93,
but at a closing speed of about 1 m/s a 15 cm keep-out leaves only about 0.15 s, so
the drones still met. The CBF acts before the boundary, and the sideways nudge made
the four drones pass the centre like a roundabout (Figure 4).

![cross paths](figures/sim_cross_cbf_paths.png)

*Figure 4. Crossing test with the CBF: the drones swirl around the centre.*

**Failure injection** (fault on cf2 at t = 20 s during the show):

| Fault | Detected as | Detection delay | Land command after detection | Min true distance |
|---|---|---|---|---|
| Link loss | link | 0.35 s (300 ms timeout + one telemetry period) | same cycle (< 50 ms) | 4.71 |
| Low battery | battery | 0.55 s (0.5 s filter) | same cycle | 4.71 |
| Flyaway | tracking | 0.85 s | same cycle | 2.60 |
| Estimate jump | jump | 0.10 s | same cycle | 4.71 |

**Downwash test in simulation.** The simulator's downwash model is invented, so this
only shows that the experiment and its analysis work: the lower drone's maximum z
error stays under 5 cm down to a 0.45 m gap, which would give R_Z = 0.50 m.

![downwash](figures/sim_downwash.png)

### 7.2 Ground tests (week 2): TBD

| Measurement | Result |
|---|---|
| Static accuracy, 9 floor points, mean / max error per drone | TBD |
| Usable volume with at least 2 base stations | TBD (figure from lh_volume_map) |
| Radio, 1 / 2 / 3 / 4 drones: rate, loss, ping p95 | TBD (bench_link_test --sweep) |
| Telemetry age during a ground run, mean / p95 | TBD |
| Failsafe detection on the real radio, per fault | TBD |

### 7.3 Flight tests (weeks 3 and 4): TBD

| Section 5 metric | Target | Result |
|---|---|---|
| Formation accuracy, RMS over 10 s hold | <= 5 cm | TBD |
| Minimum ellipsoidal distance, all trials | >= 1 | TBD |
| Transitions per flight, trials | >= 5, >= 5 | TBD |
| Transition time, CBF vs baseline | reported | TBD |
| Per-drone update rate with 4 drones | >= 20 Hz | TBD |
| Failsafe response | correct every time | TBD |
| Hover jitter per drone (30 s) | reported | TBD (simulation: 4.9 / 5.0 / 4.8 mm, which is just the simulated noise) |
| Downwash, chosen R_Z | from experiment | TBD |

## 8. Discussion and limitations

- The CBF's guarantee holds for the references. The drones track the references
  with some error; the 10 cm margin and the tracking monitor cover that, but the
  guarantee for the real positions depends on the tracking error staying below the
  margin. Week 3 measures it.
- A drone that loses the link while streaming setpoints falls back on the firmware
  watchdog: it levels after 0.5 s and cuts its motors after 2 s. The others land.
  Flights are therefore kept low (0.5 to 1.8 m) over the net.
- r_xy = 0.15 m is small (a Crazyflie is about 0.13 m across with propellers). It is
  the client's starting value and is checked together with r_z in the downwash test.
- The simulator is simple on purpose. It is a tool to test the software, not a
  claim about real flight performance.

## 9. Conclusion

TBD after the flight tests.

## References

[1] J. A. Preiss, W. Hönig, G. S. Sukhatme, N. Ayanian, "Crazyswarm: A large nano-quadcopter swarm," ICRA 2017.
[2] A. Taffanel et al., "Lighthouse positioning system: Dataset, accuracy, and precision for UAV research," arXiv:2104.11523, 2021.
[3] M. W. Mueller, M. Hamer, R. D'Andrea, "Fusing ultra-wideband range measurements with accelerometers and rate gyroscopes for quadrocopter state estimation," ICRA 2015.
[4] K.-K. Oh, M.-C. Park, H.-S. Ahn, "A survey of multi-agent formation control," Automatica, 2015.
[5] H. W. Kuhn, "The Hungarian method for the assignment problem," Naval Research Logistics Quarterly, 1955.
[6] M. Turpin, N. Michael, V. Kumar, "CAPT: Concurrent assignment and planning of trajectories for multiple robots," International Journal of Robotics Research, 2014.
[7] T. Flash, N. Hogan, "The coordination of arm movements: an experimentally confirmed mathematical model," Journal of Neuroscience, 1985.
[8] A. D. Ames, X. Xu, J. W. Grizzle, P. Tabuada, "Control barrier function based quadratic programs for safety critical systems," IEEE Transactions on Automatic Control, 2017.
[9] L. Wang, A. D. Ames, M. Egerstedt, "Safety barrier certificates for collisions-free multirobot systems," IEEE Transactions on Robotics, 2017.
[10] D. Zhou, Z. Wang, S. Bandyopadhyay, M. Schwager, "Fast, on-line collision avoidance for dynamic vehicles using buffered Voronoi cells," IEEE Robotics and Automation Letters, 2017.
[11] W. Hönig, J. A. Preiss, T. K. S. Kumar, G. S. Sukhatme, N. Ayanian, "Trajectory planning for quadrotor swarms," IEEE Transactions on Robotics, 2018.

Note: the mid-term report was not in docs/ when this draft was written; its content
(literature review, earlier figures) still has to be merged in.
