# Glossary: every term in the project, in plain English

Read this before presenting. Each entry says what the thing is, and where it
matters, why we use it. Terms are grouped in the order a talk would meet them.

---

## 1. The hardware

**Crazyflie 2.1.** A small quadcopter (about 27 g, 9 cm across) made by Bitcraze
for research. It has its own computer on board that runs the estimator and the
controllers, so it can hold a position by itself once it knows where it is.

**Deck.** An add-on board that plugs on top of a Crazyflie. We use the
**Lighthouse deck**, which has 4 light sensors.

**Lighthouse (positioning system).** The way the drones find out where they are.
It is borrowed from VR headsets (SteamVR).

**Base station.** A box on the wall that sweeps invisible infrared laser lines
across the room many times per second. We have 4. When a sweep passes a sensor
on the deck, the drone notes the exact moment. From the timing it works out the
angle to that base station. With angles to 2 or more base stations whose
positions are known, it can work out its own position. Think of it like a
lighthouse beam: if you know where the lighthouse is and when its beam hits you,
you know which direction you are in.

**Geometry (of the base stations).** Where each base station is and which way it
faces. Every drone needs the same geometry so they all agree on where (0, 0, 0)
is. That is what "one world frame" means. Our script `lh_set_geometry` writes it
to all drones.

**World frame.** The shared coordinate system: an origin (we assume the floor in
the middle of the arena) and x, y, z directions (z up). Every position in the
project is in this frame.

**Calibration (of a base station).** Small correction values that come from the
factory for each base station's lasers. Different from geometry.

**IMU (Inertial Measurement Unit).** The motion sensor chip on the drone: an
accelerometer (measures acceleration) and a gyroscope (measures rotation speed).
It is fast but drifts over time.

**Crazyradio.** The USB radio dongle on the laptop. One dongle talks to all four
drones.

**Channel, address, URI.** All drones share one radio **channel** (80) and data
rate (2 Mbit/s). Each drone has its own **address** (E7E7E7E701 to ...04), like
a house number on one street, so the radio knows who a packet is for. The **URI**
is the full name, for example `radio://0/80/2M/E7E7E7E701`.

**cflib.** Bitcraze's Python library for talking to Crazyflies from a computer.

---

## 2. Estimation: how a drone knows where it is

**State.** Everything you need to describe the drone right now: position,
velocity, and also battery and link quality in our state server.

**Estimator / state estimation.** Combining noisy sensor readings into one best
guess of the state.

**Kalman filter.** The classic estimator. Each step it (1) predicts where the
drone should be now from where it was and how it was moving, then (2) corrects
that prediction with the new measurement, trusting whichever is more reliable.
The result is smoother and more accurate than either alone.

**EKF (Extended Kalman Filter).** The Kalman filter for systems that are not
simple straight-line maths (like a drone rotating in 3D). The Crazyflie runs an
EKF on board that fuses the IMU (fast, drifts) with Lighthouse angles (slower,
does not drift). Key point for the talk: **each drone localizes itself**; the
laptop only receives the answer.

**Estimator settled.** Right after a reset the EKF's guess wanders. We wait until
its uncertainty stops changing and the position stays still for 2 s before
allowing takeoff.

**Jitter.** How much the estimated position wobbles while the drone hovers. We
report the standard deviation over 30 s.

---

## 3. Communication and the ground station

**Ground station (GCS, ground control station).** The laptop program that runs
the whole show: it collects every drone's state, plans, checks safety and sends
commands.

**Centralized star.** The communication shape: every drone talks only to the
ground station, like spokes to a hub. The drones never talk to each other.
Why this is fine for the brief ("communicate with each other"): the ground
station holds all four states and computes each drone's command from all of
them, so each drone already acts on the others' states.

**Peer-to-peer (P2P).** The alternative where drones radio each other directly.
Not needed here; listed as future work.

**Telemetry.** Data coming from the drone to the laptop (position, velocity,
battery). Ours arrives every 50 ms (20 times a second, 20 Hz).

**Hz (hertz).** "Times per second". 20 Hz = every 50 ms.

**Telemetry age.** How old the newest data from a drone is when the ground
station uses it. FR3 asks for at most 50 ms.

**Packet loss.** The share of radio packets that never arrive.

**Latency.** The delay between sending something and it arriving or being
answered.

**Link quality.** A percentage the radio reports: how many packets got through
on the first try.

**State server.** Our module that stores the latest state of every drone with
the time it arrived. Every control cycle takes one consistent "snapshot" of it.

**Swarm manager.** Our module that connects to the drones, runs pre-flight
checks, starts telemetry and sends commands.

**Backend / interface.** The swarm manager and the simulator offer the same set
of functions (connect, take off, send setpoints, land). The rest of the code
cannot tell which one it is talking to. That is how the **same code runs in
simulation and on real drones**.

---

## 4. Flying: commands and control

**Setpoint.** A target sent to the drone: "be at (x, y, z)". We stream a new one
to every drone every 50 ms during formation flight.

**Reference (r).** The point the ground station is moving smoothly along for each
drone; the setpoint sent is based on it.

**Position controller.** The program on the drone that turns "I am here, I should
be there" into motor commands. The Crazyflie uses a **PID** controller: it pushes
harder the further off it is (P), the longer it has been off (I), and the faster
the error is changing (D).

**High-level commander.** A mode on the drone where you say "take off to 0.5 m
over 2.5 s" or "land" and the drone flies that smoothly by itself. We use it for
takeoff and landing.

**Tracking error.** Distance between where the drone actually is and its
setpoint. It grows when the setpoint moves, because the controller lags a little.

**Setpoint lead.** Our fix for that lag: we send the point where the drone should
be a moment from now (0.15 s ahead) instead of where it should be now.

**Watchdog.** A safety timer in the drone's firmware. If it gets no setpoint for
0.5 s it levels out; after 2 s it stops the motors. This is why a drone that
loses the radio link falls, and why we fly low over a net.

**Arming.** Allowing the motors to spin.

---

## 5. Shapes and planning

**Formation / shape.** The arrangement the drones should take. Ours: line,
square, diamond (rhombus), tetrahedron, rotating square.

**Slot.** One position in a shape. A square has 4 slots.

**Tetrahedron.** A 3D triangle pyramid: 3 drones in a triangle at one height, 1
above the triangle's centre. It is our "at least one 3D shape". Nobody is
directly above anybody, so no drone sits in another's downwash.

**Rotating square.** A square whose slots turn slowly (0.25 rad/s) around the
centre: the "dynamic formation" in the brief.

**Transition.** Flying from one shape to the next.

### Hungarian assignment

**Assignment problem.** Before each transition we must decide which drone goes
to which slot. With 4 drones there are 4 x 3 x 2 x 1 = 24 possible pairings.
We want the pairing with the smallest total cost.

**Cost matrix.** A table: one row per drone, one column per slot, each cell =
the cost of sending that drone to that slot. Our cost is the **squared**
distance.

**Hungarian algorithm (Hungarian method, Kuhn 1955; also called Munkres).** A
step-by-step method that finds the cheapest pairing without trying every
possibility. Roughly: subtract the smallest number in each row, then in each
column, so zeros appear; then cover the zeros with as few lines as possible;
if you need as many lines as there are drones, the zeros show the answer;
otherwise adjust the numbers and repeat. You never need to do it by hand: we
call `scipy.optimize.linear_sum_assignment`.

Small example with 3 drones (A, B, C) and 3 slots (1, 2, 3), squared distances:

| | slot 1 | slot 2 | slot 3 |
|---|---|---|---|
| A | 1 | 4 | 9 |
| B | 4 | 1 | 4 |
| C | 9 | 4 | 1 |

Best: A to 1, B to 2, C to 3, total 1 + 1 + 1 = 3. Any other pairing costs more
(for example A to 2, B to 1, C to 3 = 4 + 4 + 1 = 9).

**Why 24 options is easy but we still use it.** 4 drones is tiny, but the method
works the same for 10 or 50, and it is the standard named method the brief asks
for. Our unit test checks it against trying all 24 orderings.

**Why squared distance, not plain distance.** Squaring punishes one very long
move more than several short ones, so the drones share the travel. The bigger
reason is the next entry.

**CAPT (Concurrent Assignment and Planning of Trajectories, Turpin, Michael and
Kumar 2014).** A known result: if you assign by minimum total **squared**
distance and all drones fly **straight lines** that **start and finish at the
same time**, their paths do not cross (as long as starts and goals are not too
close together). So the assignment itself already prevents most collisions. In
our simulated show the CBF never had to act for this reason.

### Trajectories

**Trajectory.** A path plus timing: where the drone should be at every moment.

**Velocity, acceleration, jerk.** Velocity is how fast position changes,
acceleration is how fast velocity changes, **jerk** is how fast acceleration
changes. High jerk feels like a sudden shove.

**Minimum-jerk profile.** A way of moving from A to B that starts and stops
gently (zero speed and zero acceleration at both ends) and is as smooth as
possible in between. Speed rises and falls like a bell curve. Formula:
s(u) = 10u³ − 15u⁴ + 6u⁵, where u goes from 0 to 1 over the move and s is the
fraction of the way done. Human arm reaches follow almost exactly this curve
(Flash and Hogan, 1985).

**Synchronized arrival.** All drones use the same duration T for a transition,
so they all leave and arrive together. T is chosen so the longest move still
respects the limits.

**V_MAX, A_MAX.** Speed limit (0.5 m/s) and acceleration limit (0.6 m/s²).

**Arrival spread.** The time between the first and last drone arriving. FR5 asks
for at most 0.5 s. We count a drone as arrived when it has covered 95 % of its
own path and is within 10 cm of its slot.

**ε_f (epsilon f), FORMATION_TOL.** "Close enough" to the slot: 10 cm.

**Formation accuracy (RMS).** During a 10 s hold, the typical distance between
each drone and its slot. RMS = root mean square: square every error, average,
take the square root. Target 5 cm.

---

## 6. Collision avoidance and safety

**Downwash.** The column of air a drone pushes down. A drone flying under another
gets pushed down and can lose control. That is why the keep-out zone is taller
than it is wide.

**Keep-out ellipsoid.** The zone around each drone that no other drone may enter:
a stretched sphere, 0.15 m sideways (R_XY) and 0.30 m up and down (R_Z). R_Z is
tuned by the downwash test.

**Ellipsoidal distance (the "metric").** One number per pair: divide the sideways
gap by R_XY and the vertical gap by R_Z, then take the length. Below 1 = inside
the keep-out (a breach). 1 = on the edge. 2 = twice as far as needed. Every
"closest pair" number in the slides is this.

**Downwash test.** One drone hovers, a second flies over it at shrinking heights;
we measure how far the lower one is pushed down. The smallest safe gap plus 5 cm
becomes R_Z.

### CBF

**CBF (control barrier function).** A filter between the planner and the drones.
For every pair it computes a number h that is positive when the pair is safely
apart and zero at the edge of the keep-out. It then allows only commands where h
shrinks no faster than γ·h (gamma times h). Far apart, drones may approach fast;
near the edge they must slow down; at the edge they cannot get closer. A pair
that starts safe therefore stays safe forever. This "stays safe forever"
property is called **forward invariance**.

**γ (gamma).** How quickly a pair may approach its boundary (2 per second for
us). Bigger = more aggressive.

**QP (quadratic program).** The small optimization the CBF solves every 50 ms:
"find the velocities closest to what the planner wanted, subject to every
pair's safety rule and the speed limit". "Quadratic" because closeness is
measured by squared differences; the rules are straight-line (linear)
inequalities. Solves in about 0.1 ms with SLSQP.

**SLSQP.** The solver from scipy we use for the QP. You only need the name.

**Why the QP can never get stuck.** Standing still (all velocities zero) always
satisfies every rule when everyone is currently safe. So there is always at
least one answer; if the solver ever fails anyway, we use "stand still".

**Margin (CBF_MARGIN).** The CBF works on the setpoints, not the real bodies, so
it keeps them an extra 10 cm apart to cover tracking error.

**Deadlock and the nudge.** Two drones flying straight at each other would both
stop at the barrier and wait forever. We add a small sideways push (0.15 m/s),
the same rotation for every pair, so they go round each other like a
roundabout. It only changes the planner's wish, not the safety rule, so the
guarantee stays.

**Baseline.** The same system with the CBF switched off (assignment plus straight
lines only). The brief asks us to compare the two.

**Crossing test.** A stress test: assignment off, all four drones fly through the
centre at once. Baseline: collision (closest pair 0.33). With CBF: safe (1.99).
Only ever run in simulation without the CBF.

### Safety monitor

**Supervisory safety monitor.** A separate checker that runs every cycle on the
**measured** positions, independent of the planner and the CBF. On any problem it
lands everyone.

**Geofence.** An invisible box the drones must stay in: the arena shrunk by
0.4 m on each side, ceiling 2.5 m.

**Link timeout.** No telemetry from a drone for 300 ms = link lost.

**Estimate jump.** A position change of more than 25 cm between two samples,
which a real drone cannot do in 50 ms, so the estimate must be broken.

**Tracking check / flyaway.** A drone more than 30 cm from its setpoint for 0.3 s
is not obeying (a "flyaway"). The CBF cannot see this, because it works on
setpoints, so the monitor catches it.

**Land all / hover then land.** The responses. A separation breach freezes
everyone for 1 s, then lands; everything else lands at once.

**E-stop (emergency stop).** Keyboard keys: SPACE lands all, K cuts all motors,
Ctrl+C lands all (twice cuts motors).

**Failsafe.** The general name for "if something fails, end up safe".

**Failure injection.** Deliberately causing a fault to check the failsafe. In the
simulator the fault is real (the link really drops). On real drones we fake it
in the telemetry at the ground station, so the drone stays healthy.

---

## 7. Testing and reporting

**Simulator.** Virtual Crazyflies with simple physics, noise, packet loss,
downwash and the firmware watchdog. A tool to test software, not proof of real
performance.

**Ground mode (`--ground`).** The full ground station on the real radio with real
telemetry, but every motor command is blocked. Week 2.

**Test ladder.** The 7 steps from simulation to the final show, each adding one
risk.

**Unit test.** A small automatic check of one piece of code. We have 32.

**FR / NFR.** Functional requirements (what the system must do, FR1 to FR6) and
non-functional requirements (qualities: responsiveness, accuracy, safety,
robustness, usability, maintainability).

**R1 to R6, Section 5.** The requirement numbers and success criteria in the
problem statement PDF.

**Milestones M1, M2, M3.** The brief's phases: bring-up and characterization,
communication and central state, formation planner.
