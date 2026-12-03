# CLAUDE.md

## Project

- Folder: ~/Edu/Crazyformation
- Course: RIS-VII final project, 80% of the course grade.
- Course instructor: Prof. Sunita.
- Client and project manager: Prof. Shashank Tamaskar.
- Background: docs/ holds the problem statement PDF and the mid-term report PDF. Read both first.
- Problem statement from the client: "We have 4 quadrotors (Crazyflie 2.1) and a Lighthouse setup. Using both, make the quadrotors communicate with each other, do the positioning at a central system, and make them form shapes without colliding."

## Separation from the other project

- ../Independent_RL is a different course: an independent study with Prof. Sandeep Manjanna on MARLAS multi-UAV reinforcement learning. Both projects use the same hardware.
- From it, only reuse hardware setup: the Python environment, cflib connection helpers, radio URIs, Lighthouse geometry, takeoff, hover, land and logging helpers.
- Never copy or import RL code, MARLAS policies, reward functions or trained models from ../Independent_RL.
- Formation planning, assignment, the CBF and the safety monitor stay classical.
- Exception since 3 Dec 2026 (user's decision): `ftc/` holds an RL fault-tolerant hover controller, the user's own
  PID + PPO hybrid (github.com/Swarup2004/RL-Based-Fault-Tolerant-Control-of-a-Quadrotor), fine-tuned for our drones,
  not from Independent_RL. It is a separate extension, trained and tested in simulation first, and never
  part of the formation show until proven on a single drone.
- Never modify anything in ../Independent_RL. Copy files into this repo instead.
- Hardware facts shared by both projects (drone status, firmware, calibration, tape frame) live in ~/Edu/lab_shared/LAB_STATE.md. Read it right before hardware work, and add a line to its Latest status after any flight, calibration, flash or fault, because the chat for the other project reads it too. It is the only thing the two projects share on purpose.

## Architecture (centralized star)

- Each drone runs its own onboard EKF (Extended Kalman Filter), fusing the Lighthouse deck with the IMU (Inertial Measurement Unit).
- The ground station is a laptop running Python and cflib. It talks to all drones through ONE Crazyradio, on one channel, with unique addresses E7E7E7E701 to E7E7E7E704.
- Modules:
  - gcs/state_server: latest position, velocity, battery and link quality per drone.
  - gcs/swarm_manager: connect, send parallel commands (cflib Swarm), broadcast where needed.
  - gcs/planner: shape library, Hungarian assignment minimizing total squared distance, synchronized straight-line moves so all drones arrive together.
  - gcs/planner/cbf: CBF (control barrier function) safety filter on top of the straight-line moves, solved as a small QP at the ground station every cycle. It can be switched off, and "off" is the baseline that the problem statement (R5) asks to compare against.
  - gcs/safety: every cycle, check every pair against an ellipsoid keep-out of 0.15 m sideways and 0.30 m vertical (tuned later by a downwash test). Also check the geofence, a 300 ms link timeout, battery level and an E-stop key. On any failure, hover or land all. This is the last line of defence behind the CBF.
- All numbers (arena, keep-out, limits, timeouts) live in config/arena.py. Base station poses live in config/lighthouse.py.

## Requirements

| ID | Requirement | Target |
|----|-------------|--------|
| FR1 | Localize all drones in one world frame | 4 drones, 6 x 6 x 6 m volume |
| FR2 | Command all drones through one radio | 4 drones, 1 radio, 1 channel |
| FR3 | Live state of every drone at the ground station | Data at most 50 ms old |
| FR4 | Shape library | 4 shapes (line, square, diamond, tetrahedron), 1 of them 3D |
| FR5 | Assignment and synchronized arrival | Plan in 100 ms, all drones arrive within 0.5 s of each other |
| FR6 | Separation, geofence and failsafe | 0 breaches, land all within 300 ms |

NFR1 to NFR6 (qualitative): Responsiveness, Accuracy, Safety, Robustness, Usability, Maintainability.

## Test ladder

1. Simulation with 4 virtual drones
2. Bench: all drones on one radio, measure rate and loss
3. One drone: Lighthouse hover
4. Two drones
5. Sync check: all 4 move in parallel, then the front pair and back pair alternately
6. Four drones: full shape sequence plus failure injection
7. Final show

## Hardware status

- 3 Crazyflie 2.1 are flyable.
- 3 Lighthouse decks (cf1, cf2, cf3), 1 Crazyradio. Addresses E7E7E7E701 to 03 were set on 8 Nov 2026.
- 2 Lighthouse base stations hang on two adjacent walls (7 Nov 2026); the other 2 follow when the aluminium profiles arrive. config/lighthouse.py INSTALLED lists what is up, and config/arena.py FLIGHT_BOX keeps flights in a 2 x 2 m box at the centre until all 4 are up. Simulator and tests use the final 4-station design (config/site.py); add --today to rehearse the lab setup. Flight-day runbook: docs/hardware/FLIGHT_DAY_2BS.md.
- One drone already does takeoff, hover and land with Lighthouse.
- Still needed: 1 more deck, for a 4th drone.
- All three drones hold the 10 Nov 2026 calibration (13 floor marks after the LH1 swap, done from the other project). config/lighthouse_system.yaml is a copy of it, in the frame both projects share, so no reload is needed between them. Stations are on the N (channel 1) and W (channel 2) walls. World axes: x to the drone's right, y forward, z up. The nose always points along +y, yaw 90 degrees (config/arena.py NOSE_YAW_DEG). Floor marks are named directly in these axes.

## Rules

- Every hardware script has a battery check before takeoff, an estimator-settled check, a Ctrl+C handler that lands all drones, and a default height of 0.5 m.
- NEVER send a flight command to real drones without asking me first and waiting for my yes.
- Every run writes a timestamped CSV log to logs/.
- The same planner and safety code runs on sim/ and on real drones.
- Docs use plain student English with no em dashes or en dashes.
- Use the conda env "crazyformation". Run everything from the repo root as `python -m scripts.<name>`. On this Mac /usr/bin/git and /usr/bin/python3 are Xcode stubs that pop up an install dialog, so use the env's own git and python.
- Run the unit tests with `python -m unittest discover -s tests` before any flight session.
