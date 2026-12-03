# Fault-tolerant hover control (PID + RL)

An extension of Crazyformation: keep a Crazyflie hovering when one motor loses part of its
thrust. This is the failure we saw in flight tests (cf1 and cf3 lost lift several times, see
`~/Edu/lab_shared/LAB_STATE.md`).

It starts from the author's own PID + PPO hybrid from a separate project,
[RL-Based-Fault-Tolerant-Control-of-a-Quadrotor](https://github.com/Swarup2004/RL-Based-Fault-Tolerant-Control-of-a-Quadrotor).
It is not taken from the Independent_RL project. Formation planning, the CBF and the safety
monitor stay classical. This module is simulation and offline work until it is proven on a
single drone.

## How it works

- A cascaded PID (position, attitude, motor mixer) runs at 500 Hz and flies the drone as usual.
- A small neural network (PPO policy, 20 inputs, two layers of 256, 4 outputs) runs at 50 Hz and
  adds a correction of up to 30 % of maximum RPM to each motor.
- The network is not told which motor is faulty. It sees position error, velocity, gravity in the
  body frame, body rates, its previous action and the PID's own thrust and torque demands, and
  infers the fault from how the PID is struggling.
- Fault model: one motor's RPM is multiplied by lambda (1 = healthy). Thrust goes with RPM squared,
  so lambda 0.6 means 64 % less thrust on that motor.

## What we added: the fault-aware PID (`ft_pid.py`)

Retraining the original network for our heavier drones (27 to 36 g with the Lighthouse deck)
did not move the survival limit: with the original PID underneath, every controller crashed
once one motor was below about 65 % RPM. The reason is physical, not the network. A quadrotor
with one weak motor cannot hold its heading and stay level at the same time, and the original
PID spends its thrust holding the heading. Two classical changes fix this:

1. **Yaw-last mixer.** When the motor commands do not fit in 0 to max RPM, the yaw torque is
   scaled down first, so thrust, roll and pitch keep full authority. The drone then turns slowly
   about its vertical axis instead of falling.
2. **Yaw-aware tilt.** The original position loop computes roll and pitch as if the heading were
   always 0. Once the drone turns, that tilts it the wrong way. The new loop rotates the desired
   acceleration into the drone's actual heading.

With healthy motors the commands always fit, so it flies exactly like the original PID (tested).
No fault detection is needed: motor saturation itself is the trigger. The RL network was then
fine-tuned on top of this PID (`fa_final.zip`), with the reward changed so that a slow spin about
the vertical axis is not punished.

## Results (simulation, same drones and faults for every controller)

Our drones: mass 27 to 36 g, inertia and thrust spread, fault injected mid-flight on a random
motor, 30 flights per point (`python -m ftc.compare`, figures in `docs/figures/ftc_*.png`).

| One motor at | Thrust lost | Original PID | PID + original RL | Fault-aware PID | Fault-aware PID + RL |
|---|---|---|---|---|---|
| 100 % RPM | 0 % | 0 % crash, 10.4 cm | 0 %, 10.0 cm | 0 %, 10.4 cm | 0 %, 9.4 cm |
| 80 % | 36 % | 0 %, 17.5 cm | 0 %, 10.2 cm | 0 %, 17.5 cm | 0 %, 10.7 cm |
| 70 % | 51 % | 73 %, 43.1 cm | 67 %, 14.1 cm | 23 %, 23.1 cm | 13 %, 13.0 cm |
| 65 % | 58 % | 100 % | 100 % | 50 %, 24.2 cm | 17 %, 13.8 cm |
| 60 % | 64 % | 100 % | 100 % | 87 %, 26.9 cm | 23 %, 14.0 cm |
| 50 % | 75 % | 100 % | 100 % | 100 % | 43 %, 12.8 cm |

Crash = the episode ended early (tilt over 70 degrees, 2 m off, or ground). The cm figure is the
position RMSE over the whole 10 s flight, survivors only.

- On the original project's own test (bare 27 g drone, lambda 0.65 to 0.85, 100 flights):
  original PID 5 % crash, 21.2 cm; PID + original RL 4 %, 10.5 cm (the published result,
  reproduced); fault-aware PID 0 %, 20.4 cm; fault-aware PID + RL 0 %, 10.6 cm.
- Simply retraining the original network for our drones (`ours_final.zip`) gave about the same
  result as the original network. It is kept for the record, but `fa_final.zip` is the model to use.
- One honest cost: at 75 % RPM the fault-aware PID alone survived all 30 flights, and with RL
  27 of 30. The RL gives much better accuracy and far better survival at harder faults, but it
  is not better in every single case.

## Files

| File | What it is |
|---|---|
| `config.py`, `dynamics.py`, `fault_model.py`, `pid_controller.py`, `env.py`, `curriculum.py`, `train.py`, `eval.py`, `visualize.py` | The original project, unchanged except for package imports |
| `original/level_3_severe_fault.zip` | The original trained model |
| `ft_pid.py` | The fault-aware PID and the environment that uses it |
| `ours.py` | Our drones as test and training conditions |
| `retrain.py` | Fine-tunes a model, 8 simulators in parallel (`--base faultaware` for the new PID) |
| `compare.py` | All five controllers on the same drones and faults, plus a fault-severity sweep |
| `video.py` | Side-by-side video, original PID vs fault-aware PID + RL (`docs/videos/ftc_pid_vs_rl.mp4`) |
| `export_c.py` | Writes the policy as plain C (`firmware/ftc_policy.c`) and checks it against Python |
| `models/` | `fa_final.zip` (use this), `ours_final.zip`, and their weights as `.npz` |

## Commands (from the repo root, conda env "crazyformation")

```bash
python -m ftc.eval --model ftc/original/level_3_severe_fault --level 3 --episodes 100
python -m ftc.retrain --base faultaware
python -m ftc.compare
python -m ftc.video
python -m ftc.export_c
python -m unittest tests.test_ftc
```

## Fits on the drone

The C export matches the trained network to 2e-6. Cross-compiled for the Crazyflie's
Cortex-M4 (gcc 13.2, -O2, hard float) it needs 289 KB of flash and 2 KB of RAM; the current
firmware uses about 274 KB of the 1 MB flash. One call is 72 k multiply-adds, run at 50 Hz.

## Not done yet

- No flight on real hardware. Next steps: port the yaw-last mixer and yaw-aware tilt into the
  firmware's PID (small, classical, and testable on its own first), then add the network, then
  a low single-drone hover with an induced fault (for example a cut-down propeller), with the
  safety monitor on.
- The simulator has no motor saturation dynamics beyond a first-order lag, no battery sag and
  no ground effect. Results on hardware will be worse than these numbers.
