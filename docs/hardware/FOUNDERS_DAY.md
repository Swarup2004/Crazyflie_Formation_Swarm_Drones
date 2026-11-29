# Founder's Day demo, 20 Nov 2026

The 9 Nov shape show with 3 drones, plus the deck. If the drones misbehave, switch to the
simulation (plan B) and keep talking. Nothing here is new code.

## Now (about 5 hours before)

1. Put all three drones and spare batteries on charge now. A full show needs about 4.1 V at
   rest. On 10 Nov all three ended low (cf2 3.49 V at rest).
2. Check the two base stations are on, in the same spots, and that nobody moved or bumped them.
   If one was moved, the calibration is void: do not fly, use plan B.
3. Tape the three start marks inside the 2 x 2 m box, nose of each drone along +y (toward the
   front wall station, LH1):
   - cf1 at (-0.5, -0.5)
   - cf2 at (+0.5, 0)
   - cf3 at (-0.5, +0.5)
4. Close cfclient and anything from the other project that uses the radio. Plug the
   Crazyradio straight into the laptop.

## Rehearsal (2 to 3 hours before, after charging)

Run from the repo:

```bash
cd ~/Edu/Crazyformation
conda activate crazyformation
python -m unittest discover -s tests
```

Ground checks, nothing flies:

```bash
python -m scripts.swarm_check
python -m scripts.run_show --ground --only cf1 cf2 cf3 --sequence show --hold 5
```

swarm_check must show every drone linked, deck found, **both** stations seen, sensible
position. If a drone hears only one station, turn it slightly or move it 10 cm and check again
(LH1 straight ahead of the nose is the weak case, see LAB_STATE 10 Nov).

Then one real rehearsal of the show (you type `yes` at the prompt):

```bash
python -m scripts.run_show --real --only cf1 cf2 cf3 --sequence show --hold 5
```

Recharge after the rehearsal so the batteries are full for the real demo.

## The demo itself

1. Slides 1 to 10, then slide 11 "Live demo".
2. Drones on their marks, everyone outside the box and out of the line between the wall
   stations and the drones.
3. Run the same show command and type `yes`. About 45 s in the air.
4. Keys during flight: **SPACE or L = land all**, **K = cut all motors** (only if a drone is
   about to hit something), Ctrl+C = land all.
5. If the run stops with `no telemetry` and a drone keeps hovering, its link dropped:

```bash
python -m scripts.land_now cf2
```

(use that drone's name, then type yes).

## Plan B, if hardware will not cooperate

Do not fight the hardware in front of the audience. Any of these works without the radio:

- Play the videos in `docs/videos/`: `sim_show_3drones_lab.mp4` (the same show),
  `sim_show_4drones.mp4` (4 drones, tetrahedron), `sim_cross_cbf_off_vs_on.mp4` (what the CBF does).
- Run the show live in the 3D console (play/pause, shapes, CBF on/off, faults):
  `python -m scripts.view3d --sim --today --drones 3 --sequence show --hold 5`, or the full
  4-drone design with `python -m scripts.view3d --sim --sequence show`.

## After

Add one line to `~/Edu/lab_shared/LAB_STATE.md`, Latest status, for every flight
(rehearsal and demo): which drones, result, battery, any fault.
