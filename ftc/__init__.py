"""Fault-tolerant hover control (FTC) for one Crazyflie: an RL extension of the project.

The user's own PID + PPO hybrid from
github.com/Swarup2004/RL-Based-Fault-Tolerant-Control-of-a-Quadrotor, fine-tuned for our
heavier, deck-carrying drones. Not from ../Independent_RL. Simulation and offline work only:
the formation show, the CBF and the safety monitor stay classical (see CLAUDE.md, ftc/README.md).

    python -m ftc.retrain        # fine-tune the original model for our drones
    python -m ftc.compare        # PID only vs original vs retrained, figures in docs/figures
    python -m ftc.export_c       # policy as plain C for the firmware
    python -m ftc.video          # side-by-side video, docs/videos/ftc_pid_vs_rl.mp4
"""
