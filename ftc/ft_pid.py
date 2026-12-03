"""Fault-aware PID: the original cascaded PID with two classical changes for a weak motor.

1. Yaw-aware tilt. The original position loop turns the desired acceleration into roll and
   pitch as if the heading were always 0. That is fine while yaw is held, but a drone with a
   weak motor may have to spin, and then it tilts the wrong way. Here the desired acceleration
   is first rotated into the drone's actual heading.
2. Yaw-last mixer. When the four motor commands do not fit inside 0..max RPM, the yaw torque is
   scaled down first (bisection), so thrust, roll and pitch keep full authority. A quadrotor
   with one weak motor cannot hold its heading and stay level at the same time; giving up the
   heading is the known way out (it then spins slowly about its vertical axis).

With healthy motors the commands always fit, so both changes do nothing and it flies like the
original PID. No fault detection is needed: saturation itself is the trigger.

    from ftc.ft_pid import make_env
    env = make_env(cfg)          # QuadrotorFTCEnv with this PID inside
"""
import numpy as np

from ftc.config import REWARD
from ftc.dynamics import quat_to_euler, quat_to_rotation_matrix
from ftc.env import QuadrotorFTCEnv
from ftc.pid_controller import PIDController


class FaultAwarePID(PIDController):

    def _fits(self, wrench):
        t = self.quad.mixer_inv @ wrench
        return np.all(t >= self.quad.k_f * self.quad.min_rpm ** 2 - 1e-12) and \
            np.all(t <= self.quad.k_f * self.quad.max_rpm ** 2 + 1e-12)

    def mix(self, wrench):
        """Wrench -> RPM, sacrificing yaw torque first when the motors saturate."""
        if not self._fits(wrench):
            lo, hi = 0.0, 1.0
            w = wrench.copy()
            w[3] = 0.0
            if self._fits(w):
                for _ in range(12):
                    mid = 0.5 * (lo + hi)
                    w[3] = mid * wrench[3]
                    if self._fits(w):
                        lo = mid
                    else:
                        hi = mid
                w[3] = lo * wrench[3]
            wrench = w
        return self.quad.rpm_from_wrench(wrench)

    def compute(self, state, target_pos, target_yaw, dt):
        pos_error = target_pos - state.pos
        self.pos_integral = np.clip(self.pos_integral + pos_error * dt, -self.pos_I_max, self.pos_I_max)
        acc_des = self.pos_P * pos_error + self.pos_I * self.pos_integral - self.pos_D * state.vel
        acc_des[2] += self.quad.g

        R = quat_to_rotation_matrix(state.quat)
        thrust = max(self.quad.mass * np.dot(acc_des, R @ np.array([0.0, 0.0, 1.0])), 0.0)

        n = np.linalg.norm(acc_des)
        z_des = acc_des / n if n > 1e-6 else np.array([0.0, 0.0, 1.0])
        euler = quat_to_euler(state.quat)
        c, s = np.cos(euler[2]), np.sin(euler[2])
        zx = c * z_des[0] + s * z_des[1]            # desired thrust direction in the heading frame
        zy = -s * z_des[0] + c * z_des[1]
        pitch_des = np.clip(np.arcsin(np.clip(zx, -1.0, 1.0)), -self.max_tilt, self.max_tilt)
        roll_des = np.clip(np.arctan2(-zy, z_des[2]), -self.max_tilt, self.max_tilt)

        att_error = np.array([roll_des - euler[0], pitch_des - euler[1], target_yaw - euler[2]])
        att_error[2] = (att_error[2] + np.pi) % (2 * np.pi) - np.pi
        self.att_integral = np.clip(self.att_integral + att_error * dt, -self.att_I_max, self.att_I_max)
        torques = self.att_P * att_error + self.att_I * self.att_integral - self.att_D * state.omega
        self.first_step = False

        wrench = np.array([thrust, torques[0], torques[1], torques[2]])
        return self.mix(wrench), wrench


class FaultAwareEnv(QuadrotorFTCEnv):
    """The same environment, with the fault-aware PID as the base controller."""

    def _build_quad(self):
        super()._build_quad()
        self.pid = FaultAwarePID(self.quad)

    def _compute_reward(self, action):
        """Same reward, except a slow spin about the vertical axis is not punished: the yaw-last
        mixer gives up heading on purpose, and the RL residual should not fight that."""
        reward, done, info = super()._compute_reward(action)
        if 'crash_reason' not in info:
            reward += REWARD['k_omega'] * float(self.quad.state.omega[2]) ** 2
        return reward, done, info


def make_env(cfg):
    return FaultAwareEnv(curriculum_level=cfg)
