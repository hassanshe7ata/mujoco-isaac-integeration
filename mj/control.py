"""TEST HARNESS ONLY: inverse kinematics + joint PID, so the physics tests can run offline and bit-for-bit repeatably.

The task itself runs on the CRISP controller (crisp/), not with this.

"""
import mujoco
import numpy as np

HAND_KP, HAND_KD = 2000.0, 60.0            # defaults of crisp_mujoco_sim's finger controller


def down_rotation(yaw_deg=0.0):
    """Hand pointing straight down, hand +x turned by yaw_deg from the robot's forward direction."""
    a = np.radians(yaw_deg)
    z, x = np.array([0.0, 0.0, -1.0]), np.array([np.cos(a), np.sin(a), 0.0])
    return np.column_stack([x, np.cross(z, x), z])


class Controller:
    def __init__(self, world):
        self.w = world
        c = world.cfg["harness"]
        self.kp, self.kd, self.ki = (np.array(c[k], float) for k in ("kp", "kd", "ki"))
        self.i_lim, self.tau_lim = np.array(c["integral_limit"], float), np.array(c["torque_limit"], float)
        self.scratch = mujoco.MjData(world.m)
        self.reset()

    def reset(self):
        self.integral = np.zeros(7)
        self.q_des = self.w.d.qpos[self.w.q_adr].copy()
        self.queue = [np.zeros(7)] * self.w.delay_steps          # the model's torque command delay
        self.width_ref = self.width_target = self.w.width()
        self.grip_speed, self.grip_force = 0.1, 20.0

    def ik(self, position, rotation, q_start, iterations=100):
        """Joint angles that put the grasp site at `position` with orientation `rotation`."""
        w, d = self.w, self.scratch
        d.qpos[:] = w.d.qpos
        q = np.array(q_start, float)
        lo, hi = w.arm_range[:, 0] + 0.02, w.arm_range[:, 1] - 0.02
        jac_p, jac_r = np.zeros((3, w.m.nv)), np.zeros((3, w.m.nv))
        home = np.array(w.cfg["harness"]["home"])
        home[0] = np.arctan2(position[1], position[0])
        for _ in range(iterations):
            d.qpos[w.q_adr] = q
            mujoco.mj_kinematics(w.m, d)
            mujoco.mj_comPos(w.m, d)
            R = d.site_xmat[w.grasp_site].reshape(3, 3)
            err = np.r_[position - d.site_xpos[w.grasp_site],
                        0.5 * sum(np.cross(R[:, k], rotation[:, k]) for k in range(3))]
            if np.linalg.norm(err[:3]) < 1e-6 and np.linalg.norm(err[3:]) < 1e-5:
                return q, True
            mujoco.mj_jacSite(w.m, d, jac_p, jac_r, w.grasp_site)
            J = np.vstack([jac_p[:, w.v_adr], jac_r[:, w.v_adr]])
            pinv = J.T @ np.linalg.inv(J @ J.T + 1e-6 * np.eye(6))
            step = pinv @ err + (np.eye(7) - pinv @ J) @ (0.05 * (home - q))
            q = np.clip(q + np.clip(step, -0.2, 0.2), lo, hi)
        return q, np.linalg.norm(err[:3]) < 1e-4

    def command_gripper(self, width, force, speed=0.1):
        self.width_ref = self.w.width()
        self.width_target, self.grip_force, self.grip_speed = width, force, speed

    def step(self):
        """Write one physics step's actuator commands."""
        w, d, dt = self.w, self.w.d, self.w.m.opt.timestep
        err = self.q_des - d.qpos[w.q_adr]
        self.integral = np.clip(self.integral + self.ki * err * dt, -self.i_lim, self.i_lim)
        tau = np.clip(self.kp * err - self.kd * d.qvel[w.v_adr] + self.integral, -self.tau_lim, self.tau_lim)
        if self.queue:
            self.queue.append(tau)
            tau = self.queue.pop(0)
        d.ctrl[w.arm_act] = tau
        step = self.grip_speed * dt
        delta = np.clip(self.width_target - self.width_ref, -step, step)
        self.width_ref += delta
        u = HAND_KP * (w.width() - self.width_ref) + HAND_KD * (d.qvel[w.fv_adr].sum() - delta / dt)
        d.ctrl[w.hand_act] = np.clip(u, -self.grip_force, self.grip_force)
