"""Peg-in-hole through the ASU-FR3 stack: CRISP Cartesian impedance controller, safety gate, Franka gripper actions.

Runs INSIDE the stack container (./fr3 run peg_task.py), staged there by crisp/stage.py. It only publishes targets
the way every ASU script does (lab_common on crisp_py), so ASU's workspace, speed caps and safety gate apply.
It uses the TRUE peg pose from the simulator (/tf object/peg): it is a scripted demonstration, not a policy.
It records nothing (the recording system is archived; see ARCHIVE.md in ~/Desktop/mujoco-isaac-recording-archive).
"""
import json
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

import lab_common as L
import lab_config as C
from crisp_py.utils.geometry import Pose

CFG = json.loads((Path(__file__).resolve().parent / "peg_scene.json").read_text())


class Watcher:
    """The latest values the task needs: loose part poses, finger positions and the safety gate's status."""

    def __init__(self, node):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage

        self.parts, self.start, self.fingers, self.gate = {}, {}, None, "no status"
        best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(JointState, "franka_gripper/joint_states", self.on_finger, best)
        node.create_subscription(TFMessage, "/tf", self.on_tf, 100)
        node.create_subscription(String, "/safety_gate/status", lambda m: setattr(self, "gate", m.data), 10)

    def on_finger(self, m):
        if len(m.position) >= 2:
            self.fingers = (m.position[0], m.position[1])

    def on_tf(self, m):
        for t in m.transforms:
            if t.child_frame_id.startswith("object/"):
                p, q = t.transform.translation, t.transform.rotation
                pose = (np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w]))
                self.parts[t.child_frame_id[7:]] = pose
                self.start.setdefault(t.child_frame_id[7:], pose)

    @property
    def peg(self):
        return self.parts.get("peg")


class Gripper:
    """franka_gripper actions, as on the real robot (the simulation's node serves the same ones)."""

    def __init__(self, node):
        from franka_msgs.action import Grasp, Move
        from rclpy.action import ActionClient

        self.Grasp, self.Move = Grasp, Move
        self.move_client = ActionClient(node, Move, "franka_gripper/move")
        self.grasp_client = ActionClient(node, Grasp, "franka_gripper/grasp")

    @staticmethod
    def _wait(future, seconds):
        end = time.monotonic() + seconds
        while not future.done():
            if time.monotonic() > end:
                raise RuntimeError("gripper action timed out")
            time.sleep(0.01)
        return future.result()

    def _send(self, client, goal):
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("no franka_gripper action server")
        handle = self._wait(client.send_goal_async(goal), 5.0)
        if not handle.accepted:
            raise RuntimeError("gripper goal rejected")
        return bool(self._wait(handle.get_result_async(), 15.0).result.success)

    def move(self, width, speed=0.05):
        goal = self.Move.Goal()
        goal.width, goal.speed = float(width), float(speed)
        return self._send(self.move_client, goal)

    def grasp(self, width, force, speed=0.05):
        goal = self.Grasp.Goal()
        goal.width, goal.speed, goal.force = float(width), float(speed), float(force)
        goal.epsilon.inner, goal.epsilon.outer = 0.006, 0.006       # a missed or tilted peg counts as failure
        return self._send(self.grasp_client, goal)


class Motion:
    """Continuous CRISP targets at the publish rate: rounded paths with a minimum-jerk speed profile, and corrections
    that flow in gradually while moving. There is no stop-and-nudge, so the hand (and the wrist camera) moves smoothly."""

    def __init__(self, robot, rotation, crisp):
        self.r, self.rotation, self.c = robot, rotation, crisp
        self.dt = 1.0 / C.PUBLISH_HZ
        self.correction = np.zeros(3)          # added to the path: what an operator would nudge, spread over time
        self.nominal = None

    def start(self):
        return np.array(self.r.target_pose.position, float) - self.correction

    def _send(self, position, rotation=None):
        self.r.set_target(pose=Pose(np.array(position, float), self.rotation if rotation is None else rotation))

    def _correct(self, error):
        step = self.c["servo_rate"] * np.asarray(error, float) * self.dt
        limit = self.c["servo_max_speed"] * self.dt
        n = np.linalg.norm(step)
        self.correction += step if n <= limit else step * limit / n

    def _tick(self, t0, k):
        time.sleep(max(0.0, t0 + k * self.dt - time.monotonic()))

    def follow(self, points, error=None, correct_from=1.0, mark=None):
        """Through `points` with rounded corners, starting and ending at rest. `mark` = (fraction of path, callback)."""
        dense = np.vstack([np.linspace(a, b, max(2, int(np.linalg.norm(b - a) / 0.001))) for a, b in zip(points[:-1], points[1:])])
        radius = min(int(self.c["corner_round"] / 0.001), (len(dense) - 1) // 2)
        padded = np.vstack([np.repeat(dense[:1], radius, 0), dense, np.repeat(dense[-1:], radius, 0)])
        kernel = np.ones(2 * radius + 1) / (2 * radius + 1)
        path = np.stack([np.convolve(padded[:, i], kernel, mode="valid") for i in range(3)], axis=1)
        path[0], path[-1] = dense[0], dense[-1]
        along = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        first = self.r.target_pose.orientation
        turn = (first.inv() * self.rotation).as_rotvec()
        duration = max(1.875 * along[-1] / self.c["lin_speed"], 1.875 * np.linalg.norm(turn) / self.c["ang_speed"], 1.0)
        t0, k, marked = time.monotonic(), 0, False
        while True:
            k += 1
            u = min(1.0, k * self.dt / duration)
            s = u ** 3 * (10 + u * (-15 + 6 * u))
            if mark and not marked and s >= mark[0]:
                marked = True
                mark[1]()
            if error is not None and s >= correct_from:
                self._correct(error() - (path[-1] - np.array([np.interp(s * along[-1], along, path[:, i]) for i in range(3)])))
            self.nominal = np.array([np.interp(s * along[-1], along, path[:, i]) for i in range(3)])
            self._send(self.nominal + self.correction, first * Rotation.from_rotvec(s * turn))
            if u >= 1.0:
                return
            self._tick(t0, k)

    def settle(self, error, tolerance, timeout=6.0):
        """Hold the end of the path while the correction closes the remaining error."""
        t0, k, good = time.monotonic(), 0, 0
        while good < int(0.25 / self.dt) and k * self.dt < timeout:
            k += 1
            e = error()
            good = good + 1 if np.linalg.norm(e) < tolerance else 0
            self._correct(e)
            self._send(self.nominal + self.correction)
            self._tick(t0, k)

    def insert(self, lateral, depth, wanted, result, tcp, timeout=25.0):
        """One steady descent into the hole; sideways corrections continue, and descending pauses if the peg catches."""
        t0, k, speed, first = time.monotonic(), 0, 0.0, True
        while depth() < wanted - 0.001 and k * self.dt < timeout:
            k += 1
            lag = float(tcp()[2] - self.r.target_pose.position[2])            # how far the hand is held above its target
            goal = 0.0 if lag > 0.007 else self.c["insert_speed"]
            speed += np.clip(goal - speed, -0.02 * self.dt, 0.02 * self.dt)
            self.nominal = self.nominal - [0, 0, speed * self.dt]
            e = lateral()
            self._correct([e[0], e[1], 0.0])
            self._send(self.nominal + self.correction)
            if first and depth() > -0.002:
                first = False
                result["steps"]["above_hole_error_mm"] = round(float(np.linalg.norm(e) * 1000), 3)
            self._tick(t0, k)


def main():
    peg, block, task, crisp = CFG["peg"], CFG["block"], CFG["task"], CFG["crisp"]
    layout = CFG["layout"]
    peg_xy, block_xy = np.array(layout["peg"]["xy"]), np.array(layout["block"]["xy"])
    top, g = block["size"][2], task["grasp_above_peg_bottom"]
    rotation = Rotation.from_euler("z", layout["grasp_yaw_deg"], degrees=True) * C.DOWN

    r = L.connect(timeout=30.0)
    seen = Watcher(r.node)
    hand = Gripper(r.node)
    result = {"controller": C.CARTESIAN_CONTROLLER, "seed": CFG["seed"], "steps": {}}
    force = task["grip_force"]
    try:
        L.ensure_controller(r, C.CARTESIAN_CONTROLLER)
        end = time.time() + 20
        while (seen.peg is None or seen.fingers is None) and time.time() < end:
            time.sleep(0.1)
        if seen.peg is None:
            raise RuntimeError("no /tf object/peg: is the peg scene running?")

        def phase(name):
            print(f"PHASE {name}", flush=True)

        def peg_bottom():
            position, quat = seen.peg
            axis = Rotation.from_quat(quat).as_matrix()[:, 2]
            return position - axis * peg["length"] / 2

        def tcp():
            return np.array(r.end_effector_pose.position)

        motion = Motion(r, rotation, crisp)

        def servo_label(error, label):
            result["steps"][label] = round(float(np.linalg.norm(error()) * 1000), 3)

        phase("open")
        hand.move(task["open_width"])

        # one continuous sweep to the grasp pose: over the peg, then down; the target is corrected while moving
        phase("approach")
        above, grasp_at = np.array([*peg_xy, g + 0.12]), np.array([*peg_xy, g])
        motion.follow([motion.start(), above, grasp_at], lambda: grasp_at - tcp(), correct_from=0.85,
                      mark=(0.6, lambda: phase("descend")))
        motion.settle(lambda: grasp_at - tcp(), 0.0015)
        servo_label(lambda: grasp_at - tcp(), "grasp_pose_error_mm")
        phase("grasp")
        result["grasp_action_success"] = hand.grasp(2 * peg["radius"], force)
        time.sleep(0.3)
        result["grasp_width_mm"] = round(float(sum(seen.fingers) * 1000), 2)

        # lift, carry (above any spare part) and come down over the hole in one rounded path
        phase("lift")
        offset = lambda height: np.r_[block_xy - peg_bottom()[:2], top + height - peg_bottom()[2]]
        lifted = np.array(r.target_pose.position) + [0, 0, 0.12]
        high = np.array([*block_xy, top + 0.085 + g])
        over = np.array([*block_xy, top + 0.025 + g])
        motion.correction[:] = 0
        motion.follow([motion.start(), lifted, high, over], lambda: offset(0.025), correct_from=0.8,
                      mark=(0.25, lambda: phase("transfer")))
        result["lifted"] = bool(peg_bottom()[2] > top + 0.005)
        if not result["lifted"]:
            raise RuntimeError("the peg was not lifted")
        phase("align")
        motion.settle(lambda: offset(0.025), crisp["align_tolerance_mm"] / 1000)
        servo_label(lambda: offset(0.025), "align_error_mm")
        phase("insert")
        result["steps"]["above_hole_error_mm"] = None
        motion.insert(lambda: block_xy - peg_bottom()[:2], lambda: top - peg_bottom()[2], task["insert_depth"], result, tcp)
        result["depth_held_mm"] = round(float((top - peg_bottom()[2]) * 1000), 2)
        phase("release")
        hand.move(task["open_width"])
        time.sleep(0.3)
        phase("retract")
        motion.correction[:] = 0
        motion.follow([motion.start(), np.array(r.target_pose.position) + [0, 0, 0.12]])
        time.sleep(0.8)
    except Exception as exc:  # noqa: BLE001
        result["error"] = f"{type(exc).__name__}: {exc}"
        print("TASK_ERROR", result["error"], flush=True)
        L.hold(r)
    finally:
        result["safety_gate"] = seen.gate
        if seen.peg is not None:
            position, quat = seen.peg
            axis = Rotation.from_quat(quat).as_matrix()[:, 2]
            bottom = position - axis * peg["length"] / 2
            result.update(depth_mm=float((top - bottom[2]) * 1000), radial_mm=float(np.linalg.norm(bottom[:2] - block_xy) * 1000),
                          tilt_deg=float(np.degrees(np.arccos(np.clip(abs(axis[2]), 0, 1)))))
        moved = [np.linalg.norm(seen.parts[n][0] - seen.start[n][0]) for n in seen.parts if n != "peg"]
        result["spare_parts_moved_mm"] = round(float(max(moved, default=0.0) * 1000), 2)
        result["success"] = bool(
            "error" not in result and result.get("lifted", False) and result.get("depth_mm", -1) >= task["success_depth"] * 1000
            and result.get("tilt_deg", 90) <= task["success_tilt_deg"]
            and result.get("radial_mm", 99) <= (block["hole_radius"] - peg["radius"] + 0.0015) * 1000)
        print("TASK_RESULT", json.dumps(result), flush=True)
        r.shutdown()


if __name__ == "__main__":
    main()
