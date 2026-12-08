"""Peg-in-plate through the ASU-FR3 stack: CRISP Cartesian impedance controller, safety gate, Franka gripper actions.

The staged layout names the TARGET peg (one of four) and, on correction seeds, a scripted MISTAKE that the demonstration makes and then
corrects in one continuous episode (missed_grasp, high_grasp, beside_hole, overshoot). The peg is held by its top 12 mm, inserted as deep as
the fin-ray fingertips allow above the plate, and released. The verdict is peg_parts.judge (the twin uses the same function).

Runs INSIDE the stack container (./fr3 run peg_task.py), staged there by crisp/stage.py. It only publishes targets
the way every ASU script does (lab_common on crisp_py), so ASU's workspace, speed caps and safety gate apply.
It uses the TRUE peg pose from the simulator (/tf object/peg): it is a scripted demonstration, not a policy.
It records nothing (recording is two-stage: the VLA stack records states, `./run.sh replay` renders).
"""
import json
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

import lab_common as L
import lab_config as C
import peg_parts as P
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
        return self.parts.get(CFG["layout"]["target"])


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
    task, crisp, layout = CFG["task"], CFG["crisp"], CFG["layout"]
    target = layout["target"]
    peg = P.peg_cfg(CFG, target)
    peg_xy = np.array(layout["pegs"][target]["xy"])
    hole_xy, top = P.hole_world(CFG, layout, target)
    L_peg = peg["length"]
    g = L_peg + task["grasp_above_peg_top"]                                  # TCP height above the peg's bottom when grasping
    depth_held = min(task["max_insert_depth"], g - task["tcp_to_tip"] - task["tip_clearance"])
    rotation = Rotation.from_euler("z", layout["grasp_yaw_deg"], degrees=True) * C.DOWN
    hand_x = rotation.apply([1.0, 0.0, 0.0]) * [1, 1, 0]                     # hand x on the table: across the closing direction
    hand_x /= np.linalg.norm(hand_x)
    mistake = layout.get("mistake")
    rng = np.random.default_rng(layout["seed"] + 7919)
    side = rng.choice([-1.0, 1.0])

    r = L.connect(timeout=30.0)
    seen = Watcher(r.node)
    hand = Gripper(r.node)
    result = {"controller": C.CARTESIAN_CONTROLLER, "seed": CFG["seed"], "target": target, "mistake": mistake, "steps": {},
              "instruction": P.instruction(CFG, layout), "depth_held_target_mm": round(depth_held * 1000, 1)}
    force = task["grip_force"]
    try:
        L.ensure_controller(r, C.CARTESIAN_CONTROLLER)
        end = time.time() + 20
        while (seen.peg is None or seen.fingers is None) and time.time() < end:
            time.sleep(0.1)
        if seen.peg is None:
            raise RuntimeError(f"no /tf object/{target}: is the plate scene running?")

        def phase(name):
            print(f"PHASE {name}", flush=True)

        def peg_bottom():
            position, quat = seen.peg
            axis = Rotation.from_quat(quat).as_matrix()[:, 2]
            return position - axis * L_peg / 2

        def tcp():
            return np.array(r.end_effector_pose.position)

        motion = Motion(r, rotation, crisp)

        def servo_label(error, label):
            result["steps"][label] = round(float(np.linalg.norm(error()) * 1000), 3)

        def go(points, mark=None):                                            # a plain move, no correction
            motion.correction[:] = 0
            motion.follow([motion.start(), *points], mark=mark)

        phase("open")
        hand.move(task["open_width"])

        # ---- reach the peg (with a scripted mistake on correction seeds), then grasp
        phase("approach")
        above, grasp_at = np.array([*peg_xy, g + 0.12]), np.array([*peg_xy, g])
        if mistake == "overshoot":                                            # flies past the peg, then comes back
            past = above + np.r_[side * hand_x[:2] * rng.uniform(0.03, 0.04), -0.04]
            go([past])
            phase("correct")
        if mistake == "missed_grasp":                                         # down beside the peg, closes on nothing
            beside = grasp_at + np.r_[side * hand_x[:2] * (peg["radius"] + rng.uniform(0.012, 0.018)), 0.004]
            go([above, beside], mark=(0.6, lambda: phase("descend")))
            phase("grasp")
            hand.grasp(2 * peg["radius"], force)
            time.sleep(0.3)
            phase("correct")
            hand.move(task["open_width"])
            go([beside + [0, 0, 0.04]])
        if mistake == "high_grasp":                                           # closes well above the peg
            high = grasp_at + [0, 0, rng.uniform(0.025, 0.035)]
            go([above, high], mark=(0.6, lambda: phase("descend")))
            phase("grasp")
            hand.grasp(2 * peg["radius"], force)
            time.sleep(0.3)
            phase("correct")
            hand.move(task["open_width"])
        motion.correction[:] = 0
        path = [motion.start(), grasp_at] if mistake == "high_grasp" else [motion.start(), above, grasp_at]
        motion.follow(path, lambda: grasp_at - tcp(), correct_from=0.85, mark=(0.6, lambda: phase("descend")))
        motion.settle(lambda: grasp_at - tcp(), 0.0015)
        servo_label(lambda: grasp_at - tcp(), "grasp_pose_error_mm")
        phase("grasp")
        result["grasp_action_success"] = hand.grasp(2 * peg["radius"], force)
        time.sleep(0.3)
        result["grasp_width_mm"] = round(float(sum(seen.fingers) * 1000), 2)

        # ---- lift, carry above the other parts, come down over the hole
        phase("lift")
        offset = lambda height, at=hole_xy: np.r_[at - peg_bottom()[:2], top + height - peg_bottom()[2]]
        lifted = np.array(r.target_pose.position) + [0, 0, 0.12]
        high_over = np.array([*hole_xy, top + 0.085 + g])
        over = np.array([*hole_xy, top + 0.025 + g])
        if mistake == "beside_hole":                                          # comes down off the hole axis, sees it, lifts, re-aligns
            off_xy = hole_xy + side * hand_x[:2] * rng.uniform(0.006, 0.009)
            motion.correction[:] = 0
            motion.follow([motion.start(), lifted, np.array([*off_xy, top + 0.085 + g]), np.array([*off_xy, top + 0.004 + g])],
                          lambda: offset(0.004, off_xy), correct_from=0.8, mark=(0.25, lambda: phase("transfer")))
            phase("align")
            time.sleep(0.5)
            phase("correct")
            go([np.array([*off_xy, top + 0.02 + g]), over])
        else:
            motion.correction[:] = 0
            motion.follow([motion.start(), lifted, high_over, over], lambda: offset(0.025), correct_from=0.8,
                          mark=(0.25, lambda: phase("transfer")))
        result["lifted"] = bool(peg_bottom()[2] > top + 0.005)
        if not result["lifted"]:
            raise RuntimeError("the peg was not lifted")
        phase("align")
        motion.settle(lambda: offset(0.025), crisp["align_tolerance_mm"] / 1000)
        servo_label(lambda: offset(0.025), "align_error_mm")

        # ---- insert as deep as the fingertips allow, release, retract
        phase("insert")
        result["steps"]["above_hole_error_mm"] = None
        motion.insert(lambda: hole_xy - peg_bottom()[:2], lambda: top - peg_bottom()[2], depth_held, result, tcp)
        result["depth_held_mm"] = round(float((top - peg_bottom()[2]) * 1000), 2)
        phase("release")
        hand.move(task["open_width"])
        time.sleep(0.5)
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
        verdict = P.judge(CFG, layout, seen.parts, seen.start) or {}
        result.update({k: v for k, v in verdict.items() if k != "success"})
        result["success"] = bool("error" not in result and result.get("lifted", False) and verdict.get("success", False))
        print("TASK_RESULT", json.dumps(result), flush=True)
        r.shutdown()


if __name__ == "__main__":
    main()
