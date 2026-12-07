"""The twin's lifecycle interface (ROS 2 Jazzy, runs in a container next to the stack; domain 89).

  /twin/reset            rcl_interfaces/srv/SetParameters   parameter "seed" (integer). Returns at once (accepted or not);
                                                            the stack restarts in 1-4 min: watch /twin/status for READY.
  /twin/episode_result   std_srvs/srv/Trigger               success = "result computed"; message = JSON, see evaluate().
  /twin/status           std_msgs/String (JSON, 2 Hz, transient_local)   state READY|INITIALIZING|RESETTING|TRIPPED|DOWN, seed, gate, gripper_mm, layout{block_xy, peg_xy}...
                         (INITIALIZING: after each stack start the hand is opened to 60 mm; READY only then)
  /twin/health           std_msgs/String (JSON, 1 Hz)       per-topic rate / age / ok against contract/twin_contract.yaml

The stack is restarted by the host agent (twin/agent.py); this node only talks to it through output/twin/*.json.
It sends nothing to the robot.
"""
import json
import os
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
import yaml
from rcl_interfaces.msg import SetParametersResult  # noqa: F401  (documents the response type)
from rcl_interfaces.srv import SetParameters
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String
from std_srvs.srv import Trigger

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "output" / "twin"
LAYOUT = ROOT / "build" / "stack" / "scripts" / "peg_scene.json"
CONTRACT = ROOT / "contract" / "twin_contract.yaml"
INIT_OPEN_MM = 60.0                # every episode starts with the hand open this wide (owner requirement; the stack itself comes up closed)
INIT_TOL_MM = 1.5
INIT_TIMEOUT_S = 20.0
STALE_S = 2.0                      # no fresh joint state for this long (and not resetting): DOWN


def read_json(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def write_json(path, data):
    tmp = Path(str(path) + ".tmp")
    tmp.write_text(json.dumps(data))
    os.replace(tmp, path)


def stamp_s(m):
    h = getattr(m, "header", None) or (m.transforms[0].header if getattr(m, "transforms", None) else None)
    return None if h is None else h.stamp.sec + h.stamp.nanosec * 1e-9


class Probe:
    """Rate and age of one topic over the last 5 s."""

    def __init__(self, node, entry):
        self.entry, self.times, self.age_ms = entry, deque(), None
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(get_message(entry["type"].replace("/", "/msg/")), entry["name"], self.on_msg, qos)

    def on_msg(self, m):
        now = time.time()
        self.times.append(now)
        s = stamp_s(m)
        self.age_ms = None if s is None else max(0.0, (now - s) * 1000)

    def report(self):
        now = time.time()
        while self.times and self.times[0] < now - 5:
            self.times.popleft()
        rate = len(self.times) / 5.0
        want, max_age = self.entry["rate_hz"], self.entry["max_age_ms"]
        ok = rate >= 0.5 * want and (self.age_ms is None or self.age_ms <= max_age * 5)
        return {"rate_hz": round(rate, 1), "age_ms": None if self.age_ms is None else round(self.age_ms, 1),
                "expected_rate_hz": want, "ok": bool(ok), "required": not self.entry.get("optional", False)}


class TwinNode:
    def __init__(self):
        RUN.mkdir(parents=True, exist_ok=True)
        self.node = rclpy.create_node("twin")
        n = self.node
        self.contract = yaml.safe_load(CONTRACT.read_text())
        self.probes = {e["name"]: Probe(n, e) for e in self.contract["state"]}
        self.parts, self.start, self.gate, self.layout_mtime = {}, {}, "no status", None
        best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        from tf2_msgs.msg import TFMessage
        n.create_subscription(TFMessage, "/tf", self.on_tf, 100)
        n.create_subscription(String, "/safety_gate/status", lambda m: setattr(self, "gate", m.data), best)
        from sensor_msgs.msg import JointState
        self.width_mm = None
        n.create_subscription(JointState, "/franka_gripper/joint_states", lambda m: setattr(self, "width_mm", 1000.0 * float(sum(m.position[:2]))), best)
        self.gripper_ac = ActionClient(n, GripperCommand, "/franka_gripper/gripper_action")
        self.init = {"key": None, "done_key": None, "t0": 0.0, "sent": False, "ok": None}
        n.create_service(SetParameters, "/twin/reset", self.on_reset)
        n.create_service(Trigger, "/twin/episode_result", self.on_result)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = n.create_publisher(String, "/twin/status", latched)
        self.health_pub = n.create_publisher(String, "/twin/health", 10)
        n.create_timer(0.5, self.publish_status)
        n.create_timer(1.0, self.publish_health)

    # ---- state
    def agent(self):
        return read_json(RUN / "agent.json") or {"state": "DOWN", "seed": None, "request_id": None, "error": "no agent"}

    def gate_state(self):
        try:
            return json.loads(self.gate).get("state", "?")
        except ValueError:
            return "?"

    def fresh(self):
        p = self.probes.get("/franka/joint_states")
        return p is not None and p.times and time.time() - p.times[-1] < STALE_S

    def initializing(self, agent):
        """After every (re)start of the stack the hand is opened to INIT_OPEN_MM before the twin reports READY. Returns True while it is not done."""
        key = (agent.get("request_id"), agent.get("since"))
        i = self.init
        if agent["state"] == "RESETTING" or not self.fresh() or self.width_mm is None:
            return False
        if i["done_key"] == key:
            return False
        if i["key"] != key:
            i.update(key=key, t0=time.time(), sent=False, ok=None)
        if not i["sent"] and self.gripper_ac.server_is_ready():
            goal = GripperCommand.Goal()
            goal.command.position = INIT_OPEN_MM / 2000.0                  # half the opening, metres
            goal.command.max_effort = 20.0
            self.gripper_ac.send_goal_async(goal)
            i["sent"] = True
        reached = abs(self.width_mm - INIT_OPEN_MM) <= INIT_TOL_MM
        if i["sent"] and reached or time.time() - i["t0"] > INIT_TIMEOUT_S:
            i.update(done_key=key, ok=bool(reached))
            return False
        return True

    def state(self, agent):
        if agent["state"] == "RESETTING":
            return "RESETTING"
        # agent UP or DOWN: what counts is whether the stack is really publishing
        if not self.fresh():
            return "DOWN"
        if self.gate_state() == "TRIPPED":
            return "TRIPPED"
        return "INITIALIZING" if self.initializing(agent) else "READY"

    def publish_status(self):
        a = self.agent()
        s = {"state": self.state(a), "seed": a.get("seed"), "request_id": a.get("request_id"), "gate": self.gate_state(),
             "error": a.get("error"), "gripper_mm": None if self.width_mm is None else round(self.width_mm, 1), "init_ok": self.init["ok"], "contract_version": self.contract["contract_version"], "stamp": time.time()}
        lay = (read_json(LAYOUT) or {}).get("layout")                      # where the parts are: for oracle tools (step tracker), not for policies
        if lay:
            s["layout"] = {"block_xy": lay["block"]["xy"], "peg_xy": lay["peg"]["xy"]}
        self.status_pub.publish(String(data=json.dumps(s)))

    def publish_health(self):
        topics = {k: p.report() for k, p in self.probes.items()}
        ok = self.fresh() and all(t["ok"] for t in topics.values() if t["required"])
        self.health_pub.publish(String(data=json.dumps({"ok": bool(ok), "topics": topics, "stamp": time.time()})))

    # ---- /twin/reset
    def on_reset(self, req, res):
        res.results = [SetParametersResult(successful=False, reason="")]
        r = res.results[0]
        seeds = [p.value.integer_value for p in req.parameters if p.name == "seed" and p.value.type == 2]
        if len(req.parameters) != 1 or len(seeds) != 1:
            r.reason = 'send exactly one parameter: name "seed", integer'
        elif not 0 <= seeds[0] <= 999999:
            r.reason = "seed must be 0..999999"
        elif self.agent()["state"] == "RESETTING":
            r.reason = "a reset is already running"
        else:
            rid = time.time_ns()
            write_json(RUN / "request.json", {"id": rid, "seed": seeds[0]})
            self.parts, self.start = {}, {}
            r.successful, r.reason = True, f"accepted, request_id {rid}; wait for /twin/status READY with that request_id"
        return res

    # ---- /twin/episode_result
    def on_tf(self, m):
        mt = LAYOUT.stat().st_mtime if LAYOUT.exists() else None
        if mt != self.layout_mtime:                                # a new layout was staged: new episode
            self.layout_mtime, self.parts, self.start = mt, {}, {}
        for t in m.transforms:
            if t.child_frame_id.startswith("object/"):
                p, q = t.transform.translation, t.transform.rotation
                pose = (np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w]))
                name = t.child_frame_id[7:]
                self.parts[name] = pose
                self.start.setdefault(name, pose)

    def evaluate(self):
        """Same criteria as crisp/peg_task.py without its 'lifted' flag: depth >= success_depth, tilt <= success_tilt_deg,
        bottom within hole_radius - peg radius + 1.5 mm of the hole axis. Positions: base frame (MuJoCo frame)."""
        cfg = read_json(LAYOUT)
        if cfg is None or "peg" not in self.parts:
            return None
        from scipy.spatial.transform import Rotation
        peg, block, task = cfg["peg"], cfg["block"], cfg["task"]
        position, quat = self.parts["peg"]
        axis = Rotation.from_quat(quat).as_matrix()[:, 2]
        bottom = position - axis * peg["length"] / 2
        block_xy = np.array(cfg["layout"]["block"]["xy"])
        depth = (block["size"][2] - bottom[2]) * 1000
        radial = float(np.linalg.norm(bottom[:2] - block_xy) * 1000)
        tilt = float(np.degrees(np.arccos(np.clip(abs(axis[2]), 0, 1))))
        moved = [np.linalg.norm(self.parts[k][0] - self.start[k][0]) for k in self.parts if k != "peg"]
        ok = bool(depth >= task["success_depth"] * 1000 and tilt <= task["success_tilt_deg"]
                  and radial <= (block["hole_radius"] - peg["radius"] + 0.0015) * 1000)
        return {"success": ok, "depth_mm": round(float(depth), 2), "tilt_deg": round(tilt, 2), "radial_mm": round(radial, 2),
                "spare_parts_moved_mm": round(float(max(moved, default=0.0) * 1000), 2), "seed": cfg["seed"],
                "gate": self.gate_state()}

    def on_result(self, req, res):
        r = self.evaluate()
        res.success, res.message = (r is not None), json.dumps(r) if r else "no peg pose yet (stack not up?)"
        return res


def main():
    rclpy.init()
    t = TwinNode()
    print("TWIN node up", flush=True)
    rclpy.spin(t.node)


if __name__ == "__main__":
    main()
