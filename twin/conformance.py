"""Conformance check: does the RUNNING twin do what contract/twin_contract.yaml promises?

Run (stack up, e.g. scripts/serve.sh):  ./run.sh conform [seconds] [--contract=/p/other.yaml]      exit code 0 = no FAIL; report in output/conformance.json
Per entry: PASS / FAIL / WARN / SKIP. Checked: type and publisher QoS of the state topics, their rate and age (median, p95)
over the window, that every command interface exists with the right type, that the /twin/* interface answers.
Not checked yet (reported as SKIP): replay and cameras (not built).
"""
import json
import statistics
import sys
import time
from pathlib import Path

import rclpy
import yaml
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parents[1]
import os
CONTRACT = Path(os.environ.get("TWIN_CONTRACT") or ROOT / "contract" / "twin_contract.yaml")
sys.path.insert(0, str(Path(__file__).resolve().parent))


def norm(t):                                    # sensor_msgs/JointState -> sensor_msgs/msg/JointState
    p = t.split("/")
    return "/".join([p[0], "msg", p[1]]) if len(p) == 2 else t


def stamp_s(m):
    h = getattr(m, "header", None) or (m.transforms[0].header if getattr(m, "transforms", None) else None)
    return None if h is None else h.stamp.sec + h.stamp.nanosec * 1e-9


class Report:
    def __init__(self):
        self.rows = []

    def add(self, level, what, detail=""):
        self.rows.append({"level": level, "what": what, "detail": detail})
        print(f"{level:4} {what}  {detail}", flush=True)


def endpoint_types(node, name, kind):
    info = node.get_publishers_info_by_topic(name) if kind == "pub" else node.get_subscriptions_info_by_topic(name)
    return info


def check_state(node, rep, entries, seconds):
    samples = {}
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    for e in entries:
        name = e["name"]
        pubs = endpoint_types(node, name, "pub")
        if not pubs:
            rep.add("SKIP" if e.get("optional") else "FAIL", name, "no publisher" + (" (optional)" if e.get("optional") else ""))
            continue
        want_type = norm(e["type"])
        got = {p.topic_type for p in pubs}
        if want_type not in got:
            rep.add("FAIL", name, f"type {sorted(got)}, contract {want_type}")
            continue
        want_rel = e.get("qos", {}).get("reliability")
        weak = [p.node_name for p in pubs if want_rel == "reliable" and p.qos_profile.reliability != ReliabilityPolicy.RELIABLE]
        if weak:
            rep.add("FAIL", name + " QoS", f"publisher(s) {weak} are not reliable, contract says reliable")
        samples[name] = {"t": [], "age": []}
        def cb(m, n=name):
            now = time.time()
            samples[n]["t"].append(now)
            s = stamp_s(m)
            if s is not None:
                samples[n]["age"].append(max(0.0, (now - s) * 1000))
        node.create_subscription(get_message(want_type), name, cb, qos)
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.01)
    for e in entries:
        s = samples.get(e["name"])
        if s is None:
            continue
        rate = len(s["t"]) / seconds
        want = e["rate_hz"]
        unv = " [contract entry unverified]" if e.get("status") == "unverified" else ""
        if rate < 0.5 * want:
            rep.add("FAIL", e["name"] + " rate", f"{rate:.1f} Hz, contract {want} Hz{unv}")
        elif not 0.8 * want <= rate <= 1.25 * want:
            rep.add("WARN", e["name"] + " rate", f"{rate:.1f} Hz, contract {want} Hz{unv}")
        else:
            rep.add("PASS", e["name"] + " rate", f"{rate:.1f} Hz (contract {want}){unv}")
        if s["age"]:
            a = sorted(s["age"])
            med, p95 = statistics.median(a), a[int(0.95 * (len(a) - 1))]
            level = "PASS" if p95 <= e["max_age_ms"] else "FAIL"
            rep.add(level, e["name"] + " age", f"median {med:.1f} ms, p95 {p95:.1f} ms, limit {e['max_age_ms']} ms")
        else:
            rep.add("SKIP", e["name"] + " age", "no header stamp")


def check_commands(node, rep, entries):
    topics = dict(node.get_topic_names_and_types())
    services = dict(node.get_service_names_and_types())
    for e in entries:
        name, want = e["name"], e["type"]
        extra = " [contract entry unverified]" if e.get("status") == "unverified" else ""
        if "/action/" in want:                                  # an action server publishes <name>/_action/status
            ok = (name + "/_action/status") in topics
            rep.add("PASS" if ok else "FAIL", name, ("action server present" if ok else "no action server") + extra)
        elif "/srv/" in want:
            got = services.get(name, [])
            rep.add("PASS" if want in got else "FAIL", name, f"service {got or 'missing'}" + extra)
        else:
            subs = {s.topic_type for s in endpoint_types(node, name, "sub")}
            rep.add("PASS" if norm(want) in subs else "FAIL", name, (f"subscribers {sorted(subs)}" if subs else "no subscriber") + extra)


def check_lifecycle(node, rep, seconds):
    from twin_client import TwinClient
    t = TwinClient(node=node)
    try:
        s = t.status(5)
        rep.add("PASS" if s["state"] == "READY" else "FAIL", "/twin/status", f"state {s['state']}, seed {s['seed']}, gate {s['gate']}")
        rep.add("PASS" if s["contract_version"] else "FAIL", "/twin/status contract_version", s["contract_version"])
        h = t.health(5)
        bad = [k for k, v in h["topics"].items() if v["required"] and not v["ok"]]
        rep.add("PASS" if h["ok"] else "FAIL", "/twin/health", "ok" if h["ok"] else f"failing: {bad}")
        r = t.episode_result()
        rep.add("PASS" if {"success", "depth_mm", "tilt_deg", "radial_mm"} <= set(r) else "FAIL", "/twin/episode_result", json.dumps(r))
    except Exception as exc:  # noqa: BLE001
        rep.add("FAIL", "/twin/*", f"{type(exc).__name__}: {exc}")
    # /twin/reset is only checked for presence and for refusing a bad seed (a real reset takes the stack down: use ./run.sh smoke)
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters
    try:
        req = SetParameters.Request(parameters=[Parameter(name="seed", value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=-1))])
        r = t._call(t._reset, req).results[0]
        rep.add("PASS" if not r.successful else "FAIL", "/twin/reset (bad seed refused)", r.reason)
    except Exception as exc:  # noqa: BLE001
        rep.add("FAIL", "/twin/reset", f"{type(exc).__name__}: {exc}")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--contract=")]
    path = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--contract=")), CONTRACT)
    seconds = float(args[0]) if args else 6.0
    contract = yaml.safe_load(Path(path).read_text())
    rclpy.init()
    node = rclpy.create_node("twin_conformance")
    time.sleep(1.5)                                             # discovery
    rep = Report()
    print(f"conformance against contract {contract['contract_version']}, window {seconds:.0f} s", flush=True)
    check_state(node, rep, contract["state"], seconds)
    check_commands(node, rep, contract["commands"])
    check_lifecycle(node, rep, seconds)
    for what in ("replay", "cameras"):
        if what in contract:
            rep.add("SKIP", what, "not checked here (replay: ./run.sh replay)" if what == "replay" else "not built yet")
    counts = {k: sum(r["level"] == k for r in rep.rows) for k in ("PASS", "WARN", "FAIL", "SKIP")}
    (ROOT / "output").mkdir(exist_ok=True)
    (ROOT / "output" / "conformance.json").write_text(json.dumps({"contract_version": contract["contract_version"], "counts": counts,
                                                                   "stamp": time.time(), "rows": rep.rows}, indent=1))
    print("CONFORMANCE", json.dumps(counts), flush=True)
    sys.exit(1 if counts["FAIL"] else 0)


if __name__ == "__main__":
    main()
