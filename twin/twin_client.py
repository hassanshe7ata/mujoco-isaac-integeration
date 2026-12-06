"""Python API for the twin (ROS 2, rclpy). Copy or add this folder to PYTHONPATH in any stack's container.

    from twin_client import TwinClient
    twin = TwinClient()                      # needs ROS_DOMAIN_ID=89 and the twin's DDS config (config/cyclone_lo.xml)
    twin.reset(seed=3)                       # blocks until the stack is READY again (1-4 min); raises TwinError on failure
    twin.status()                            # dict: state, seed, request_id, gate, error, ...
    ... drive the robot with your own stack ...
    twin.episode_result()                    # dict: success, depth_mm, tilt_deg, radial_mm, spare_parts_moved_mm, seed, gate
    twin.health()                            # dict: ok, topics{...}
"""
import json
import time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


class TwinError(RuntimeError):
    pass


class TwinClient:
    def __init__(self, node=None, name="twin_client"):
        if node is None:
            if not rclpy.ok():
                rclpy.init()
            node = Node(name)
        self.node = node
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._status, self._health = None, None
        node.create_subscription(String, "/twin/status", lambda m: setattr(self, "_status", json.loads(m.data)), latched)
        node.create_subscription(String, "/twin/health", lambda m: setattr(self, "_health", json.loads(m.data)), 10)
        self._reset = node.create_client(SetParameters, "/twin/reset")
        self._result = node.create_client(Trigger, "/twin/episode_result")

    def _spin(self, until, timeout, what):
        end = time.time() + timeout
        while not until():
            if time.time() > end:
                raise TwinError(f"timed out waiting for {what}")
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def _call(self, client, request, timeout=10.0):
        self._spin(lambda: client.wait_for_service(timeout_sec=0), timeout, f"service {client.srv_name}")
        future = client.call_async(request)
        self._spin(future.done, timeout, f"reply from {client.srv_name}")
        return future.result()

    def status(self, timeout=5.0):
        self._status = None
        self._spin(lambda: self._status is not None, timeout, "/twin/status")
        return self._status

    def latest_status(self):
        """The newest /twin/status already received (None before the first); never blocks. Call while your node spins."""
        return self._status

    def health(self, timeout=5.0):
        self._health = None
        self._spin(lambda: self._health is not None, timeout, "/twin/health")
        return self._health

    def wait_ready(self, timeout=360.0, request_id=None):
        def ready():
            s = self._status
            return s is not None and s["state"] == "READY" and (request_id is None or s["request_id"] == request_id)
        self._status = None
        self._spin(ready, timeout, "state READY")
        return self._status

    def reset(self, seed, wait=True, timeout=360.0):
        """Restart the stack with this layout seed. With wait=False returns the request_id at once."""
        req = SetParameters.Request(parameters=[Parameter(
            name="seed", value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(seed)))])
        r = self._call(self._reset, req).results[0]
        if not r.successful:
            raise TwinError(r.reason)
        request_id = int(r.reason.split("request_id ")[1].split(";")[0].split(",")[0])
        if wait:
            self.wait_ready(timeout, request_id)
        return request_id

    def episode_result(self):
        r = self._call(self._result, Trigger.Request())
        if not r.success:
            raise TwinError(r.message)
        return json.loads(r.message)
