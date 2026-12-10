"""Ground-computer ROS gateway. Cannot publish PX4 or emergency topics."""
import asyncio
import json
import os
import time
import uuid

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String

from .transport import PUBLIC_ACTIONS, disconnected_state, public_topics


class RemoteControl(Node):
    def __init__(self):
        super().__init__(os.environ.get("UAL_GATEWAY_NAME", "ual_ground_web_gateway"))
        self.topics = public_topics(os.environ.get("UAL_NAMESPACE", "ual_sim"))
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        request_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE)
        self.publisher = self.create_publisher(String, self.topics["request"], request_qos)
        self.create_subscription(String, self.topics["state"], self.on_state, qos)
        self.create_subscription(String, self.topics["result"], self.on_result,
                                 QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE))
        self.latest = disconnected_state()
        self.received_at = -1e9
        self.sequence = 0
        self.pending = {}
        self.gateway_id = uuid.uuid4().hex
        # Process liveness is independent of how many browsers are connected.
        self.create_timer(0.4, self.gateway_heartbeat)

    def on_state(self, message):
        try:
            data = json.loads(message.data)
            if isinstance(data, dict) and "epoch" in data and "challenge" in data:
                self.latest = data
                self.received_at = time.monotonic()
        except (ValueError, TypeError):
            return

    def on_result(self, message):
        try:
            data = json.loads(message.data)
            future = self.pending.get((data["client"], data["seq"]))
            if future is not None and not future.done():
                future.set_result(data)
        except (ValueError, KeyError, TypeError):
            return

    def state(self):
        state = dict(self.latest)
        fresh = time.monotonic() - self.received_at <= 1.0
        # Executor liveness is independent of PX4 position validity. A virtual
        # transmitter can operate without a horizontal position estimate.
        state['aircraft_connected'] = fresh
        if not fresh:
            state.update(connected=False, ready=False, streaming=False)
            if "bridge" in state:
                state["bridge"] = {**state["bridge"], "link_connected": False}
        state["topics"] = self.topics
        state["domain"] = os.environ.get("ROS_DOMAIN_ID", "84")
        return state

    def publish(self, client, data):
        if time.monotonic() - self.received_at > 0.8:
            raise ValueError("地面电脑与机载节点的 ROS 链路未就绪")
        if data.get("type") == "command" and data.get("action") not in PUBLIC_ACTIONS:
            raise ValueError("网页只能发送普通控制请求")
        self.sequence += 1
        # Preserve the challenge seen by the browser when it made this request.
        # Restamping buffered WebSocket messages after a gateway pause would
        # incorrectly turn old operator input into a fresh flight command.
        if data.get("type") in ("disconnect", "gateway_heartbeat"):
            data = {**data, "epoch": self.latest["epoch"], "challenge": self.latest["challenge"]}
        packet = {**data, "version": 1, "gateway": self.gateway_id, "client": client, "seq": self.sequence}
        self.publisher.publish(String(data=json.dumps(packet, allow_nan=False)))
        return self.sequence

    async def request(self, client, data):
        # A received result is an onboard validation/acceptance, not a local send ACK.
        seq = self.publish(client, data)
        key = (client, seq)
        future = asyncio.get_running_loop().create_future()
        self.pending[key] = future
        try:
            result = await asyncio.wait_for(future, 1.2)
            if not result["ok"]:
                raise ValueError(result["error"])
        except asyncio.TimeoutError:
            raise ValueError("未收到机载端确认；请以实时飞行状态为准") from None
        finally:
            self.pending.pop(key, None)

    def heartbeat(self, client, data):
        # Browser heartbeats only maintain the UI's operator lease.
        try:
            self.publish(client, data)
        except ValueError:
            pass

    def gateway_heartbeat(self):
        try:
            self.publish("gateway:" + self.gateway_id, {"type": "gateway_heartbeat"})
        except ValueError:
            pass

    def disconnect(self, client):
        try:
            self.publish(client, {"type": "disconnect"})
        except ValueError:
            pass
