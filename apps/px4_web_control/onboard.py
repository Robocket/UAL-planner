"""Aircraft-side executor: public high-level requests -> one local PX4 publisher."""
import json
import os
import signal
import time
import uuid

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

if os.environ.get("UAL_PX4_TRANSPORT", "dds") == "mavlink":
    from .mavlink_bridge import MAVLinkBridge as PX4Bridge
else:
    from .ros_bridge import PX4Bridge
from .transport import FreshnessGate, public_topics, topic_root


class FlightExecutor(PX4Bridge):
    def __init__(self, namespace, context):
        super().__init__(namespace, context)
        self.guard_at = -1e9
        self.safety_prefix = f"{topic_root(namespace)}/safety"
        self.create_subscription(Empty, f"{self.safety_prefix}/watchdog_alive", self.guard_alive, 1)
        self.create_subscription(String, f"{self.safety_prefix}/request", self.emergency_request, 10)
        self.create_service(Trigger, f"{self.safety_prefix}/return_home_hold", self.emergency_service)
        self.status_pub = self.create_publisher(String, f"{self.safety_prefix}/status", 1)
        self.create_timer(0.1, self.local_status)

    def guard_alive(self, _message):
        self.guard_at = time.monotonic()

    def guard_ready(self):
        return time.monotonic() - self.guard_at < 1.5

    def emergency_request(self, message):
        if getattr(self, "read_only", False):
            return
        try:
            request = json.loads(message.data)
            if not isinstance(request, dict) or request.get("action") not in ("return_home_hold", "land"):
                raise ValueError("不支持的应急动作")
            for name in ("source", "reason", "id"):
                if not isinstance(request.get(name), str) or not 1 <= len(request[name]) <= 200:
                    raise ValueError(f"无效应急请求字段：{name}")
            rc = getattr(self, 'virtual_rc', None)
            if rc and rc.active:
                rc.land(request['reason'], emergency=True)
            elif request['action'] == 'land':
                if self.controller.telemetry.armed:
                    self.controller.emergency.fallback_land(self.controller, request['reason'])
            else:
                self.controller.emergency.request(self.controller, request["source"], request["reason"], request["id"])
        except (ValueError, TypeError) as error:
            self.get_logger().warning(str(error))

    def emergency_service(self, _request, response):
        if getattr(self, "read_only", False):
            response.success, response.message = False, "MAVLink 当前为只读遥测模式"
            return response
        rc = getattr(self, 'virtual_rc', None)
        if rc and rc.active:
            if not self.controller.telemetry.armed:
                response.success, response.message = True, '无人机未解锁，无需应急降落'
                return response
            rc.land('机载本地应急服务调用；定高模式请求降落', emergency=True)
            response.message = '定高模式已请求降落'
        else:
            response.message = self.controller.emergency.request(
                self.controller, "local_service", "机载本地应急服务调用", uuid.uuid4().hex)
        response.success = True
        return response

    def local_status(self):
        c = self.controller
        # A separate health fault can use the same action; no link policy here.
        if c.telemetry.armed and not self.guard_ready() and not getattr(self, "read_only", False):
            rc = getattr(self, 'virtual_rc', None)
            if rc and rc.active:
                rc.land('机载链路监测进程心跳丢失', emergency=True)
            else:
                c.emergency.request(c, "watchdog_health", "机载链路监测进程心跳丢失", "watchdog-" + str(self.guard_at))
        self.status_pub.publish(String(data=json.dumps(self.flight_state(), allow_nan=False)))

    def flight_state(self):
        state = self.controller.state()
        if self.controller.telemetry.nav == 1:
            state['mode'] = '定高'
        if hasattr(self, "bridge_state"):
            state["bridge"] = self.bridge_state()
            # Battery/heartbeat diagnostics remain visible without valid VINS/GPS.
            state["power"] = self.controller.power.state(
                state["bridge"]["link_connected"], self.controller.telemetry.armed)
            if state["bridge"]["read_only"]:
                state["ready"] = False
        else:
            state["bridge"] = {"transport": "dds", "read_only": False}
        rc = getattr(self, 'virtual_rc', None)
        state['virtual_rc'] = rc.state() if rc else {'available': False, 'active': False}
        if rc and rc.active:
            state['ready'] = False
        return state


class RequestReceiver(Node):
    def __init__(self, flight, namespace, context):
        super().__init__("ual_aircraft_command_receiver", context=context)
        self.flight = flight
        self.gate = FreshnessGate()
        self.topics = public_topics(namespace)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.state_pub = self.create_publisher(String, self.topics["state"], qos)
        self.result_pub = self.create_publisher(String, self.topics["result"], 20)
        request_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(String, self.topics["request"], self.receive, request_qos)
        self.create_timer(0.1, self.publish_state)

    def receive(self, message):
        packet = {}
        try:
            if len(message.data) > 4096:
                raise ValueError("请求过大")
            packet = json.loads(message.data)
            client = self.gate.validate(packet)
            c = self.flight.controller
            kind = packet["type"]
            if kind == "claim":
                c.claim(client)
            elif kind == "gateway_heartbeat":
                c.gateway_heartbeat(packet["gateway"])
                return
            elif kind == "heartbeat":
                c.heartbeat(client)
                return
            elif kind == "disconnect":
                rc = getattr(self.flight, 'virtual_rc', None)
                if rc and rc.active and c.owner == client:
                    rc.axes = [0.] * 4
                c.disconnect(client)
                return
            else:
                if getattr(self.flight, "read_only", False):
                    raise ValueError("MAVLink 当前为只读遥测模式；飞行指令已禁用")
                if packet["action"] in ("takeoff", "resume", "rc_enable", "rc_arm") and not self.flight.guard_ready():
                    raise ValueError("机载链路监测节点尚未就绪")
                rc = getattr(self.flight, 'virtual_rc', None)
                if packet['action'].startswith('rc_'):
                    if rc is None:
                        raise ValueError('虚拟遥控器仅支持 MAVLink 后端')
                    rc.command(client, packet)
                elif rc and rc.active:
                    if packet['action'] == 'land':
                        rc.command(client, {**packet, 'action': 'rc_land'})
                    else:
                        raise ValueError('虚拟遥控器已启用；落地停用后才能切换位置控制')
                else:
                    c.command(client, packet)
                c.heartbeat(client)
                c.bind_gateway(packet["gateway"])
            result = {"ok": True}
        except (ValueError, TypeError, KeyError) as error:
            result = {"ok": False, "error": str(error)}
        if isinstance(packet, dict) and isinstance(packet.get("client"), str):
            self.result_pub.publish(String(data=json.dumps({**result, "client": packet["client"], "seq": packet.get("seq")})))

    def publish_state(self):
        state = self.flight.flight_state()
        state.update(epoch=self.gate.epoch, challenge=self.gate.issue(),
                     guard_ready=self.flight.guard_ready(), topics=self.topics,
                     domain=os.environ.get("UAL_CONTROL_DOMAIN_ID", "84"))
        state["ready"] = state["ready"] and state["guard_ready"]
        self.state_pub.publish(String(data=json.dumps(state, allow_nan=False)))


def main():
    namespace = os.environ.get("UAL_NAMESPACE", "ual_sim").strip("/")
    private, public = Context(), Context()
    # Domain 83 stays on the aircraft. Only domain 84 is discoverable over Wi-Fi.
    peers = os.environ.pop("ROS_STATIC_PEERS", None)
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    rclpy.init(context=private, domain_id=int(os.environ.get("UAL_PX4_DOMAIN_ID", "83")), args=[])
    flight = FlightExecutor(namespace, private)
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = os.environ.get("UAL_CONTROL_DISCOVERY_RANGE", "SUBNET")
    if peers:
        os.environ["ROS_STATIC_PEERS"] = peers
    rclpy.init(context=public, domain_id=int(os.environ.get("UAL_CONTROL_DOMAIN_ID", "84")), args=[])
    receiver = RequestReceiver(flight, namespace, public)
    local_executor, remote_executor = SingleThreadedExecutor(context=private), SingleThreadedExecutor(context=public)
    local_executor.add_node(flight)
    remote_executor.add_node(receiver)
    running = True

    def terminate(_signum, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGINT, terminate)
    try:
        while running and private.ok() and public.ok():
            local_executor.spin_once(timeout_sec=0)
            remote_executor.spin_once(timeout_sec=0)
            time.sleep(0.002)
    finally:
        local_executor.shutdown()
        remote_executor.shutdown()
        receiver.destroy_node()
        flight.destroy_node()
        public.try_shutdown()
        private.try_shutdown()


if __name__ == "__main__":
    main()
