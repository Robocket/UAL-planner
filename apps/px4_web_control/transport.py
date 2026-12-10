"""Public control protocol, independent of PX4 message types and wall-clock sync."""
import secrets
import time
from collections import OrderedDict, deque

PUBLIC_ACTIONS = {"takeoff", "land", "hold", "goto", "manual", "resume"}
PUBLIC_ACTIONS |= {'rc_enable', 'rc_disable', 'rc_arm', 'rc_disarm', 'rc_input', 'rc_center', 'rc_land'}


class FreshnessGate:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.epoch = secrets.token_hex(16)
        self.challenges = deque(maxlen=20)
        self.sequences = OrderedDict()

    def issue(self):
        token = secrets.token_hex(12)
        self.challenges.append((token, self.clock()))
        return token

    def validate(self, packet):
        if not isinstance(packet, dict) or packet.get("version") != 1 or packet.get("epoch") != self.epoch:
            raise ValueError("机载节点会话已改变，请等待新遥测")
        client, seq = packet.get("client"), packet.get("seq")
        gateway = packet.get("gateway")
        if not isinstance(gateway, str) or not 1 <= len(gateway) <= 64:
            raise ValueError("无效地面发布进程标识")
        if not isinstance(client, str) or not 1 <= len(client) <= 80:
            raise ValueError("无效控制会话")
        sequence_key = (gateway, client)
        if type(seq) is not int or seq <= self.sequences.get(sequence_key, 0):
            raise ValueError("重复或乱序控制请求")
        if not any(token == packet.get("challenge") and self.clock() - at < 1.0
                   for token, at in self.challenges):
            raise ValueError("控制请求已过期，等待实时链路恢复")
        kind = packet.get("type")
        if kind not in {"claim", "heartbeat", "gateway_heartbeat", "command", "disconnect"}:
            raise ValueError("未知请求类型")
        if kind == "gateway_heartbeat" and client != "gateway:" + gateway:
            raise ValueError("发布进程心跳不能使用浏览器会话标识")
        if kind == "command" and packet.get("action") not in PUBLIC_ACTIONS:
            raise ValueError("网页控制接口不接受此动作")
        self.sequences[sequence_key] = seq
        self.sequences.move_to_end(sequence_key)
        if len(self.sequences) > 1024:
            self.sequences.popitem(last=False)
        return client


def topic_root(namespace):
    """Return '' for PX4's default namespace or '/name' for a named one."""
    namespace = (namespace or "").strip("/")
    return f"/{namespace}" if namespace else ""


def public_topics(namespace):
    root = topic_root(namespace)
    return {name: f"{root}/control/{name}" for name in ("request", "state", "result")}


def disconnected_state():
    return {"connected": False, "armed": False, "landed": True, "ready": False,
            "mode": "未知", "nav": 0, "operation": "idle", "north": 0.0,
            "east": 0.0, "height": 0.0, "yaw": 0.0, "speed": 0.0,
            "target": None, "streaming": False, "published": 0, "logs": [],
            "last_ack": None, "owner": None, "link_age": 999,
            "emergency": {"active": False, "stage": "unknown", "source": "", "reason": ""}}
