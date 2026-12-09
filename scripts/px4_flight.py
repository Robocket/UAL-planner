"""Run the real-aircraft control chain: DDS Agent, watchdog and onboard executor.

The web gateway is a separate service (`scripts/px4_web.sh`).  This manager does
not configure PX4 or arm the vehicle; it only starts the three long-running
processes and exposes a read-only diagnostic probe.
"""
import argparse
import glob
import json
import os
import socket
import subprocess
import sys
import time
import uuid
from pathlib import Path

from px4_runtime import (
    ROOT, SIM, SupervisorLock, alive, check_port, identity, owned, records,
    save, stop_service, topic_root,
)

AGENT = SIM / "install/agent/bin/MicroXRCEAgent"
PX4_SETUP = SIM / "ros_ws/install/setup.bash"


def serial_candidates():
    found = []
    for pattern in ("/dev/serial/by-id/*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        for path in glob.glob(pattern):
            resolved = str(Path(path).resolve())
            if resolved not in found:
                found.append(resolved)
    return sorted(found)


def launch(device, baud, udp):
    """Start agent + watchdog + onboard; caller holds the supervisor lock."""
    if not AGENT.is_file() or not PX4_SETUP.is_file():
        raise RuntimeError("机载控制链依赖未构建，请先运行 ./scripts/setup_px4_flight.sh")
    if udp:
        check_port(8889, socket.SOCK_DGRAM)
        agent_command = [str(AGENT), "udp4", "-p", "8889"]
        endpoint = "UDP 8889（无飞控自检模式）"
    else:
        if not device:
            candidates = serial_candidates()
            if not candidates:
                raise RuntimeError(
                    "未发现飞控串口。接好飞控后重试，或用 --udp 启动无飞控自检。")
            if len(candidates) > 1:
                raise RuntimeError("发现多个串口，请用 --device 指定：\n" + "\n".join(candidates))
            device = candidates[0]
        if not Path(device).exists():
            raise RuntimeError(f"串口不存在：{device}")
        if not os.access(device, os.R_OK | os.W_OK):
            raise RuntimeError(
                f"串口 {device} 无读写权限；把当前用户加入 dialout 并重新登录/重连 SSH")
        agent_command = [str(AGENT), "serial", "--dev", device, "--baudrate", str(baud)]
        endpoint = f"{device} @ {baud}"

    (SIM / "logs").mkdir(parents=True, exist_ok=True)
    entries = records()
    processes = []

    def start(name, command):
        token = uuid.uuid4().hex
        env = {**os.environ, "UAL_SIM_INSTANCE": token}
        with (SIM / "logs" / f"{name}.log").open("ab", buffering=0) as log:
            process = subprocess.Popen(command, cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        record = {"name": name, "pid": process.pid, "start": identity(process.pid),
                  "token": token, "service": "flight"}
        entries.append(record)
        save(entries)
        processes.append(record)

    start("agent", agent_command)
    start("watchdog", [str(ROOT / "scripts/px4_control.sh"), "watchdog"])
    start("onboard", [str(ROOT / "scripts/px4_control.sh"), "onboard"])
    return processes, endpoint


def start(device, baud, udp):
    processes = []
    launched = False
    try:
        with SupervisorLock():
            if owned("flight"):
                raise RuntimeError("机载控制链已有进程运行；使用 status 查看，或先 stop")
            launched = True
            processes, endpoint = launch(device, baud, udp)
        time.sleep(1.0)
        failed = [record["name"] for record in processes if not alive(record)]
        if failed:
            raise RuntimeError(f"启动失败：{failed}，请查看 sim/logs/")
    except BaseException:
        if launched:
            with SupervisorLock():
                stop_service("flight")
        raise
    print(f"机载控制链已启动：{endpoint}")
    print("等待 PX4 遥测；使用 ./scripts/px4_flight.sh status 检查域 83 话题。")
    print("地面网页：UAL_CONTROL_DISCOVERY_RANGE=SUBNET ./scripts/px4_web.sh start")


def stop():
    with SupervisorLock():
        count = stop_service("flight")
    print("机载控制链已停止。" if count else "没有运行中的机载控制链进程。")


def probe(namespace):
    import rclpy
    from std_msgs.msg import String

    domain = int(os.environ.get("UAL_PX4_DOMAIN_ID", "83"))
    root = topic_root(namespace)
    # PX4 1.17 appends _v1 to messages whose MESSAGE_VERSION is 1.
    try:
        from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
        from px4_web_control.ros_bridge import topic as px4_topic
        local_topic = px4_topic(namespace, "out", "vehicle_local_position", VehicleLocalPosition)
        vehicle_status_topic = px4_topic(namespace, "out", "vehicle_status", VehicleStatus)
    except ImportError:
        local_topic = f"{root}/fmu/out/vehicle_local_position"
        vehicle_status_topic = f"{root}/fmu/out/vehicle_status"
    status_topic = f"{root}/safety/status"
    rclpy.init(args=[], domain_id=domain)
    node = rclpy.create_node("ual_flight_probe")
    state = {}

    def update(message):
        try:
            state.update(json.loads(message.data))
        except (ValueError, TypeError):
            pass

    node.create_subscription(String, status_topic, update, 1)
    try:
        deadline = time.monotonic() + 1.2
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if state:
            print(f'机载状态：connected={state.get("connected")} '
                  f'armed={state.get("armed")} ready={state.get("ready")} '
                  f'operation={state.get("operation")}')
        else:
            print(f"未收到 {status_topic}；检查 onboard 是否运行、域 {domain} 是否一致。")
        print(f"{local_topic} 发布者数量：{node.count_publishers(local_topic)}")
        print(f"{vehicle_status_topic} 发布者数量："
              f"{node.count_publishers(vehicle_status_topic)}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def status():
    entries = records()
    flight = [record for record in entries if record.get("service") == "flight"]
    if not flight:
        print("机载控制链未由本工作区启动。")
    for record in flight:
        state = "running" if alive(record) else "stopped"
        print(f'{record["name"]}: {state} (PID {record["pid"]})')
    print(f"机载域 {os.environ.get('UAL_PX4_DOMAIN_ID', '83')} · 日志：{SIM / 'logs'}")
    namespace = os.environ.get("UAL_NAMESPACE", "ual_sim").strip("/")
    try:
        probe(namespace)
    except Exception as error:  # ROS/rclpy may be unavailable on a tooling machine.
        print(f"ROS 诊断不可用：{error}")


def main():
    parser = argparse.ArgumentParser(description="PX4 实机机载控制链（网页为独立服务）")
    parser.add_argument("action", choices=["start", "stop", "status"])
    parser.add_argument("--device", help="飞控串口；默认自动选择唯一的 /dev/serial/by-id 设备")
    parser.add_argument("--baud", type=int, default=921600, help="串口波特率，默认 921600")
    parser.add_argument("--udp", action="store_true", help="不接飞控，用 UDP 8889 做进程自检")
    args = parser.parse_args()
    if args.action == "start":
        start(args.device, args.baud, args.udp)
    elif args.action == "stop":
        stop()
    else:
        status()


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as error:
        sys.exit(str(error))
