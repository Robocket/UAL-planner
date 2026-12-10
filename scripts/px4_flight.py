"""Run USB MAVLink (default) or an explicit DDS real-aircraft control chain.

The web gateway is a separate service (`scripts/px4_web.sh`).  This manager does
not write persistent PX4 parameters or arm the vehicle on startup. It starts
the transport/executor and watchdog, and exposes a diagnostic probe.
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
    found, resolved_paths = [], set()
    for pattern in ("/dev/serial/by-id/*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        for path in glob.glob(pattern):
            resolved = str(Path(path).resolve())
            if resolved not in resolved_paths:
                found.append(path)
                resolved_paths.add(resolved)
    return sorted(found)


def launch(device, baud, udp, transport="mavlink", read_only=False):
    """Start transport + watchdog + onboard; caller holds the supervisor lock."""
    if transport == "dds" and (not AGENT.is_file() or not PX4_SETUP.is_file()):
        raise RuntimeError("机载控制链依赖未构建，请先运行 ./scripts/setup_px4_flight.sh")
    if udp and transport != "dds":
        raise RuntimeError("--udp 仅用于 DDS 无飞控自检；USB MAVLink 使用 --read-only 检查遥测")
    if udp:
        check_port(8889, socket.SOCK_DGRAM)
        agent_command = [str(AGENT), "udp4", "-p", "8889"]
        endpoint = "UDP 8889（无飞控自检模式）"
    else:
        if not device:
            candidates = serial_candidates()
            if transport == "mavlink":
                px4_usb = [path for path in candidates
                           if "/serial/by-id/" in path and "px4" in path.lower()]
                if px4_usb:
                    candidates = px4_usb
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
        if transport == "mavlink":
            # Validate imports in the interpreter used by the onboard process.
            try:
                import pymavlink  # noqa: F401
            except ImportError as error:
                raise RuntimeError("缺少 pymavlink；先运行 ./scripts/setup_px4_flight.sh") from error
            busy = subprocess.run(["fuser", device], capture_output=True, text=True)
            if busy.returncode == 0:
                raise RuntimeError(f"串口 {device} 已被占用（PID {busy.stdout.strip()}），先关闭占用它的 QGC/程序")
        else:
            agent_command = [str(AGENT), "serial", "--dev", device, "--baudrate", str(baud)]
        endpoint = f"{device} @ {baud}"

    (SIM / "logs").mkdir(parents=True, exist_ok=True)
    entries = records()
    processes = []

    def start(name, command):
        token = uuid.uuid4().hex
        env = {**os.environ, "UAL_SIM_INSTANCE": token,
               "UAL_PX4_TRANSPORT": transport, "UAL_MAVLINK_DEVICE": device or "",
               "UAL_MAVLINK_BAUD": str(baud), "UAL_MAVLINK_READ_ONLY": "1" if read_only else "0"}
        with (SIM / "logs" / f"{name}.log").open("ab", buffering=0) as log:
            process = subprocess.Popen(command, cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        record = {"name": name, "pid": process.pid, "start": identity(process.pid),
                  "token": token, "service": "flight", "transport": transport,
                  "device": device, "read_only": read_only}
        entries.append(record)
        save(entries)
        processes.append(record)

    if transport == "dds":
        start("agent", agent_command)
    start("watchdog", [str(ROOT / "scripts/px4_control.sh"), "watchdog"])
    start("onboard", [str(ROOT / "scripts/px4_control.sh"), "onboard"])
    return processes, f"{transport.upper()} {endpoint}" + ("（只读遥测）" if read_only else "")


def start(device, baud, udp, transport="mavlink", read_only=False):
    processes = []
    launched = False
    try:
        with SupervisorLock():
            if owned("flight"):
                raise RuntimeError("机载控制链已有进程运行；使用 status 查看，或先 stop")
            if owned("sim"):
                raise RuntimeError("仿真控制链正在运行；先停止仿真，避免同域双执行器")
            launched = True
            processes, endpoint = launch(device, baud, udp, transport, read_only)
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
    print("等待 PX4 遥测；使用 ./scripts/px4_flight.sh status 检查连接和定位有效性。")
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
        bridge = state.get("bridge", {})
        if bridge.get("transport") == "mavlink":
            print(f'MAVLink：link_connected={bridge.get("link_connected")} '
                  f'device={bridge.get("device")} read_only={bridge.get("read_only")}')
            print("收到消息：" + json.dumps(bridge.get("messages", {})))
            if bridge.get("error"):
                print("连接错误：" + bridge["error"])
            print("MAVLink 后端不发布 /fmu/*；connected 需要有效且实时的本地定位。")
        else:
            from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
            from px4_web_control.ros_bridge import topic as px4_topic
            for name, cls in (("vehicle_local_position", VehicleLocalPosition), ("vehicle_status", VehicleStatus)):
                path = px4_topic(namespace, "out", name, cls)
                print(f"{path} 发布者数量：{node.count_publishers(path)}")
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
        print(f'{record["name"]}: {state} (PID {record["pid"]}, {record.get("transport", "dds")})')
    print(f"机载域 {os.environ.get('UAL_PX4_DOMAIN_ID', '83')} · 日志：{SIM / 'logs'}")
    namespace = os.environ.get("UAL_NAMESPACE", "ual_sim").strip("/")
    try:
        probe(namespace)
    except Exception as error:  # ROS/rclpy may be unavailable on a tooling machine.
        print(f"ROS 诊断不可用：{error}")


def main():
    parser = argparse.ArgumentParser(description="PX4 实机机载控制链（网页为独立服务）")
    parser.add_argument("action", choices=["start", "stop", "status", "configure-rc"])
    parser.add_argument('--apply', action='store_true', help='configure-rc 显式写入并核验虚拟遥控器参数')
    parser.add_argument("--device", help="飞控串口；默认自动选择唯一的 /dev/serial/by-id 设备")
    parser.add_argument("--baud", type=int, default=921600, help="串口波特率，默认 921600")
    parser.add_argument("--udp", action="store_true", help="不接飞控，用 UDP 8889 做进程自检")
    parser.add_argument("--transport", choices=["mavlink", "dds"],
                        help="实机默认 mavlink；--udp 自检默认 dds")
    parser.add_argument("--read-only", action="store_true", help="MAVLink 只接收遥测，禁用飞行指令")
    args = parser.parse_args()
    if args.action == "start":
        if args.baud <= 0:
            parser.error("波特率必须大于 0")
        transport = args.transport or ("dds" if args.udp else "mavlink")
        if args.read_only and transport != "mavlink":
            parser.error("--read-only 仅用于 MAVLink")
        start(args.device, args.baud, args.udp, transport, args.read_only)
    elif args.action == "stop":
        stop()
    elif args.action == 'configure-rc':
        with SupervisorLock():
            if owned('flight') or owned('sim'):
                raise RuntimeError('配置前先停止机载/仿真控制链，释放串口')
            candidates = [p for p in serial_candidates() if 'px4' in p.lower()]
            device = args.device or (candidates[0] if len(candidates) == 1 else None)
            if not device:
                raise RuntimeError('请用 --device 指定飞控 USB 串口')
            busy = subprocess.run(['fuser', device], capture_output=True)
            if busy.returncode == 0:
                raise RuntimeError('串口被占用，请先关闭 QGC/其他串口程序')
            from configure_px4_virtual_rc import configure
            configure(device, args.baud, args.apply)
    else:
        status()


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as error:
        sys.exit(str(error))
