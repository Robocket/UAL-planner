"""Manage only process groups started by this local simulator."""
import argparse
import fcntl
import ipaddress
import json
import os
import signal
import socket
import subprocess
import sys
import time
import urllib.request
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "sim"
REGISTRY = SIM / "runtime/processes.json"


def identity(pid):
    try:
        # comm may contain spaces; starttime is field 22, after the final ')'.
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        return None if fields[0] == "Z" else fields[19]
    except (FileNotFoundError, ProcessLookupError):
        return None


def records():
    return json.loads(REGISTRY.read_text()) if REGISTRY.exists() else []


def alive(record):
    return record.get("start") is not None and identity(record["pid"]) == record["start"]


def group_owned(record):
    if alive(record):
        return True
    # A Gazebo child can survive an unexpected PX4 exit. Identify the inherited
    # per-launch token before stopping an orphaned process group.
    if not record.get("token"):
        return False
    marker = f'UAL_SIM_INSTANCE={record["token"]}'.encode()
    for path in Path("/proc").glob("[0-9]*"):
        try:
            if os.getpgid(int(path.name)) == record["pid"] and marker in (path / "environ").read_bytes().split(b"\0"):
                return True
        except (OSError, ValueError):
            continue
    return False


def stop():
    processes = records()
    owned = [record for record in processes if group_owned(record)]
    # Stop ground and onboard applications before tearing down the simulator.
    for record in reversed(owned):
        try:
            os.killpg(record["pid"], signal.SIGTERM)
        except ProcessLookupError:
            pass
        time.sleep(0.4)
    time.sleep(1)
    for record in owned:
        try:
            os.killpg(record["pid"], signal.SIGKILL)
        except ProcessLookupError:
            pass
    REGISTRY.unlink(missing_ok=True)
    print("本工作区仿真进程已停止。")


def check_port(port, kind, host="127.0.0.1"):
    with socket.socket(socket.AF_INET, kind) as sock:
        if kind == socket.SOCK_STREAM:
            # Match aiohttp's listener: old HTTP connections in TIME_WAIT must
            # not prevent a clean restart, while active listeners still conflict.
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind((host, port))
        except OSError as error:
            raise RuntimeError(f"端口 {port} 已被占用，请先停止对应服务") from error


def print_lan_urls(port):
    """Show current physical network addresses, excluding Docker/VPN adapters."""
    host = os.environ.get("UAL_WEB_HOST", "0.0.0.0")
    if host == "127.0.0.1":
        return
    if host != "0.0.0.0":
        print(f"手机同 Wi-Fi 访问：http://{host}:{port}")
        return
    try:
        interfaces = json.loads(subprocess.check_output(
            ["ip", "-j", "-4", "address", "show", "up"], text=True, timeout=2))
        for interface in interfaces:
            if not (Path("/sys/class/net") / interface["ifname"] / "device").exists():
                continue
            for address in interface.get("addr_info", []):
                if address.get("scope") == "global":
                    print(f'手机同 Wi-Fi 访问：http://{address["local"]}:{port}')
    except (OSError, ValueError, subprocess.SubprocessError):
        pass


def start(headless, no_web=False):
    if any(group_owned(record) for record in records()):
        raise RuntimeError("仿真已有进程运行；使用 status 查看，或先 stop")
    build = SIM / "sources/PX4-Autopilot/build/px4_sitl_default"
    px4 = build / "bin/px4"
    agent = SIM / "install/agent/bin/MicroXRCEAgent"
    if not px4.is_file() or not agent.is_file():
        raise RuntimeError("缺少仿真构建，请运行 ./scripts/setup_px4_sim.sh")
    port = int(os.environ.get("UAL_WEB_PORT", "8765"))
    web_host = os.environ.get("UAL_WEB_HOST", "0.0.0.0")
    web_url = f'http://{"127.0.0.1" if web_host == "0.0.0.0" else web_host}:{port}'
    if not no_web:
        check_port(port, socket.SOCK_STREAM, web_host)
    check_port(8889, socket.SOCK_DGRAM)
    REGISTRY.parent.mkdir(parents=True, exist_ok=True)
    (SIM / "logs").mkdir(exist_ok=True)
    sitl_parameters = {
        "COM_RC_IN_MODE": "4", "COM_RCL_EXCEPT": "4",
        "COM_OF_LOSS_T": "0.5", "COM_OBL_RC_ACT": "4", "NAV_DLL_ACT": "0",
    }
    # rcS imports PX4_PARAM_* before the x500 airframe defaults. On a clean
    # parameter store NAV_DLL_ACT=0 can be replaced by set-default ... 2.
    # Reapply this simulator's configuration after the standard startup script.
    startup = SIM / "runtime/rcS.web-sim"
    startup.write_text('#!/bin/sh\n. "${R}etc/init.d-posix/rcS"\n'
                       + ''.join(f'param set {name} {value}\n' for name, value in sitl_parameters.items()))
    processes = []

    def launch(name, command, cwd=ROOT, extra=None):
        token = uuid.uuid4().hex
        env = {**os.environ, **(extra or {}), "UAL_SIM_INSTANCE": token}
        with (SIM / "logs" / f"{name}.log").open("ab", buffering=0) as log:
            process = subprocess.Popen(command, cwd=cwd, env=env, stdin=subprocess.DEVNULL,
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append({"name": name, "pid": process.pid, "start": identity(process.pid), "token": token})
        REGISTRY.write_text(json.dumps(processes, indent=2) + "\n")

    try:
        launch("agent", [str(agent), "udp4", "-p", "8889"])
        launch("px4", [str(px4), "-d", "-s", str(startup)], build / "rootfs", {
            "PX4_SIM_MODEL": "gz_x500", "PX4_GZ_WORLD": "default",
            "PX4_GZ_FOLLOW": "" if headless else "1",
            "HEADLESS": "1",
            **{f"PX4_PARAM_{name}": value for name, value in sitl_parameters.items()},
        })
        if not headless:
            launch("gazebo_gui", ["gz", "sim", "-g"])
        launch("watchdog", [sys.executable, "-m", "px4_web_control.watchdog_node"])
        launch("onboard", [sys.executable, "-m", "px4_web_control.onboard"])
        if not no_web:
            launch("web", [sys.executable, "-m", "px4_web_control"])
        # Read readiness locally even when the web gateway runs on another PC.
        import rclpy
        from std_msgs.msg import String
        rclpy.init(args=[], domain_id=83)
        probe = rclpy.create_node("ual_sim_startup_probe")
        status = {}

        def update(message):
            status.update(json.loads(message.data))

        probe.create_subscription(String, "/ual_sim/safety/status", update, 1)
        deadline = time.monotonic() + 50
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.1)
            failed = [record["name"] for record in processes if not alive(record)]
            if failed:
                raise RuntimeError(f"启动失败：{failed}，请查看 sim/logs/")
            try:
                if no_web and status.get("connected"):
                    print("机载仿真已启动，等待地面电脑 ROS 域 84 的控制请求。")
                    return
                opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
                with opener.open(web_url + "/api/status", timeout=0.5) as response:
                    state = json.load(response)
                if state["connected"]:
                    print(f"仿真已启动：{web_url}  (机载域 83 / 控制域 84)")
                    print_lan_urls(port)
                    return
            except (OSError, ValueError):
                pass
            time.sleep(0.5)
        raise RuntimeError("50 秒内未收到 PX4 有效遥测，请查看 sim/logs/px4.log 和 web.log")
    except BaseException:
        stop()
        raise
    finally:
        if "probe" in locals():
            probe.destroy_node()
            rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description="本地 PX4 + Gazebo + Web 控制台")
    parser.add_argument("action", choices=["start", "stop", "status", "web-lan"])
    parser.add_argument("--headless", action="store_true", help="不打开 Gazebo 桌面窗口")
    parser.add_argument("--no-web", action="store_true", help="网页网关在另一台地面电脑上运行")
    parser.add_argument("--host", help="web-lan 使用的电脑局域网 IPv4 地址")
    args = parser.parse_args()
    if args.action == "start":
        start(args.headless, args.no_web)
    elif args.action == "stop":
        stop()
    elif args.action == "web-lan":
        start_lan_gateway(args.host)
    else:
        for record in records():
            print(f'{record["name"]}: {"running" if alive(record) else "stopped"} (PID {record["pid"]})')
        port = int(os.environ.get("UAL_WEB_PORT", "8765"))
        print(f"http://127.0.0.1:{port} · 日志：{SIM / 'logs'}")
        print_lan_urls(port)


def start_lan_gateway(host):
    """Add a LAN listener to an existing loopback-only deployment without restart."""
    try:
        address = ipaddress.IPv4Address(host)
    except (ipaddress.AddressValueError, TypeError):
        raise RuntimeError("请通过 --host 指定电脑的局域网 IPv4 地址") from None
    if address.is_loopback or address.is_unspecified or address.is_multicast:
        raise RuntimeError("web-lan 需要具体的局域网网卡地址")
    processes = records()
    if not any(record["name"] == "onboard" and alive(record) for record in processes):
        raise RuntimeError("机载仿真未运行，请先使用 start")
    if any(record["name"] == "web_lan" and group_owned(record) for record in processes):
        raise RuntimeError("已有附加局域网入口，请使用 status 查看")
    port = int(os.environ.get("UAL_WEB_PORT", "8765"))
    check_port(port, socket.SOCK_STREAM, str(address))
    token = uuid.uuid4().hex
    env = {**os.environ, "UAL_SIM_INSTANCE": token, "UAL_WEB_HOST": str(address),
           "UAL_GATEWAY_NAME": "ual_ground_web_gateway_lan"}
    with (SIM / "logs/web_lan.log").open("ab", buffering=0) as log:
        process = subprocess.Popen([sys.executable, "-m", "px4_web_control"], cwd=ROOT, env=env,
                                   stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
    record = {"name": "web_lan", "pid": process.pid, "start": identity(process.pid), "token": token}
    processes.append(record)
    REGISTRY.write_text(json.dumps(processes, indent=2) + "\n")
    url = f"http://{address}:{port}"
    # Do not send local Wi-Fi HTTP requests through a desktop HTTP proxy.
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError("局域网入口启动失败，请查看 sim/logs/web_lan.log")
            try:
                with opener.open(url + "/api/status", timeout=.5) as response:
                    if json.load(response)["connected"]:
                        print(f"手机连接同一 Wi-Fi 后打开：{url}")
                        return
            except (OSError, ValueError):
                pass
            time.sleep(.2)
        raise RuntimeError("局域网入口未在 15 秒内就绪，请查看 sim/logs/web_lan.log")
    except BaseException:
        if group_owned(record):
            os.killpg(process.pid, signal.SIGTERM)
        REGISTRY.write_text(json.dumps([r for r in processes if r is not record], indent=2) + "\n")
        raise


if __name__ == "__main__":
    try:
        REGISTRY.parent.mkdir(parents=True, exist_ok=True)
        with (REGISTRY.parent / "supervisor.lock").open("w") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError("另一条仿真管理命令正在执行，请稍后重试")
            main()
    except RuntimeError as error:
        sys.exit(str(error))
