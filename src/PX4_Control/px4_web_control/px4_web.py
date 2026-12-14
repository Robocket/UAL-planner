"""Start and stop only the ground web console.

The Gazebo/PX4 simulation is a separate service (`scripts/px4_sim.sh`).  The
web gateway can run before, after, or without the simulation; it reconnects on
its own when the simulation appears.
"""
import argparse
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

from .px4_runtime import (
    ROOT, SIM, SupervisorLock, alive, browse_url, check_port, identity, owned,
    print_lan_urls, records, save, service_of, stop_service,
)


def env_host():
    return os.environ.get("UAL_WEB_HOST", "0.0.0.0")


def env_port():
    return int(os.environ.get("UAL_WEB_PORT", "8765"))


def record_host_port(record):
    return (record.get("host") or env_host(),
            int(record.get("port") or env_port()))


def fetch_state(host, port, timeout=0.5):
    # Do not send local Wi-Fi HTTP requests through a desktop HTTP proxy.
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(browse_url(host, port) + "/api/status", timeout=timeout) as response:
        data = json.load(response)
    if not isinstance(data, dict):
        raise ValueError("网页状态不是 JSON 对象")
    return data


def wait_http(host, port, record, timeout=20):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if not alive(record):
            raise RuntimeError("网页启动失败，请查看 sim/logs/web.log")
        try:
            return fetch_state(host, port)
        except (OSError, ValueError):
            time.sleep(0.2)
    raise RuntimeError("网页未在 20 秒内就绪，请查看 sim/logs/web.log")


def aircraft_connected(state):
    """Fresh executor state, not the position controller's readiness flag."""
    return bool(state.get('aircraft_connected', state.get('connected', False)))


def connection_summary(state):
    if not aircraft_connected(state):
        return '未连接'
    bridge = state.get('bridge', {})
    if bridge.get('transport') == 'mavlink':
        px4 = '已连接' if bridge.get('link_connected') else '未连接'
        position = '有效' if state.get('connected') else '未就绪'
        return f'已连接 · PX4 USB：{px4} · 定位：{position}'
    return '已连接'


def start(host, port):
    launched = False
    try:
        with SupervisorLock():
            if owned("web"):
                raise RuntimeError("网页已有进程运行；使用 status 查看，或先 stop")
            check_port(port, socket.SOCK_STREAM, host)
            (SIM / "logs").mkdir(parents=True, exist_ok=True)
            token = uuid.uuid4().hex
            env = {**os.environ, "UAL_WEB_HOST": host, "UAL_WEB_PORT": str(port),
                   "UAL_SIM_INSTANCE": token}
            env.setdefault("UAL_GATEWAY_NAME", "ual_ground_web_gateway")
            with (SIM / "logs/web.log").open("ab", buffering=0) as log:
                process = subprocess.Popen(
                    [str(ROOT / "src/PX4_Control/scripts/px4_control.sh"), "ground"],
                    cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            launched = True
            record = {"name": "web", "pid": process.pid, "start": identity(process.pid),
                      "token": token, "service": "web", "host": host, "port": port}
            save(records() + [record])
        state = wait_http(host, port, record)
    except BaseException:
        if launched:
            with SupervisorLock():
                stop_service("web")
        raise
    url = browse_url(host, port)
    if not aircraft_connected(state):
        # The gateway answers HTTP before it receives the first state packet.
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline and not aircraft_connected(state):
            time.sleep(0.2)
            try:
                state = fetch_state(host, port)
            except (OSError, ValueError):
                pass
    if aircraft_connected(state):
        print(f"网页已启动：{url} · 机载：{connection_summary(state)}")
    elif owned("sim") or owned("flight"):
        print(f"网页已启动：{url}（机载链正在连接；用 ./scripts/px4_web.sh status 确认）")
    else:
        print(f"网页已启动：{url}（尚未连接机载；仿真 ./scripts/px4_sim.sh start，"
              f"实机 ./scripts/px4_flight.sh start）")
    print_lan_urls(port, host)


def stop():
    with SupervisorLock():
        count = stop_service("web")
    print("网页网关已停止。" if count else "没有运行中的网页网关。")
    if count:
        print("提示：飞行中停止网页会触发机载应急；返回本次起飞点上方并悬停。")
    if owned("sim"):
        print("仿真仍在运行；如需停止：./scripts/px4_sim.sh stop")
    if owned("flight"):
        print("机载实机链仍在运行；如需停止：./scripts/px4_flight.sh stop")


def status():
    entries = records()
    web = [record for record in entries if service_of(record) == "web"]
    if not web:
        print("网页网关未运行。")
    for record in web:
        host, port = record_host_port(record)
        if not alive(record):
            print(f'{record["name"]}: stopped (PID {record["pid"]})')
            continue
        print(f'{record["name"]}: running (PID {record["pid"]})')
        try:
            state = fetch_state(host, port)
            print(f'  地址：{browse_url(host, port)} · 机载：{connection_summary(state)}')
        except (OSError, ValueError):
            print(f'  地址：{browse_url(host, port)} · HTTP 未响应')
    main = next((record for record in web if record.get("name") == "web"), None)
    if main is not None:
        host, port = record_host_port(main)
        print_lan_urls(port, host)
    print(f"日志：{SIM / 'logs'}")
    if owned("flight"):
        print("机载实机链：运行中（./scripts/px4_flight.sh status）")
    elif owned("sim"):
        print("仿真：运行中（./scripts/px4_sim.sh status）")
    else:
        print("本机未启动机载进程；若机载服务运行在 Orin，请以上方远端连接状态为准。")


def lan(host, port):
    """Add a LAN listener to an existing loopback-only web gateway."""
    try:
        address = ipaddress.IPv4Address(host)
    except (ipaddress.AddressValueError, TypeError):
        raise RuntimeError("请通过 --host 指定电脑的局域网 IPv4 地址") from None
    if address.is_loopback or address.is_unspecified or address.is_multicast:
        raise RuntimeError("lan 需要具体的局域网网卡地址")
    with SupervisorLock():
        entries = records()
        main = next((record for record in entries
                     if record.get("name") == "web" and alive(record)), None)
        if main is None:
            raise RuntimeError("网页网关未运行，请先 start")
        if port is None:
            port = int(main.get("port") or env_port())
        if main.get("host") in ("0.0.0.0", str(address)):
            raise RuntimeError("网页网关已监听该地址，无需附加局域网入口")
        if any(record.get("name") == "web_lan" and alive(record) for record in entries):
            raise RuntimeError("已有附加局域网入口，请使用 status 查看")
        check_port(port, socket.SOCK_STREAM, str(address))
        token = uuid.uuid4().hex
        env = {**os.environ, "UAL_WEB_HOST": str(address), "UAL_WEB_PORT": str(port),
               "UAL_SIM_INSTANCE": token, "UAL_GATEWAY_NAME": "ual_ground_web_gateway_lan"}
        with (SIM / "logs/web_lan.log").open("ab", buffering=0) as log:
            process = subprocess.Popen(
                [str(ROOT / "src/PX4_Control/scripts/px4_control.sh"), "ground"],
                cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        record = {"name": "web_lan", "pid": process.pid, "start": identity(process.pid),
                  "token": token, "service": "web", "host": str(address), "port": port}
        save(records() + [record])
    try:
        wait_http(str(address), port, record, timeout=15)
    except BaseException:
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        with SupervisorLock():
            save([entry for entry in records() if entry.get("token") != token])
        raise
    print(f"手机连接同一 Wi-Fi 后打开：http://{address}:{port}")


def main():
    parser = argparse.ArgumentParser(description="本地网页控制台（仿真为独立服务）")
    parser.add_argument("action", choices=["start", "stop", "status", "lan"])
    parser.add_argument("--host", help="监听地址；默认 0.0.0.0，lan 时为局域网 IPv4")
    parser.add_argument("--port", type=int, help="HTTP 端口；默认 8765")
    args = parser.parse_args()
    if args.action == "start":
        start(args.host or env_host(), args.port or env_port())
    elif args.action == "stop":
        stop()
    elif args.action == "lan":
        if not args.host:
            raise RuntimeError("lan 需要 --host 指定电脑的局域网 IPv4 地址")
        lan(args.host, args.port)
    else:
        status()


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as error:
        sys.exit(str(error))
