"""Start and stop the local PX4 + Gazebo simulation.

The browser console is a separate service (`scripts/px4_web.sh`); this manager
never starts or stops it.  The simulator can therefore run headless in the
background while the web gateway is restarted independently.
"""
import argparse
import json
import os
import socket
import subprocess
import sys
import time
import uuid

from .px4_runtime import (
    ROOT, SIM, SupervisorLock, alive, check_port, identity, owned, records,
    save, service_of, stop_service, topic_root,
)


def launch_all(headless):
    """Start only the aircraft-side stack; the caller holds the supervisor lock."""
    build = SIM / "sources/PX4-Autopilot/build/px4_sitl_default"
    px4 = build / "bin/px4"
    agent = SIM / "install/agent/bin/MicroXRCEAgent"
    if not px4.is_file() or not agent.is_file():
        raise RuntimeError("缺少仿真构建，请运行 ./src/PX4_Control/tools/setup_px4_sim.sh")
    check_port(8889, socket.SOCK_DGRAM)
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
    entries = records()
    processes = []

    def launch(name, command, cwd=ROOT, extra=None):
        token = uuid.uuid4().hex
        env = {**os.environ, **(extra or {}), "UAL_SIM_INSTANCE": token}
        with (SIM / "logs" / f"{name}.log").open("ab", buffering=0) as log:
            process = subprocess.Popen(command, cwd=cwd, env=env, stdin=subprocess.DEVNULL,
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        record = {"name": name, "pid": process.pid, "start": identity(process.pid),
                  "token": token, "service": "sim"}
        entries.append(record)
        save(entries)
        processes.append(record)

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
    return processes


def wait_ready(processes):
    """Wait for onboard telemetry without depending on the web gateway."""
    import rclpy
    from std_msgs.msg import String

    namespace = os.environ.get("UAL_NAMESPACE", "ual_sim").strip("/")
    rclpy.init(args=[], domain_id=int(os.environ.get("UAL_PX4_DOMAIN_ID", "83")))
    probe = rclpy.create_node("ual_sim_startup_probe")
    status = {}

    def update(message):
        status.update(json.loads(message.data))

    probe.create_subscription(String, f"{topic_root(namespace)}/safety/status", update, 1)
    try:
        deadline = time.monotonic() + 50
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.1)
            failed = [record["name"] for record in processes if not alive(record)]
            if failed:
                raise RuntimeError(f"启动失败：{failed}，请查看 sim/logs/")
            if status.get("connected"):
                return
            time.sleep(0.5)
        raise RuntimeError("50 秒内未收到 PX4 有效遥测，请查看 sim/logs/px4.log")
    finally:
        probe.destroy_node()
        rclpy.try_shutdown()


def start(headless):
    processes = []
    launched = False
    try:
        with SupervisorLock():
            if owned("sim"):
                raise RuntimeError("仿真已有进程运行；使用 status 查看，或先 stop")
            launched = True
            processes = launch_all(headless)
        wait_ready(processes)
    except BaseException:
        if launched:
            with SupervisorLock():
                stop_service("sim")
        raise
    mode = "无界面" if headless else "Gazebo 界面"
    print(f"仿真已启动（{mode}，机载域 83）。")
    if owned("web"):
        print("网页网关已在运行：./scripts/px4_web.sh status")
    else:
        print("网页控制台是独立服务：./scripts/px4_web.sh start")


def stop():
    with SupervisorLock():
        count = stop_service("sim")
    print("仿真已停止。" if count else "没有运行中的仿真进程。")
    if owned("web"):
        print("网页网关仍在运行；如需停止：./scripts/px4_web.sh stop")


def status():
    entries = records()
    sim = [record for record in entries if service_of(record) == "sim"]
    if not sim:
        print("仿真未运行。")
    for record in sim:
        state = "running" if alive(record) else "stopped"
        print(f'{record["name"]}: {state} (PID {record["pid"]})')
    print(f"机载域 83 · 日志：{SIM / 'logs'}")
    if owned("web"):
        print("网页网关：运行中（./scripts/px4_web.sh status）")
    else:
        print("网页网关：未运行（./scripts/px4_web.sh start）")


def main():
    parser = argparse.ArgumentParser(description="本地 PX4 + Gazebo 仿真（网页为独立服务）")
    parser.add_argument("action", choices=["start", "stop", "status"])
    parser.add_argument("--headless", action="store_true", help="不打开 Gazebo 桌面窗口")
    args = parser.parse_args()
    if args.action == "start":
        start(args.headless)
    elif args.action == "stop":
        stop()
    else:
        status()


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as error:
        sys.exit(str(error))
