#!/usr/bin/env python3
"""SITL fault injection: interrupt the ground process, then invoke a local service.

Run after sourcing ROS + sim/ros_ws/install/setup.bash with sim/venv/bin/python.
Uses only this workspace's registered web PID; resumes it in a finally block.
With --docker, terminate the container's web child and start a separate ground
container to recover. Run from the host's ROS/Playwright validation environment.
"""
import argparse
import asyncio
import contextlib
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault("PLAYWRIGHT_BROWSERS_PATH", str(ROOT / "sim/browsers"))
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
from playwright.async_api import async_playwright


async def main(docker_mode=False):
    compose = [str(ROOT / 'scripts/docker.sh'), 'compose']

    def docker_exec(*args):
        return subprocess.check_output(compose + ['exec', '-T', '--user',
            f'{os.getuid()}:{os.getgid()}', 'sim', *args], text=True)

    registry = json.loads(docker_exec('cat', 'sim/runtime/processes.json') if docker_mode
                          else (ROOT / "sim/runtime/processes.json").read_text())
    web = next(record for record in registry if record["name"] == "web")

    def web_stat():
        path = f'/proc/{web["pid"]}/stat'
        value = docker_exec('cat', path) if docker_mode else Path(path).read_text()
        return value.rsplit(')', 1)[1].split()

    def interrupt_ground():
        assert web_stat()[19] == web["start"], "Registered web PID changed"
        if docker_mode:
            docker_exec('kill', '-TERM', str(web['pid']))
        else:
            os.kill(web['pid'], signal.SIGSTOP)

    def restore_ground():
        if docker_mode:
            subprocess.run([str(ROOT / 'scripts/docker.sh'), 'web'], check=True)
        else:
            assert web_stat()[19] == web['start'], 'Registered web PID changed'
            os.kill(web['pid'], signal.SIGCONT)

    assert web_stat()[19] == web["start"], "Registered web PID changed"
    rclpy.init(args=[], domain_id=83)
    node = rclpy.create_node("ual_emergency_validation")
    state = {}
    node.create_subscription(String, "/ual_sim/safety/status", lambda msg: state.update(json.loads(msg.data)), 1)
    service = node.create_client(Trigger, "/ual_sim/safety/return_home_hold")

    async def spin():
        while True:
            rclpy.spin_once(node, timeout_sec=0)
            await asyncio.sleep(.005)

    task = asyncio.create_task(spin())
    report = {"checks": []}
    suspended = False

    async def wait(label, condition, timeout=40):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if state and condition(state):
                report["checks"].append({"name": label, "state": dict(state)})
                print(label, {k: state[k] for k in ("north", "east", "height", "operation")}, flush=True)
                return
            await asyncio.sleep(.1)
        raise AssertionError(f"{label}: {state}")

    async with async_playwright() as p:
        browser = await p.chromium.launch()
        page = await browser.new_page(viewport={"width": 1440, "height": 1050})
        try:
            await page.goto("http://127.0.0.1:8765")
            await page.locator("#takeoff").click(timeout=15000)
            await wait("takeoff", lambda s: s["armed"] and s["operation"] == "hold")
            await page.locator('[data-view="waypoint"]').click()
            await page.locator('[name="north"]').fill("4")
            await page.locator('[name="east"]').fill("3")
            await page.locator("#goto").click()
            await wait("away from origin", lambda s: s["operation"] == "hold" and math.hypot(s["north"] - 4, s["east"] - 3) < .3)
            altitude = state["height"]
            await page.close()
            await asyncio.sleep(3)
            assert not state["emergency"]["active"] and state["link_age"] < 1
            assert math.hypot(state["north"] - 4, state["east"] - 3) < .3
            report["checks"].append({"name": "phone closed, publisher still healthy", "state": dict(state)})
            # Native runs freeze without shutdown callbacks. Docker runs exit
            # the child to also verify the supervisor preserves onboard safety.
            interrupt_ground()
            suspended = True
            await wait("ground process stopped -> onboard return", lambda s: s["operation"] == "emergency_hold" and math.hypot(s["north"], s["east"]) < .5)
            assert state["armed"] and abs(state["height"] - altitude) < .4
            assert state["emergency"]["source"] == "control_link_watchdog"
            if not docker_mode:
                assert web_stat()[0] == "T"
            restore_ground()
            suspended = False
            await asyncio.sleep(2.5)
            assert state["operation"] == "emergency_hold", "Reconnect or queued packets cancelled safety action"
            page = await browser.new_page(viewport={"width": 1440, "height": 1050})
            await page.goto("http://127.0.0.1:8765")
            await page.locator("#resume").click(timeout=10000)
            await wait("explicit resume after link recovery", lambda s: s["operation"] == "hold" and not s["emergency"]["active"])
            await page.locator('[data-view="waypoint"]').click()
            await page.locator('[name="north"]').fill("-3")
            await page.locator('[name="east"]').fill("2")
            await page.locator("#goto").click()
            await wait("second waypoint", lambda s: s["operation"] == "hold" and math.hypot(s["north"] + 3, s["east"] - 2) < .3)
            assert service.service_is_ready()
            result = service.call_async(Trigger.Request())
            deadline = time.monotonic() + 5
            while not result.done() and time.monotonic() < deadline:
                await asyncio.sleep(.05)
            assert result.done() and result.result().success
            await wait("independent onboard service -> return and hold", lambda s: s["operation"] == "emergency_hold" and s["emergency"]["source"] == "local_service")
            await page.screenshot(path=str(ROOT / "sim/runtime/validation/emergency-local-service.png"), full_page=True)
            assert len(node.get_publishers_info_by_topic("/ual_sim/fmu/in/trajectory_setpoint")) == 1
            await page.locator("#land").click()
            await wait("operator land", lambda s: not s["armed"] and s["landed"])
            report["passed"] = True
        finally:
            if suspended:
                restore_ground()
            if state.get("armed"):
                if page.is_closed():
                    page = await browser.new_page()
                    await page.goto("http://127.0.0.1:8765")
                await page.wait_for_timeout(1500)
                if await page.locator("#claim").is_visible():
                    await page.locator("#claim").click()
                await page.locator("#land").click(timeout=10000)
                await wait("cleanup landing", lambda s: not s["armed"])
            (ROOT / "sim/runtime/validation/emergency-report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
            await browser.close()
            task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await task
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--docker', action='store_true', help='Terminate the container web child instead of pausing the native gateway')
    asyncio.run(main(docker_mode=parser.parse_args().docker))
