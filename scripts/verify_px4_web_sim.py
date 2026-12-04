#!/usr/bin/env python3
"""Exercise the real browser -> WebSocket -> ROS 2 -> PX4 -> Gazebo chain.

Requires a running simulator and `playwright` + its Chromium browser in sim/.
This test takes off and lands the simulated vehicle twice.
"""
import asyncio
import json
import math
import os
import re
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault("PLAYWRIGHT_BROWSERS_PATH", str(ROOT / "sim/browsers"))
from playwright.async_api import async_playwright, expect


async def main():
    output = ROOT / "sim/runtime/validation"
    output.mkdir(parents=True, exist_ok=True)
    url = f'http://127.0.0.1:{os.environ.get("UAL_WEB_PORT", "8765")}'
    report = {"checks": [], "errors": []}
    async with async_playwright() as p:
        browser = await p.chromium.launch()
        page = await browser.new_page(viewport={"width": 1440, "height": 1050})
        page.on("pageerror", lambda error: report["errors"].append(str(error)))
        api = await p.request.new_context(base_url=url)

        async def state():
            return await (await api.get("/api/status")).json()

        async def wait(label, condition, timeout=35):
            end = time.monotonic() + timeout
            last = {}
            while time.monotonic() < end:
                last = await state()
                if condition(last):
                    report["checks"].append({"name": label, "state": last})
                    print(label, {k: last[k] for k in ("height", "north", "east", "armed", "operation")}, flush=True)
                    return last
                await asyncio.sleep(0.25)
            raise AssertionError(f"{label} timed out: {last}")

        try:
            await page.goto(url)
            await wait("ready", lambda s: s["ready"])
            await wait("battery telemetry", lambda s: s.get('power', {}).get('battery', {}).get('available')
                       and s['power']['battery']['remaining_percent'] is not None)
            await expect(page.locator('#batteryRemaining')).not_to_have_text('—')
            assert await page.locator('#throttle').inner_text() == '0.0'
            await page.locator("#takeoff").click(timeout=10000)
            await wait("takeoff 2 m", lambda s: s["armed"] and s["operation"] == "hold" and abs(s["height"] - 2) < 0.3)
            await wait("hover thrust telemetry", lambda s: s.get('power', {}).get('throttle_percent') is not None
                       and 0 < s['power']['throttle_percent'] <= 100)
            await expect(page.locator('#throttle')).not_to_have_text(re.compile(r'^(?:—|0(?:\.0*)?)$'))
            assert float(await page.locator('#throttle').inner_text()) > 0
            await page.locator('[data-view="waypoint"]').click()
            await page.locator('[name="north"]').fill("2")
            await page.locator('[name="east"]').fill("1")
            await page.locator("#goto").click()
            await wait("waypoint N2 E1 H2", lambda s: s["operation"] == "hold" and math.hypot(s["north"] - 2, s["east"] - 1) < 0.3)
            await page.locator('[data-view="flight"]').click()
            start = await state()
            # Verify keyboard control still works after clicking a button.
            await page.keyboard.down("w")
            await page.wait_for_timeout(2200)
            await page.keyboard.up("w")
            await page.wait_for_timeout(2000)
            end = await state()
            distance = math.hypot(start["north"] - end["north"], start["east"] - end["east"])
            assert distance > 0.6, f"manual movement too short: {distance}"
            await page.wait_for_timeout(1800)
            held = await state()
            drift = math.hypot(held["north"] - end["north"], held["east"] - end["east"])
            assert drift < 0.35, f"release did not hold: {drift}"
            report["checks"].append({"name": "manual + release hold", "distance_m": distance, "drift_m": drift})
            await page.screenshot(path=str(output / "desktop-flight.png"), full_page=True)
            # Another browser receives telemetry but cannot control.
            observer = await browser.new_page(viewport={"width": 390, "height": 844})
            await observer.goto(url)
            await observer.wait_for_timeout(1500)
            assert await observer.locator("#takeoff").is_disabled()
            assert await observer.locator("#hold").is_disabled()
            assert await observer.locator("#claim").is_visible()
            assert await observer.evaluate("document.documentElement.scrollWidth <= innerWidth")
            await observer.screenshot(path=str(output / "mobile-observer.png"), full_page=True)
            await observer.close()
            await page.locator("#land").click()
            await wait("land and disarm", lambda s: s["landed"] and not s["armed"] and s["operation"] == "idle")
            await page.locator("#takeoff").click(timeout=10000)
            await wait("second takeoff", lambda s: s["armed"] and s["operation"] == "hold")
            await page.locator('[data-view="waypoint"]').click()
            await page.locator('[name="north"]').fill("3")
            await page.locator('[name="east"]').fill("2")
            await page.locator("#goto").click()
            await wait("waypoint accepted before phone disconnect", lambda s: s["operation"] == "goto")
            await page.close()
            await wait("phone disconnected -> accepted waypoint still completes", lambda s: s["owner"] is None and s["operation"] == "hold" and math.hypot(s["north"] - 3, s["east"] - 2) < .3)
            await asyncio.sleep(5)
            held = await state()
            assert held["armed"] and held["height"] > 1.5
            assert not held["emergency"]["active"] and held["link_age"] < 1
            assert math.hypot(held["north"] - 3, held["east"] - 2) < .3
            report["checks"].append({"name": "no browser for 5 seconds -> no emergency", "state": held})
            page = await browser.new_page(viewport={"width": 1440, "height": 1050})
            await page.goto(url)
            await wait("phone reconnected -> normal control", lambda s: s["owner"] is not None and not s["emergency"]["active"])
            assert await page.locator("#resume").is_hidden()
            await page.screenshot(path=str(output / "phone-reconnected.png"), full_page=True)
            await page.locator("#land").click()
            await wait("final landing", lambda s: s["landed"] and not s["armed"] and s["operation"] == "idle")
            assert not report["errors"], report["errors"]
            report["passed"] = True
        finally:
            # Request landing on failure; do not leave a failed test flying.
            current = await state()
            if current["armed"]:
                if not page.is_closed():
                    await page.locator("#land").click(force=True)
                else:
                    page = await browser.new_page()
                    await page.goto(url)
                    await page.locator("#land").click(timeout=10000)
                await wait("cleanup landing", lambda s: not s["armed"], 40)
            (output / "flight-report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
            await browser.close()
            await api.dispose()


if __name__ == "__main__":
    asyncio.run(main())
