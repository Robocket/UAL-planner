#!/usr/bin/env python3
"""Check responsive navigation and simultaneous touch controls without publishing ROS commands.

Serves the real UI from the running local gateway, replaces WebSocket only in
these browser contexts, and captures every command locally. Artifacts stay in sim/.
"""
import asyncio
import json
import os
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
os.environ.setdefault('PLAYWRIGHT_BROWSERS_PATH', str(ROOT/'sim/browsers'))
from playwright.async_api import async_playwright

MOCK_SOCKET = r'''
window.__sent = [];
window.__owner = true;
window.__state = {
  connected: true, ready: false, armed: true, landed: false, nav: 14,
  mode: 'Offboard', operation: 'hold', guard_ready: true, height: 2,
  speed: .35, north: 1.2, east: .8, yaw: .6, target: [2, 1, 2],
  streaming: true, published: 2048, domain: '84',
  topics: {request:'/ual_sim/control/request',state:'/ual_sim/control/state'},
  epoch: 'browser-test', challenge: 'browser-test',
  emergency: {active:false,stage:'inactive',reason:''},
  power: {throttle_percent:42.5, throttle_source:'vehicle_thrust_setpoint',
    battery:{available:true,id:1,remaining_percent:78.5,voltage_v:15.6,
      current_a:10,power_w:156,discharged_mah:123.4,warning:0}},
  logs: [{id:1,time:'10:28:00',message:'起飞完成，正在悬停',level:'info'}]
};
window.WebSocket = class {
  static OPEN = 1;
  constructor() {
    this.readyState = 1;
    setTimeout(() => { this.onopen?.(); this.emit(); }, 0);
    this.timer = setInterval(() => this.emit(), 100);
  }
  emit() { this.onmessage?.({data:JSON.stringify({type:'state',state:window.__state,owner:window.__owner})}); }
  send(data) { window.__sent.push(JSON.parse(data)); }
  close() { clearInterval(this.timer); this.readyState=3; this.onclose?.(); }
};
'''

async def main():
    parent = ROOT/'sim/runtime/validation'
    parent.mkdir(parents=True, exist_ok=True)
    output = Path(tempfile.mkdtemp(prefix='layout-', dir=parent))
    report = {'checks': [], 'errors': []}
    url = 'http://127.0.0.1:' + os.environ.get('UAL_WEB_PORT', '8765')
    async with async_playwright() as p:
        browser = await p.chromium.launch()
        try:
            for name, width, height in [('desktop',1440,900), ('portrait',390,844),
                                         ('small-portrait',320,720), ('landscape',844,390),
                                         ('small-landscape',667,375), ('compact-landscape',568,320)]:
                context = await browser.new_context(viewport={'width':width,'height':height},
                                                    is_mobile=width<1000, has_touch=True)
                await context.add_init_script(MOCK_SOCKET)
                page = await context.new_page()
                await page.route('**/api/vio?*', lambda route: route.fulfill(json={
                    'status': 'tracking', 'timing': {'visual': {'p95_ms': 88.1},
                                                      'prediction': {'received_hz': 149.98}}}))
                page.on('pageerror', lambda e: report['errors'].append(str(e)))
                await page.goto(url)
                assert await page.locator('[data-view="rc"], #view-rc').count() == 0
                assert await page.locator('script[src*="virtual_rc"]').count() == 0
                assert await page.locator('[data-view]').count() == 5
                await page.wait_for_function('document.querySelector("[data-key=w]").disabled === false')
                assert await page.locator('#throttle').inner_text() == '42.5'
                assert await page.locator('#batteryRemaining').inner_text() == '78.5'
                assert await page.locator('#batteryUsed').inner_text() == '123.4'
                assert await page.evaluate('document.documentElement.scrollWidth <= innerWidth'), name
                left, center, right = [await page.locator(s).bounding_box()
                                       for s in ['.left-wing','.map-wrap','.right-wing']]
                assert left['x']+left['width'] <= center['x']+1, name
                assert center['x']+center['width'] <= right['x']+1, name
                assert center['width'] >= 100, (name, center)
                for button in await page.locator('[data-key]').all():
                    box = await button.bounding_box()
                    assert box['width'] >= 44 and box['height'] >= 44, (name, box)
                await page.screenshot(path=str(output/f'{name}.png'), full_page=True)
                for view in ['waypoint','vio','telemetry','activity','flight']:
                    if await page.locator('#menuToggle').is_visible():
                        await page.locator('#menuToggle').click()
                        assert await page.locator('#sidebar').get_attribute('aria-modal') == 'true'
                    await page.locator(f'[data-view="{view}"]').click()
                    assert await page.locator('.page-view:visible').count() == 1
                    assert await page.locator(f'#view-{view}').is_visible()
                    if view == 'vio':
                        await page.wait_for_function('document.querySelector("#vioHint").textContent.includes("88 ms · IMU 预测 150.0 Hz")')
                    assert not await page.locator('#menuBackdrop').is_visible()
                    assert await page.evaluate('document.documentElement.scrollWidth <= innerWidth'), (name,view)
                    if view != 'flight':
                        before = await page.evaluate('__sent.filter(m=>m.action === "manual").length')
                        await page.keyboard.press('w')
                        await page.wait_for_timeout(150)
                        assert await page.evaluate('__sent.filter(m=>m.action === "manual").length') == before
                report['checks'].append({'name':name,'map_width':center['width'],'navigation':True,'touch_size':44})
                await context.close()

            context = await browser.new_context(viewport={'width':844,'height':390}, is_mobile=True, has_touch=True)
            await context.add_init_script(MOCK_SOCKET)
            page = await context.new_page()
            page.on('pageerror', lambda e: report['errors'].append(str(e)))
            await page.goto(url)
            await page.wait_for_function('document.querySelector("[data-key=w]").disabled === false')
            cdp = await context.new_cdp_session(page)
            async def point(key, identifier):
                b = await page.locator(f'[data-key="{key}"]').bounding_box()
                return {'id':identifier,'x':b['x']+b['width']/2,'y':b['y']+b['height']/2}
            first, second = await point('w',1), await point('r',2)
            await cdp.send('Input.dispatchTouchEvent', {'type':'touchStart','touchPoints':[first]})
            await cdp.send('Input.dispatchTouchEvent', {'type':'touchStart','touchPoints':[first,second]})
            await page.wait_for_timeout(250)
            assert await page.evaluate('__sent.some(m=>m.action==="manual" && m.forward===1 && m.up===1)')
            await cdp.send('Input.dispatchTouchEvent', {'type':'touchEnd','touchPoints':[first]})
            await page.wait_for_timeout(150)
            assert await page.evaluate('__sent.filter(m=>m.action==="manual").at(-1).forward===0 && __sent.filter(m=>m.action==="manual").at(-1).up===1')
            await cdp.send('Input.dispatchTouchEvent', {'type':'touchCancel','touchPoints':[]})
            await page.wait_for_timeout(150)
            assert await page.evaluate('__sent.filter(m=>m.action==="manual").at(-1).up===0')
            assert await page.locator('.pressed').count() == 0
            report['checks'].append({'name':'two-thumb movement, partial release and touch cancellation','passed':True})

            await page.keyboard.down('w')
            await page.wait_for_timeout(150)
            await page.locator('[data-view="waypoint"]').click()
            await page.keyboard.up('w')
            last = await page.evaluate('__sent.filter(m=>m.action==="manual").at(-1)')
            assert all(last[k] == 0 for k in ['forward','right','up','yaw'])
            await page.locator('[name=north]').fill('3')
            await page.locator('[name=east]').fill('2')
            await page.locator('#goto').click()
            assert await page.evaluate('__sent.some(m=>m.action==="goto" && m.north===3 && m.east===2)')
            before = await page.evaluate('__sent.filter(m=>m.type==="command").length')
            await page.locator('[data-view="activity"]').click()
            assert await page.evaluate('__sent.filter(m=>m.type==="command").length') == before
            report['checks'].append({'name':'view switch releases manual input but preserves accepted tasks','passed':True})

            await page.evaluate('__state.emergency={active:true,stage:"holding",reason:"机载端检测到地面发布进程中断"}; __state.operation="emergency_hold"')
            await page.wait_for_timeout(200)
            assert await page.locator('#emergencyNotice').is_visible()
            assert await page.locator('#resume').is_enabled()
            assert await page.locator('#land').is_enabled()
            await page.locator('#resume').click()
            assert await page.evaluate('__sent.some(m=>m.action==="resume")')
            await page.locator('[data-view="flight"]').click()
            assert await page.locator('[data-key=w]').is_disabled()
            await page.evaluate('__state.emergency.active=false; __state.operation="hold"; __owner=false')
            await page.wait_for_timeout(200)
            assert await page.locator('#claim').is_visible()
            assert await page.locator('#hold').is_disabled()
            assert await page.locator('#land').is_disabled()
            assert await page.locator('[data-key=w]').is_disabled()
            report['checks'].append({'name':'global emergency controls and observer restrictions','passed':True})
            await page.locator('[data-view="telemetry"]').click()
            assert await page.locator('#batteryVoltage').inner_text() == '15.60'
            assert await page.locator('#batteryCurrent').inner_text() == '10.00'
            assert await page.locator('#batteryPower').inner_text() == '156.0'
            await page.evaluate('Object.assign(__state.power.battery,{current_a:null,power_w:null,discharged_mah:null})')
            await page.wait_for_timeout(200)
            assert await page.locator('#batteryPower').inner_text() == '—'
            assert await page.locator('#batteryUsed').inner_text() == '—'
            assert '未提供有效电流' in await page.locator('#powerNote').inner_text()
            await page.evaluate('Object.assign(__state.power.battery,{current_a:0,power_w:0,discharged_mah:0,remaining_percent:0,warning:2})')
            await page.wait_for_timeout(200)
            assert await page.locator('#batteryUsed').inner_text() == '0.0'
            assert await page.locator('#batteryRemaining').inner_text() == '0.0'
            assert '严重不足' in await page.locator('#batteryState').inner_text()
            await page.evaluate('__state.connected=false')
            await page.wait_for_timeout(200)
            assert all(v == '—' for v in await page.locator('[data-power-field]').all_text_contents())
            report['checks'].append({'name':'power telemetry, unknown versus zero, and stale-link clearing','passed':True})
            await context.close()
            assert not report['errors'], report['errors']
            report['passed'] = True
        finally:
            (output/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            await browser.close()
    print(json.dumps(report,ensure_ascii=False,indent=2))

if __name__ == '__main__':
    asyncio.run(main())
