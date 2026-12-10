"use strict";
(() => {
  const axes = { forward: 0, right: 0, up: 0, yaw: 0 };
  const sticks = [];
  let armTimer = null;
  const linked = () => socket?.readyState === WebSocket.OPEN &&
    performance.now() - lastStateAt < 1500 && !!state?.bridge?.link_connected;
  const writable = () => linked() && owner && !state?.bridge?.read_only;
  const movable = () => writable() && state?.virtual_rc?.active &&
    state.virtual_rc.healthy && !state.virtual_rc.landing && state.armed &&
    state.nav === 1 && activeView === 'rc' && !menuOpen && !document.hidden;

  function showAxes() {
    $('rcUp').textContent = Math.round(axes.up * 100);
    $('rcYaw').textContent = Math.round(axes.yaw * 100);
    $('rcForward').textContent = Math.round(axes.forward * 100);
    $('rcRightValue').textContent = Math.round(axes.right * 100);
  }
  function sendInput() {
    if (movable()) command('rc_input', { ...axes });
  }
  function cancelArm() {
    clearTimeout(armTimer);
    armTimer = null;
    $('rcArm').classList.remove('arming-pressed');
  }
  window.releaseVirtualRC = (stopArming = true) => {
    const moved = Object.values(axes).some(v => v !== 0);
    for (const key of Object.keys(axes)) axes[key] = 0;
    for (const stick of sticks) {
      stick.pointer = null;
      stick.element.querySelector('.rc-knob').style.transform = 'translate(-50%, -50%)';
    }
    if (stopArming) cancelArm();
    showAxes();
    if (moved && writable() && state?.virtual_rc?.active) command('rc_center');
  };

  function setupStick(id, horizontal, vertical) {
    const element = $(id), stick = { element, pointer: null };
    sticks.push(stick);
    const update = (event) => {
      if (event.pointerId !== stick.pointer || !movable()) return;
      const rect = element.getBoundingClientRect();
      const radius = Math.min(rect.width, rect.height) * .32;
      let x = (event.clientX - rect.left - rect.width / 2) / radius;
      let y = (event.clientY - rect.top - rect.height / 2) / radius;
      const length = Math.max(1, Math.hypot(x, y));
      x /= length; y /= length;
      axes[horizontal] = Math.abs(x) < .05 ? 0 : x;
      axes[vertical] = Math.abs(y) < .05 ? 0 : -y;
      element.querySelector('.rc-knob').style.transform =
        `translate(calc(-50% + ${x * radius}px), calc(-50% + ${y * radius}px))`;
      showAxes(); sendInput();
    };
    element.onpointerdown = (event) => {
      if (!movable() || stick.pointer !== null || (event.pointerType === 'mouse' && event.button !== 0)) return;
      event.preventDefault();
      stick.pointer = event.pointerId;
      element.setPointerCapture(event.pointerId);
      update(event);
    };
    element.onpointermove = update;
    const up = (event) => {
      if (event.pointerId !== stick.pointer) return;
      stick.pointer = null;
      axes[horizontal] = axes[vertical] = 0;
      element.querySelector('.rc-knob').style.transform = 'translate(-50%, -50%)';
      showAxes(); sendInput();
    };
    element.onpointerup = element.onpointercancel = element.onlostpointercapture = up;
    element.oncontextmenu = event => event.preventDefault();
  }
  setupStick('rcLeft', 'yaw', 'up');
  setupStick('rcRight', 'right', 'forward');
  $('rcEnable').onclick = () => command('rc_enable');
  $('rcDisable').onclick = () => { window.releaseVirtualRC(); command('rc_disable'); };
  $('rcCenter').onclick = () => { window.releaseVirtualRC(); command('rc_center'); };
  $('rcLand').onclick = () => { window.releaseVirtualRC(); command('rc_land'); };
  $('rcDisarm').onclick = () => command('rc_disarm');
  function startArm(event) {
    if ($('rcArm').disabled || armTimer !== null || (event.pointerType === 'mouse' && event.button !== 0)) return;
    event.preventDefault();
    $('rcArm').classList.add('arming-pressed');
    if (event.pointerId !== undefined) $('rcArm').setPointerCapture(event.pointerId);
    armTimer = setTimeout(() => {
      armTimer = null;
      $('rcArm').classList.remove('arming-pressed');
      if (!$('rcArm').disabled && writable() && activeView === 'rc' && !document.hidden) command('rc_arm');
    }, 1500);
  }
  $('rcArm').onpointerdown = startArm;
  $('rcArm').onpointerup = $('rcArm').onpointercancel = $('rcArm').onlostpointercapture = cancelArm;
  $('rcArm').onkeydown = event => { if (event.code === 'Space' || event.code === 'Enter') startArm(event); };
  $('rcArm').onkeyup = cancelArm;
  window.addEventListener('blur', window.releaseVirtualRC);
  window.addEventListener('pagehide', window.releaseVirtualRC);
  document.addEventListener('visibilitychange', () => { if (document.hidden) window.releaseVirtualRC(); });
  setInterval(sendInput, 100);
  window.renderVirtualRC = () => {
    const rc = state?.virtual_rc || {}, canWrite = writable();
    $('rcEnable').disabled = !canWrite || !rc.available || rc.active || !rc.healthy || !!rc.issues?.length;
    $('rcDisable').disabled = !canWrite || !rc.active || state.armed;
    $('rcArm').disabled = !canWrite || !rc.arm_ready || state?.guard_ready === false;
    $('rcCenter').disabled = !canWrite || !rc.active || !state.armed || rc.landing;
    $('rcLand').disabled = !canWrite || !rc.active || !state.armed;
    $('rcDisarm').disabled = !canWrite || !rc.active || !rc.healthy || !state.armed || !state.landed;
    if ($('rcArm').disabled) cancelArm();
    $('rcStatus').textContent = !linked() ? '等待机载连接' : !rc.available ? '需要 USB MAVLink 后端' :
      state.bridge.read_only ? '只读遥测模式' : rc.active ? (rc.landing ? '正在降落' : '虚拟遥控器已启用') : '虚拟遥控器待机';
    $('rcIssues').textContent = !linked() || !rc.available ? '等待飞控参数与遥测。' : rc.issues?.length ? rc.issues.join('；') :
      '飞控手动输入及失联降落配置已核验。';
    $('rcMode').textContent = linked() ? state.mode : '等待定高模式';
    $('rcInstruction').textContent = rc.reason || (rc.active ? state.armed ?
      '上推左杆升高；松手定高，水平漂移需修正。' : rc.arm_ready ? '按住解锁；未解锁前机载保持低油门。' :
      state.nav !== 1 ? '等待 PX4 确认定高模式。' : '等待输入流和 PX4 起飞前检查通过；可查看指令记录。' :
      '启用后请求定高模式，不会自动解锁。');
    for (const stick of sticks) stick.element.classList.toggle('rc-disabled', !movable());
    if (!movable()) window.releaseVirtualRC(false);
  };
  window.renderVirtualRC();
})();
