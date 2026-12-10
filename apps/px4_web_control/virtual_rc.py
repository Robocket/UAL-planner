"""Altitude-mode virtual transmitter; independent of position/Offboard control."""
import math


RC_PARAMETERS = {'COM_RC_IN_MODE': 1, 'NAV_RCL_ACT': 3, 'COM_RC_LOSS_T': .5,
                 'COM_FAIL_ACT_T': 0, 'COM_RCL_EXCEPT': 0}


def parameter_errors(values):
    errors = []
    for name, expected in RC_PARAMETERS.items():
        value = values.get(name)
        if value is None or not isinstance(value, (int, float)) or not math.isfinite(value):
            errors.append(f'等待读取 {name}')
        elif abs(value - expected) > .001:
            errors.append(f'{name} 需为 {expected}，当前 {value:g}')
    return errors


class VirtualRC:
    INPUT_TIMEOUT = .35

    def __init__(self, controller, link, send_manual):
        self.c, self.link, self.send_manual = controller, link, send_manual
        self.active = False
        self.landing = False
        self.was_airborne = self.takeoff_requested = False
        self.axes = [0., 0., 0., 0.]  # pitch/forward, roll/right, up, yaw/right
        self.input_at = self.mode_requested_at = -math.inf
        self.last_command_at = -math.inf
        self.output = [0., 0., -1., 0.]
        self.reason = ''
        self.sent = 0

    def healthy(self):
        link, now, t = self.link(), self.c.clock(), self.c.telemetry
        return bool(link and link.linked() and now - t.status_at < 1.5
                    and now - t.land_at < 1.5 and now - link.attitude_at < 1
                    and now - link.estimator_at < 2 and link.estimator_flags & 1
                    and link.estimator_flags & 32)

    def issues(self):
        link = self.link()
        errors = parameter_errors(link.parameters if link else {})
        if not self.healthy():
            errors.append('等待有效姿态、高度及着陆遥测')
        if link and link.read_only:
            errors.append('当前为只读模式')
        return errors

    def command(self, client, data):
        c, t, now = self.c, self.c.telemetry, self.c.clock()
        if c.owner != client:
            raise ValueError('请先取得控制权')
        link = self.link()
        if not link or link.read_only:
            raise ValueError('虚拟遥控器需要可写的 MAVLink 连接')
        action = data['action']
        if action == 'rc_enable':
            if t.armed or self.active or c.streaming or c.operation not in ('idle', 'error'):
                raise ValueError('仅在未解锁且位置控制未运行时启用虚拟遥控器')
            errors = self.issues()
            if errors:
                raise ValueError('；'.join(errors))
            if not t.landed:
                raise ValueError('启用前须确认已落地')
            self.active = True
            self.landing = self.was_airborne = self.takeoff_requested = False
            self.reason = ''
            self.mode_requested_at = now
            self.last_command_at = now
            c.operation = 'rc_wait_mode'
            c.home = c.target = None
            c.manual = None
            c.emergency.active = False
            c.emergency.stage = 'inactive'
            c.send_command(176, 1., 2.)  # PX4 custom main mode ALTCTL
            c.log('虚拟遥控器已启用：请求定高模式，尚未解锁')
            return
        if not self.active:
            raise ValueError('请先启用虚拟遥控器')
        if action == 'rc_disable':
            if t.armed:
                raise ValueError('请先落地并锁定，再停用虚拟遥控器')
            self.active = False
            c.operation = 'idle'
            c.log('虚拟遥控器已停用')
            return
        if action == 'rc_center':
            self.axes = [0.] * 4
            self.input_at = now
            return
        if action == 'rc_land':
            if not t.armed:
                raise ValueError('飞机尚未解锁')
            self.land('操作员请求虚拟遥控器降落')
            return
        if not self.healthy():
            raise ValueError('等待实时姿态、高度和着陆状态')
        if action == 'rc_disarm':
            if not t.landed:
                raise ValueError('只允许确认落地后锁定，禁止空中锁定')
            if t.armed:
                c.send_command(400, 0.)
                c.log('已请求锁定，等待飞控确认')
            return
        if self.landing or t.nav != 1:
            raise ValueError('需要已确认的定高模式，且不处于降落流程')
        if action == 'rc_arm':
            errors = self.issues()
            if errors or not t.preflight:
                raise ValueError('；'.join(errors) if errors else 'PX4 起飞前检查尚未通过')
            if t.armed or not t.landed:
                raise ValueError('仅在落地且未解锁时允许解锁')
            if self.sent < 20:
                raise ValueError('等待建立一秒低油门手动输入流')
            if any(abs(v) > .02 for v in self.axes):
                raise ValueError('请先将两个摇杆回中')
            c.send_command(400, 1.)
            c.log('已请求解锁，等待飞控确认；上推升降杆才起飞')
        elif action == 'rc_input':
            if not t.armed:
                raise ValueError('请先解锁；未解锁时保持低油门')
            values = [c.number(data, key, -1, 1) for key in ('forward', 'right', 'up', 'yaw')]
            # Conservative stick sensitivity, not an angle/speed guarantee.
            self.axes = [values[0] * .35, values[1] * .35, values[2] * .5, values[3] * .4]
            if values[2] > .1:
                self.takeoff_requested = True
            self.input_at = now
        else:
            raise ValueError('未知虚拟遥控器指令')

    def land(self, reason, emergency=False):
        if not self.active or self.landing or not self.c.telemetry.armed:
            return
        self.axes = [0.] * 4
        self.reason = reason
        self.landing = True
        self.last_command_at = self.c.clock()
        if emergency:
            self.c.emergency.fallback_land(self.c, reason)
        else:
            self.c.land(reason)

    def tick(self):
        if not self.active:
            return
        c, t, now, link = self.c, self.c.telemetry, self.c.clock(), self.link()
        if c.owner and now - c.heartbeat_at > c.LEASE_TIMEOUT:
            c.disconnect(c.owner)
            self.axes = [0.] * 4
        if not self.healthy():
            self.axes = [0.] * 4
            if t.armed:
                self.land('定高手动控制遥测失效，请求降落', emergency=True)
            return  # Never replay sticks across missing telemetry/USB.
        if not t.armed:
            self.takeoff_requested = self.was_airborne = False
            if self.landing:
                self.landing = False
                c.emergency.active = False
                c.emergency.stage = 'inactive'
                c.operation = 'rc_ground'
        else:
            if not t.landed:
                self.was_airborne = True
            if parameter_errors(link.parameters):
                self.land('飞控手动输入/失联配置发生变化，请求降落', emergency=True)
        if self.landing:
            if t.nav != 18 and now - self.last_command_at >= 1:
                # Retry NAV_LAND; stop manual stream after five seconds if rejected,
                # allowing PX4's verified manual-loss landing failsafe to take over.
                if now - c.operation_at > 5:
                    return
                c.send_command(21)
                self.last_command_at = now
            self.output = [0., 0., -1. if t.landed else 0., 0.]
        elif t.nav != 1:
            if t.armed:
                self.axes = [0.] * 4
                self.reason = 'PX4 已切换其他模式，停止虚拟摇杆输入'
                c.operation = 'rc_override'
                return
            if now - self.mode_requested_at > 5:
                self.active = False
                c.operation = 'error'
                c.log('PX4 未接受定高模式；虚拟遥控器已停用', 'warning')
                return
            if now - self.last_command_at >= 1:
                c.send_command(176, 1., 2.)
                self.last_command_at = now
            self.output = [0., 0., -1., 0.]
        else:
            axes = list(self.axes) if now - self.input_at < self.INPUT_TIMEOUT and c.owner else [0.] * 4
            ground = not t.armed or (t.landed and (not self.takeoff_requested or self.was_airborne))
            self.output = [0., 0., -1., 0.] if ground else axes
            c.operation = 'rc_flying' if t.armed and not t.landed else 'rc_ground'
        self.send_manual(self.output)
        self.sent += 1

    def state(self):
        t = self.c.telemetry
        return {'available': True, 'active': self.active, 'landing': self.landing,
                'healthy': self.healthy(), 'issues': self.issues(),
                'arm_ready': bool(self.active and not self.landing and not self.issues()
                                  and self.sent >= 20 and t.nav == 1 and t.preflight and t.landed and not t.armed),
                'output': list(self.output), 'sent': self.sent, 'reason': self.reason,
                'input_age': round(min(999, self.c.clock() - self.input_at), 2)}
