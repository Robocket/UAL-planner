"""Inspect/apply the explicit PX4 virtual-transmitter profile, while disarmed."""
import json
import time

from px4_web_control.mavlink_parameters import decode, encode
from px4_web_control.virtual_rc import RC_PARAMETERS


def configure(device, baud, apply=False):
    import os
    os.environ.setdefault('MAVLINK20', '1')
    from pymavlink import mavutil
    connection = mavutil.mavlink_connection(device, baud=baud, dialect='common',
                                             source_system=255, source_component=190)
    try:
        heartbeat = connection.wait_heartbeat(timeout=5)
        if heartbeat is None or heartbeat.autopilot != 12 or heartbeat.base_mode & 128:
            raise RuntimeError('需要已连接且未解锁的 PX4；拒绝修改')
        target = heartbeat.get_srcSystem(), heartbeat.get_srcComponent()
        values, types = {}, {}

        def read(name):
            for _ in range(3):
                connection.mav.param_request_read_send(*target, name.encode(), -1)
                deadline = time.monotonic() + 2
                while time.monotonic() < deadline:
                    msg = connection.recv_match(blocking=True, timeout=.2)
                    if msg is None or (msg.get_srcSystem(), msg.get_srcComponent()) != target:
                        continue
                    if msg.get_type() == 'HEARTBEAT' and msg.base_mode & 128:
                        raise RuntimeError('飞控已解锁，终止参数配置')
                    if msg.get_type() == 'PARAM_VALUE':
                        key = msg.param_id.decode() if isinstance(msg.param_id, bytes) else msg.param_id
                        if key.rstrip('\0') == name:
                            types[name] = msg.param_type
                            return decode(msg.param_value, msg.param_type)
            raise RuntimeError(f'读取参数超时：{name}')

        for name in RC_PARAMETERS:
            values[name] = read(name)
        print(json.dumps({'before': values, 'requested': RC_PARAMETERS, 'apply': apply}, indent=2))
        if not apply:
            print('只读检查完成；--apply 才会修改以上参数，不解锁、不重启飞控。')
            return
        for name, value in RC_PARAMETERS.items():
            if abs(read(name) - value) <= .001:
                continue
            # Refresh disarmed state immediately before each persistent write.
            hb = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=3)
            if hb is None or hb.get_srcSystem() != target[0] or hb.base_mode & 128:
                raise RuntimeError('无法确认未解锁，停止配置')
            connection.mav.param_set_send(*target, name.encode(), encode(value, types[name]), types[name])
            if abs(read(name) - value) > .001:
                raise RuntimeError(f'参数写入校验失败：{name}')
        print('配置已读回核验。未执行解锁、起飞或重启；启动后以网页读取结果为准。')
    finally:
        connection.close()
