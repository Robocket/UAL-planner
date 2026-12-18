"""USB bench capture. Use V4L2 monotonic timestamps and PX4 IMU sample time."""
import os
import sys
import threading
import time
from pathlib import Path
import cv2 as cv
import numpy as np
import rclpy
if __package__:
    from .camera import open_camera, grayscale
else:
    from camera import open_camera, grayscale


def read_imu(device, pub, stop, ready):
    os.environ['MAVLINK20'] = '1'
    sys.path.extend(map(str,Path('sim/venv/lib').glob('python*/site-packages')))
    from pymavlink import mavutil
    mode = os.getenv('VIO_IMU_SOURCE', 'usb')
    if mode not in ('usb','bridge'):
        raise ValueError('VIO_IMU_SOURCE must be usb or bridge')
    shared = mode == 'bridge'
    if not shared:
        import subprocess
        if subprocess.run(['fuser', device], capture_output=True).returncode == 0:
            raise RuntimeError('USB 串口已占用。共享桥接时请设置 VIO_IMU_SOURCE=bridge')
    c = mavutil.mavlink_connection('udpin:127.0.0.1:18766' if shared else device, baud=921600, source_system=195, source_component=191)
    requested = False
    try:
        if not shared:
            c.port.exclusive = True
        hb = c.wait_heartbeat(timeout=5)
        if not hb or hb.autopilot != 12 or hb.base_mode & 128:
            raise RuntimeError('Need disarmed PX4 heartbeat')
        source = hb.get_srcSystem(), hb.get_srcComponent()

        def interval(us):
            c.mav.command_long_send(*source, 511, 0, 105, us, 0, 0, 0, 0, 0)

        if not shared:
            interval(5000)
            requested = True
            ack = c.recv_match(type='COMMAND_ACK',blocking=True,timeout=2)
            if not ack or ack.command != 511 or ack.result != 0:
                raise RuntimeError('PX4 did not accept HIGHRES_IMU interval request')
        rate = gap = None
        last = None
        samples = []
        delay = []
        offset = None
        begin = time.monotonic()
        last_rx = begin
        while not stop.is_set():
            m = c.recv_match(type=['HIGHRES_IMU','HEARTBEAT'],blocking=True,timeout=.1)
            now = time.monotonic()
            if now-last_rx > 1.:
                raise RuntimeError('IMU timeout')
            if not m or (m.get_srcSystem(),m.get_srcComponent()) != source:
                continue
            if m.get_type() == 'HEARTBEAT':
                if m.base_mode & 128:
                    raise RuntimeError('Bench session ended: PX4 armed')
                continue
            last_rx = now
            if (m.fields_updated & 63) != 63 or getattr(m, 'id', 0) != 0:
                continue
            ts = int(m.time_usec)*1000
            if offset is None and now-begin < 1.0:
                continue
            if last is not None and (ts<=last or (offset is not None and ts-last>100_000_000)):
                raise RuntimeError(f'IMU sample gap or clock reset: {(ts-last)/1e6:.3f} ms')
            last = ts
            samples.append(ts)
            delay.append(time.monotonic_ns()-ts)
            if now-begin >= (3 if offset is None else 2):
                dt = np.diff(samples)/1e6
                if not len(dt):
                    raise RuntimeError('Insufficient IMU samples')
                rate = 1000/dt.mean()
                gap = float(max(dt))
                print(f'IMU {rate:.1f} Hz, p95/max gap {np.percentile(dt,95):.1f}/{max(dt):.1f} ms',flush=True)
                if offset is None:
                    offset = min(delay)
                if rate < 100:
                    raise RuntimeError('Insufficient IMU rate')
                begin, samples, delay = now, [ts], []
            if offset is not None:
                # FRD to FLU. Keep gravity in specific force.
                values = [m.xacc,-m.yacc,-m.zacc,m.xgyro,-m.ygyro,-m.zgyro]
                if not np.isfinite(values).all():
                    raise ValueError('Invalid IMU')
                pub.imu_stats = (rate,time.monotonic_ns(),gap)
                pub.imu(ts+offset+pub.epoch, values[:3],values[3:])
                ready.set()
    finally:
        if requested:
            interval(0)
            ack = c.recv_match(type='COMMAND_ACK',blocking=True,timeout=1)
            print('Default interval ACK:',ack,flush=True)
        c.close()


class CameraReader:
    """Drop isolated invalid samples without replacing sensor timestamps."""

    def __init__(self, cap, report, mode='720p'):
        self.mode = mode
        self.cap = cap
        self.report = report
        self.prev = 0
        self.dropped = 0
        self.consecutive = 0
        self.last_good = time.monotonic_ns()

    def read(self):
        try:
            ok, frame = self.cap.read()
            raw = self.cap.get(cv.CAP_PROP_POS_MSEC) if ok else None
        except cv.error as exc:
            ok, frame, raw = False, None, None
            detail = str(exc)
        else:
            detail = ''
        now = time.monotonic_ns()
        reason = None
        if not ok or frame is None or not frame.size:
            reason = 'read failed ' + detail
        elif raw is None or not np.isfinite(raw) or raw <= 0:
            reason = 'missing timestamp'
        else:
            stamp = int(raw * 1e6)
            if stamp <= self.prev:
                reason = 'duplicate timestamp' if stamp == self.prev else 'timestamp reversed'
            elif abs(now - stamp) > 200_000_000:
                reason = f'timestamp skew {(now-stamp)/1e6:.1f} ms'
            elif self.prev and stamp-self.prev > 500_000_000:
                reason = 'frame timestamp gap'
        if not reason:
            try:
                gray = grayscale(frame,self.mode)
            except (ValueError,cv.error) as exc:
                reason = f'unexpected format {exc}'
        elapsed = now-self.last_good
        if reason or (self.prev and elapsed > 500_000_000):
            self.dropped += 1
            self.consecutive += 1
            msg = (f'V4L2 {reason or "capture stalled"}: stamp_ms={raw}, '
                   f'prev_ns={self.prev}, elapsed_ms={elapsed/1e6:.1f}, '
                   f'consecutive={self.consecutive}, dropped={self.dropped}')
            self.report(msg)
            if elapsed > 500_000_000 or reason == 'frame timestamp gap':
                raise RuntimeError(msg)
            if not ok:
                time.sleep(.01)
            return None
        if self.consecutive:
            self.report(f'V4L2 recovered after {self.consecutive} dropped frame(s)')
        self.prev, self.last_good, self.consecutive = stamp, now, 0
        return stamp, gray


def capture(cfg,pub,proc,stop,folder):
    mode = cfg['capture_mode']
    cap = open_camera(cfg['camera'],mode)
    pub.epoch = time.time_ns()-time.monotonic_ns()
    ready = threading.Event()
    errors = []

    def worker():
        try:
            read_imu(cfg['serial'],pub,stop,ready)
        except Exception as exc:
            errors.append(exc)
            ready.set()

    from observer import Monitor
    monitor = Monitor(folder.name,pub)
    thread = threading.Thread(target=worker)
    thread.start()
    try:
        deadline = time.monotonic()+10
        while not ready.wait(.1):
            if stop.is_set():
                return
            if time.monotonic() > deadline:
                raise RuntimeError('No IMU')
        if errors:
            raise errors[0]
        time.sleep(.2)
        start = time.monotonic()
        duration = float(os.environ.get('VIO_SECONDS','0'))
        def report(message):
            print(message, file=sys.stderr, flush=True)
            with (folder/'camera.log').open('a') as log:
                print(time.time_ns(), message, file=log)

        reader = CameraReader(cap, report, mode)
        stamps = []
        while not stop.is_set() and rclpy.ok() and (duration<=0 or time.monotonic()-start < duration):
            if errors:
                raise errors[0]
            if proc.poll() is not None:
                raise RuntimeError('VINS exited')
            sample = reader.read()
            if sample is None:
                continue
            stamp, gray = sample
            stamps.append(stamp)
            monitor.latest = stamp, gray
            monitor.drops = reader.dropped
            pub.image(stamp+pub.epoch,gray)
            pub.check_receiver()
            if len(stamps)==31:
                pts = cv.goodFeaturesToTrack(gray,150,.01,30 if mode=='720p' else 15)
                monitor.camera_hz = 30e9/(stamp-stamps[0])
                monitor.features = 0 if pts is None else len(pts)
                age = 'n/a'
                if pub.positions:
                    age = f'{(time.monotonic_ns()+pub.epoch-pub.positions[-1][0])/1e6:.0f} ms'
                pred = pub.predicted.stats()
                monitor.timing = dict(visual=pub.visual.stats(), prediction=pred)
                print(f'Prediction {pred.get("received_hz")} Hz, P95 {pred.get("p95_ms")} ms',flush=True)
                print(f'Camera {30e9/(stamp-stamps[0]):.1f} Hz, features={0 if pts is None else len(pts)}, dropped={reader.dropped}, odometry={pub.count}, odom_age={age}',flush=True)
                stamps = [stamp]
    finally:
        stop.set()
        cap.release()
        thread.join()
        monitor.shutdown()
        monitor.server_close()
    if errors:
        raise errors[0]
