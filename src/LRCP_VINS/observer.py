"""Read-only snapshots on NX loopback. Only compress a frame when requested."""
import base64
import json
import socketserver
import threading
import time
import cv2


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        self.connection.settimeout(5)
        try:
            while True:
                op = self.rfile.read(1)
                if op not in (b'S', b'P'):
                    return
                data = self.server.snapshot(op == b'P')
                self.wfile.write(json.dumps(data, allow_nan=False).encode()+b'\n')
        except OSError:
            return


class Monitor(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, session, pub, port=18765):
        self.session = session
        self.pub = pub
        self.latest = None
        self.camera_hz = None
        self.drops = 0
        self.features = None
        self.timing = {}
        super().__init__(('127.0.0.1',port), Handler)
        threading.Thread(target=self.serve_forever,daemon=True).start()

    def snapshot(self, preview):
        positions = self.pub.positions[-480:]
        frame = self.latest
        now = time.monotonic_ns()
        imu_hz, imu_at, gap = getattr(self.pub,'imu_stats',(None,None,None))
        camera_age = (now-frame[0])/1e6 if frame else None
        imu_age = (now-imu_at)/1e6 if imu_at else None
        age = (now+self.pub.epoch-positions[-1][0])/1e6 if positions else None
        sample = positions[-16:]
        span = sample[-1][0]-sample[0][0] if sample else 0
        status = 'waiting'
        if camera_age is not None and imu_age is not None:
            if not -200 <= camera_age < 500 or not 0 <= imu_age < 500:
                status = 'stale'
            elif not positions:
                status = 'initializing'
            elif age < -50 or age > 500:
                status = 'delayed'
            else:
                status = 'tracking'
        data = dict(session=self.session,status=status,camera_hz=self.camera_hz,
                    imu_hz=imu_hz,imu_age=imu_age,camera_age=camera_age,timing=self.timing,
                    imu_gap=gap,features=self.features,drops=self.drops,age=age,
                    odom_hz=(len(sample)-1)*1e9/span if span>0 else None,
                    path=[[round(x,4) for x in p[1:]] for p in positions])
        if preview and frame and -200 <= camera_age < 500:
            ok,jpeg = cv2.imencode('.jpg',cv2.resize(frame[1],(480,270)),[cv2.IMWRITE_JPEG_QUALITY,65])
            if ok:
                data['jpeg'] = base64.b64encode(jpeg).decode()
        return data
