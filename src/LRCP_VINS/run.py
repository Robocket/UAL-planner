"""Bench-only Jazzy VINS. No outbound odometry to PX4."""
import argparse
import json
from rclpy.executors import SingleThreadedExecutor
from timing import Timing, scaled_intrinsics, solver_threads
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import threading
import traceback
import time

import cv2 as cv
import numpy as np
import rclpy
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, Imu
from nav_msgs.msg import Odometry
import yaml
from camera import MODES, benchmark

ROOT = Path(__file__).resolve().parents[2]
HOME = Path.home() / 'DDD/UAL-deploy/vio'
FLOW = os.environ.get('VIO_FLOW', 'cpu')
if FLOW not in ('cpu', 'cuda'):
    raise ValueError('VIO_FLOW must be cpu or cuda')
PREFIX = 'jazzy-cuda' if FLOW == 'cuda' else 'jazzy'
WINDOW = int(os.getenv('VIO_WINDOW', '10'))
if WINDOW not in (8, 10):
    raise ValueError('VIO_WINDOW must be 8 or 10')
if WINDOW == 8:
    PREFIX += '-w8'
NODE = ROOT/'install'/PREFIX/'ual_lrcp_vins/lib/ual_lrcp_vins/vins_node'
CFG = yaml.safe_load((ROOT/'config/vio/lrcp.yaml').read_text())


DIVISOR = int(os.environ.get('VIO_DIVISOR', CFG['processing_divisor']))
STRIDE = int(os.environ.get('VIO_STRIDE', CFG['optimization_stride']))
THREADS = solver_threads(CFG['settings'].get('solver_threads', 1),
                         os.getenv('VIO_THREADS'), len(os.sched_getaffinity(0)))
if STRIDE not in (1,2) or DIVISOR not in (1,2):
    raise ValueError('VIO_STRIDE and VIO_DIVISOR must be 1 or 2')
WIDTH, HEIGHT = 1280//DIVISOR, 720//DIVISOR


def mount():
    a = math.radians(CFG['tilt_from_down_deg'])
    c, s = math.cos(a), math.sin(a)
    mat = np.eye(4)
    rot = cv.Rodrigues(np.array([0., 0., math.radians(CFG['image_roll_deg'])]))[0]
    mat[:3, :3] = np.array([[0, -c, s], [-1, 0, 0], [0, -s, -c]]) @ rot
    mat[:3, 3] = CFG['body_translation_m']
    return mat


def live_mount():
    name = CFG.get('live_extrinsic')
    if name is None:
        return mount()
    path = HOME / name
    if not path.is_file():
        raise FileNotFoundError(path)
    fs = cv.FileStorage(str(path), cv.FILE_STORAGE_READ)
    try:
        mat = fs.getNode('body_T_cam0').mat()
    finally:
        fs.release()
    if (mat is None or mat.shape != (4, 4) or not np.isfinite(mat).all()
            or not np.allclose(mat[3], [0, 0, 0, 1])
            or not np.allclose(mat[:3, :3].T @ mat[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(mat[:3, :3]), 1)):
        raise ValueError(f'Invalid body_T_cam0 in {path}')
    return mat


def prepare(folder, synthetic):
    camera = folder/'camera.yaml'
    if synthetic:
        camera.write_text("""%YAML:1.0
---
model_type: PINHOLE
camera_name: synthetic
image_width: 1280
image_height: 720
projection_parameters: {fx: 740., fy: 740., cx: 640., cy: 360.}
distortion_parameters: {k1: 0., k2: 0., p1: 0., p2: 0.}
""")
    else:
        shutil.copyfile(Path(os.environ.get('VIO_CAMERA', HOME/'lrcp.yaml')), camera)
    f = cv.FileStorage(str(camera), cv.FILE_STORAGE_READ)
    native = not synthetic and CFG['capture_mode'] != '720p'
    size = [f.getNode('image_'+k).real() for k in ('width','height')]
    if (f.getNode('model_type').string() != 'PINHOLE' or
            not (size == [1280,720] or (native and size == [640,360]))):
        raise ValueError('Expected 1280x720 PINHOLE or native 640x360 calibration')
    model = {}
    for name, keys in [('projection_parameters','fx fy cx cy'),('distortion_parameters','k1 k2 p1 p2')]:
        model[name] = {}
        for key in keys.split():
            item = f.getNode(name).getNode(key)
            if item.empty() or not math.isfinite(item.real()) or (key.startswith('f') and item.real() <= 0):
                raise ValueError(key)
            model[name][key] = item.real()
    f.release()
    if DIVISOR != 1 and size == [1280,720]:
        if native:
            print('Native 360p: approximate 720p intrinsics / 2, no independent calibration',flush=True)
            model['projection_parameters'] = {k:v/2 for k,v in model['projection_parameters'].items()}
        else:
            model['projection_parameters'] = scaled_intrinsics(model['projection_parameters'], DIVISOR)
        f = cv.FileStorage(str(camera), cv.FILE_STORAGE_WRITE)
        f.write('model_type','PINHOLE')
        f.write('camera_name','scaled')
        f.write('image_width',WIDTH)
        f.write('image_height',HEIGHT)
        for name, params in model.items():
            f.startWriteStruct(name, cv.FILE_NODE_MAP)
            for key, value in params.items():
                f.write(key,value)
            f.endWriteStruct()
        f.release()
    config = folder/'config.yaml'
    f = cv.FileStorage(str(config), cv.FILE_STORAGE_WRITE)
    settings = dict(CFG['settings'],image_width=WIDTH,image_height=HEIGHT,solver_threads=THREADS,
                    min_dist=CFG['settings']['min_dist']//DIVISOR)
    for key, value in settings.items():
        # Yaw-only synthetic motion cannot constrain the vertical lever arm.
        if synthetic and key == "estimate_extrinsic":
            value = 0
        f.write(key, value)
    f.write('output_path', str(folder))
    f.write('body_T_cam0', mount() if synthetic else live_mount())
    f.release()
    return config


class Topics:
    def __init__(self, node, synthetic):
        self.node = node
        self.images = node.create_publisher(Image, CFG['settings']['image0_topic'], 2)
        self.inertial = node.create_publisher(Imu, CFG['settings']['imu_topic'], 200)
        self.positions = []
        self.epoch = time.time_ns()-time.monotonic_ns()
        self.visual = Timing(None if synthetic else 300)
        self.predicted = Timing(None if synthetic else 2000)
        self.synthetic = synthetic
        self.count = 0
        node.create_subscription(Odometry, '/imu_propagate', self.prediction, 50)
        node.create_subscription(Odometry, '/odometry', self.odom, 20)

    def check_receiver(self):
        if getattr(self, 'failure', None):
            raise self.failure

    def prediction(self, msg):
        p = msg.pose.pose.position
        if not np.isfinite([p.x,p.y,p.z]).all():
            raise RuntimeError('Nonfinite prediction')
        self.predicted.add(Time.from_msg(msg.header.stamp).nanoseconds,self.epoch)

    def odom(self, msg):
        p = msg.pose.pose.position
        if not np.isfinite([p.x,p.y,p.z]).all():
            raise RuntimeError('Nonfinite odometry')
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        self.visual.add(stamp, self.epoch)
        self.count += 1
        self.positions.append([stamp,p.x,p.y,p.z])
        if not self.synthetic and len(self.positions)>960:
            del self.positions[:-480]

    def imu(self, stamp, acc, gyro):
        m = Imu()
        m.header.frame_id = 'imu_flu'
        m.header.stamp = Time(nanoseconds=int(stamp)).to_msg()
        m.orientation_covariance[0] = -1.
        m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z = map(float,acc)
        m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z = map(float,gyro)
        self.inertial.publish(m)

    def image(self, stamp, gray):
        native = not self.synthetic and CFG['capture_mode'] != '720p'
        if gray.shape != ((360,640) if native else (720,1280)) or gray.dtype != np.uint8:
            raise ValueError('Unexpected camera dimensions')
        if not native and DIVISOR != 1:
            gray = cv.resize(gray,(WIDTH,HEIGHT),interpolation=cv.INTER_AREA)
        m = Image()
        m.header.frame_id = 'lrcp_optical'
        m.header.stamp = Time(nanoseconds=int(stamp)).to_msg()
        m.height,m.width = gray.shape
        m.encoding,m.step = 'mono8',WIDTH
        m.data = gray.tobytes()
        self.images.publish(m)


def simulate(pub, proc):
    # Static 3D landmarks in front of the initial camera. Moving FLU body.
    r, t = mount()[:3,:3], mount()[:3,3]
    rng = np.random.default_rng(9)
    cloud = rng.uniform([-4,-2.4,2.3],[4,2.4,6],(1200,3)) @ r.T + t
    amp = np.array([.48,.32,.12])
    freq = np.array([1.75,2.3,3.1])
    seconds = int(os.getenv("VIO_TEST_SECONDS", "8"))
    hz = int(os.getenv("VIO_TEST_HZ", "25"))
    if hz not in (25,30) or not 4 <= seconds <= 120:
        raise ValueError('Choose 25/30 Hz and 4..120 seconds')
    imu_hz = 200 if hz==25 else 150
    start = time.monotonic()
    pub.epoch = 100000000000-round(start*1e9)
    for i in range(imu_hz*seconds+1):
        sec = i/imu_hz
        time.sleep(max(0,start+sec-time.monotonic()))
        stamp = 100000000000 + round(sec*1e9)
        pos = amp*(1-np.cos(freq*sec))
        yaw = .14*(1-math.cos(sec*2))
        rot = cv.Rodrigues(np.array([0.,0.,yaw]))[0]
        acc = rot.T @ (amp*freq**2*np.cos(freq*sec)+[0,0,9.81])
        pub.imu(stamp, acc, [0,0,.28*math.sin(sec*2)])
        if i%(imu_hz//hz) == 0 and sec>=.2:
            xyz = ((cloud-pos) @ rot-t) @ r
            uv = xyz[:,:2]*740/xyz[:,2:] + [640,360]
            valid = (xyz[:,2]>.1) & (uv.min(axis=1)>5) & (uv[:,0]<1275) & (uv[:,1]<715)
            gray = np.zeros((720,1280),np.uint8)
            for v in np.int32(uv[valid]*16):
                cv.circle(gray,tuple(v),48,255,-1,cv.LINE_AA,4)
            pub.image(stamp,gray)
        pub.check_receiver()
        if proc.poll() is not None:
            raise RuntimeError('Backend exited')
    time.sleep(1)
    pub.check_receiver()
    data = np.array(pub.positions)
    if len(data)<10 or np.any(np.diff(data[:,0])<=0):
        raise RuntimeError(f'Insufficient ordered odometry samples: {len(data)}')
    ts = (data[:,0]-1e11)*1e-9
    truth = amp*(1-np.cos(ts[:,None]*freq))
    span = np.linalg.norm(data[:,1:]-data[0,1:],axis=1)
    expected = np.linalg.norm(truth-truth[0],axis=1)
    err = np.sqrt(np.mean((span-expected)**2))
    print(f'Odometry samples={len(data)}, relative distance RMSE={err:.3f} m')
    pub.error_m = float(err)
    if not math.isfinite(err) or err>.25 or max(span)<.3:
        raise RuntimeError('Synthetic displacement check failed')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['test','check','live','camera-test'])
    args = parser.parse_args()
    synthetic = args.mode=='test'
    HOME.mkdir(parents=True,exist_ok=True)
    folder = Path(tempfile.mkdtemp(dir=HOME,prefix=args.mode+'-'))
    print(folder,flush=True)
    if args.mode=='camera-test':
        benchmark(CFG['camera'], folder)
        return
    mode = os.getenv('VIO_CAPTURE','720p')
    if mode not in MODES or (mode != '720p' and (DIVISOR != 2 or synthetic)):
        raise ValueError('VIO_CAPTURE=720p, mjpg or yuyv. Native modes require live/check and VIO_DIVISOR=2')
    CFG['capture_mode'] = mode
    if not synthetic:
        print(f'Capture {mode}: {MODES[mode]}',flush=True)
    config = prepare(folder,synthetic)
    if not NODE.is_file():
        script = 'cuda' if FLOW == 'cuda' else 'vins'
        raise FileNotFoundError(f'{NODE} missing. Build with VIO_WINDOW={WINDOW} ./scripts/build_lrcp_{script}.sh')
    if not synthetic:
        for key in (('camera',) if os.getenv('VIO_IMU_SOURCE') == 'bridge' else ('camera','serial')):
            if not Path(CFG[key]).exists():
                raise FileNotFoundError(CFG[key])
        if args.mode=='check':
            print('Paths and intrinsics OK. Streams and sync still unverified.')
            return
    # Keep ROS publishers valid until both capture threads have stopped.
    stopping = threading.Event()
    if synthetic:
        rclpy.init(args=[])
    else:
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: stopping.set())
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('ual_vio_input')
    pub = Topics(node,synthetic)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def receive():
        try:
            executor.spin()
        except Exception as exc:
            pub.failure = exc

    receiver = threading.Thread(target=receive,daemon=True)
    os.environ['VIO_STRIDE'] = str(STRIDE)
    if synthetic:
        os.environ['VIO_PROFILE_CERES'] = '1'
    print(f'VINS {WIDTH}x{HEIGHT}, stride={STRIDE}, flow={FLOW}, threads={THREADS}, window={WINDOW}',flush=True)
    with (folder/'backend.log').open('w') as log:
        proc = subprocess.Popen([NODE,config],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        receiver.start()
        try:
            deadline = time.monotonic()+12
            while not (pub.images.get_subscription_count() and pub.inertial.get_subscription_count()):
                if stopping.is_set():
                    return
                if proc.poll() is not None or time.monotonic()>deadline:
                    raise RuntimeError('No VINS subscriptions, inspect backend.log')
                time.sleep(.1)
            if synthetic:
                simulate(pub,proc)
            else:
                from live import capture
                capture(CFG,pub,proc,stopping,folder)
        except Exception:
            (folder/'capture-error.log').write_text(traceback.format_exc())
            raise
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            executor.shutdown()
            receiver.join()
            summary = dict(capture='synthetic' if synthetic else mode,
                           window=WINDOW,width=WIDTH,height=HEIGHT,stride=STRIDE,flow=FLOW,
                           odometry=pub.visual.stats(),imu_propagate=pub.predicted.stats(),
                           distance_rmse_m=getattr(pub,'error_m',None))
            log.flush()
            with open(log.name, errors='replace') as src:
                images = features = 0
                completed = False
                used = set()
                windows = set()
                margins = [[], []]
                for line in src:
                    images += line.count('VIO drop image')
                    features += line.count('VIO drop features')
                    completed |= 'UAL CUDA PyrLK completed' in line
                    if 'UAL Ceres used=' in line:
                        value = line.partition('UAL Ceres used=')[2].split(' ',1)[0]
                        if value.isdecimal():
                            used.add(int(value))
                    if 'UAL window=' in line:
                        fields = line.partition('UAL window=')[2].split()
                        if (len(fields) >= 3 and fields[0].isdecimal()
                                and fields[1] in ('old=0', 'old=1') and fields[2].startswith('margin_ms=')):
                            try:
                                ms = float(fields[2].split('=')[1])
                            except ValueError:
                                continue
                            windows.add(int(fields[0]))
                            margins[int(fields[1][-1])].append(ms)
            summary['margin_ms'] = {
                key: round(float(np.mean(values)), 3) if values else None
                for key, values in zip(('second_newest', 'oldest'), margins)}
            summary.update(solver_threads=THREADS,ceres_threads_used=sorted(used))
            summary.update(image_drops=images,feature_drops=features,cuda_completed=completed)
            (folder/'timing.json').write_text(json.dumps(summary,indent=2))
            print(json.dumps(summary),flush=True)
            node.destroy_node()
            rclpy.try_shutdown()
            if proc.returncode:
                raise RuntimeError(f'VINS exit {proc.returncode}, inspect {folder}/backend.log')
            if synthetic and FLOW == 'cuda' and not completed:
                raise RuntimeError('No CUDA optical flow completion in backend.log')
            if synthetic and used != {THREADS}:
                raise RuntimeError(f'Expected {THREADS} Ceres threads, got {used}. Rebuild VINS.')
            if synthetic and windows != {WINDOW}:
                raise RuntimeError(f'Expected VINS window {WINDOW}, got {windows}. Rebuild VINS.')


if __name__ == '__main__':
    cv.setNumThreads(2)
    try:
        main()
    except KeyboardInterrupt:
        pass
