"""LRCP V4L2 capture and camera-only timing. No MAVLink or ROS endpoints."""
import json
import time
import cv2 as cv
import numpy as np

MODES = {'720p': ('MJPG',1280,720), 'mjpg': ('MJPG',640,360), 'yuyv': ('YUYV',640,360)}


def open_camera(device, mode):
    fmt,w,h = MODES[mode]
    cap = cv.VideoCapture(device, cv.CAP_V4L2)
    try:
        if not cap.isOpened():
            raise RuntimeError('Camera unavailable')
        code = cv.VideoWriter_fourcc(*fmt)
        for k,v in [(cv.CAP_PROP_FOURCC,code),(cv.CAP_PROP_FRAME_WIDTH,w),
                    (cv.CAP_PROP_FRAME_HEIGHT,h),(cv.CAP_PROP_FPS,30),
                    (cv.CAP_PROP_BUFFERSIZE,2),(cv.CAP_PROP_CONVERT_RGB,int(mode=='720p'))]:
            cap.set(k,v)
        actual = tuple(cap.get(k) for k in (cv.CAP_PROP_FOURCC, cv.CAP_PROP_FRAME_WIDTH,
                                            cv.CAP_PROP_FRAME_HEIGHT, cv.CAP_PROP_FPS))
        if actual[:3] != (code,w,h) or not abs(actual[3]-30)<0.5:
            raise RuntimeError(f'Unexpected V4L2 mode {actual}, requested {mode}')
        return cap
    except Exception:
        cap.release()
        raise


def grayscale(frame, mode):
    if frame.dtype != np.uint8:
        raise ValueError('Expected uint8')
    if mode=='720p' and frame.shape==(720,1280,3):
        return cv.cvtColor(frame,cv.COLOR_BGR2GRAY)
    if mode=='yuyv' and frame.shape in ((360,640,2),(1,460800)):
        return np.ascontiguousarray(frame.reshape(360,640,2)[:,:,0])
    if mode=='mjpg' and frame.ndim==2 and frame.shape[0]==1:
        gray = cv.imdecode(frame,cv.IMREAD_GRAYSCALE)
        if gray is not None and gray.shape==(360,640):
            return gray
    raise ValueError(f'Invalid {mode} frame {frame.shape}')


def alignment(ref, gray):
    pts = cv.goodFeaturesToTrack(ref,600,.01,10)
    if pts is None or len(pts)<12:
        return None
    q,ok,_ = cv.calcOpticalFlowPyrLK(ref,gray,pts,None)
    a,b = pts[ok.ravel()==1,0],q[ok.ravel()==1,0]
    if len(a)<12:
        return None
    mat,mask = cv.estimateAffine2D(a,b,ransacReprojThreshold=1.5)
    if mat is None:
        return None
    sel = mask.ravel()==1
    delta = np.linalg.norm((a-b)[sel],axis=1)
    return dict(points=len(a),inliers=int(sel.sum()),span_px=np.ptp(a[sel],axis=0).tolist(),
                transform=mat.round(5).tolist(),offset_px=np.percentile(delta,[50,95]).tolist())


def benchmark(device, folder):
    rows = []
    frames = []
    for mode in ('720p','mjpg','yuyv','yuyv','mjpg','720p'):
        cap = open_camera(device,mode)
        try:
            stamps,ages,cpu = [],[],[]
            for i in range(210):
                start = time.process_time_ns()
                ok,frame = cap.read()
                if not ok:
                    raise RuntimeError(f'{mode} read failed')
                ts = cap.get(cv.CAP_PROP_POS_MSEC)*1e6
                gray = grayscale(frame,mode)
                if mode=='720p':
                    gray = cv.resize(gray,(640,360),interpolation=cv.INTER_AREA)
                age = (time.monotonic_ns()-ts)/1e6
                cost = (time.process_time_ns()-start)/1e6
                if i<30:
                    continue
                if not abs(age)<200 or (stamps and ts<=stamps[-1]):
                    raise RuntimeError(f'Invalid {mode} V4L2 time')
                stamps.append(ts)
                ages.append(age)
                cpu.append(cost)
            frames.append(gray.copy())
        finally:
            cap.release()
        pts = cv.goodFeaturesToTrack(gray,150,.01,15)
        row = dict(mode=mode, count=len(cpu),hz=1e9/np.mean(np.diff(stamps)),
                   gap_max_ms=np.max(np.diff(stamps))/1e6, cpu_ms=np.mean(cpu),
                   age_ms=np.percentile(ages,[50,95]).tolist(),corners=0 if pts is None else len(pts),
                   contrast=float(gray.std()))
        print(row,flush=True)
        rows.append(row)
    for i,row in enumerate(rows):
        ref = frames[0] if i<3 or i==5 else frames[-1]
        row['alignment'] = alignment(ref,frames[i])
    (folder/'camera.json').write_text(json.dumps(rows,indent=2))
    print('Alignment:', [r['alignment'] for r in rows])
