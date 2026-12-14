"""Generate backend-specific OpenCV files from portable device YAML profiles."""
from pathlib import Path
import numpy as np


def export_backend(profile, directory):
    profile.require_ready()
    import cv2
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=False)
    output = directory/'output'
    output.mkdir()
    for i, calibration in enumerate(profile.calibrations):
        fs = cv2.FileStorage(str(directory/f'cam{i}.yaml'), cv2.FILE_STORAGE_WRITE)
        try:
            for key, value in calibration.items():
                if isinstance(value, dict):
                    fs.startWriteStruct(key, cv2.FileNode_MAP)
                    for k, v in value.items(): fs.write(k, v)
                    fs.endWriteStruct()
                else:
                    fs.write(key, value)
        finally:
            fs.release()
    p = profile.data
    values = dict(profile.estimator)
    values.update(imu=int(p['imu']['enabled']), num_of_cam=len(p['cameras']),
                  image0_topic=p['cameras'][0]['image_topic'],
                  image1_topic=p['cameras'][1]['image_topic'] if len(p['cameras']) == 2 else '',
                  imu_topic=p['imu']['topic'] if p['imu']['enabled'] else '',
                  image_width=profile.calibrations[0]['image_width'],
                  image_height=profile.calibrations[0]['image_height'],
                  output_path=str(output)+'/', pose_graph_save_path=str(output/'pose_graph')+'/',
                  world_frame_id=p['odometry']['world_frame'], body_frame_id=p['odometry']['body_frame'],
                  camera_frame_id=p['odometry']['camera_frame'])
    if p['imu']['enabled']:
        values.update({key: p['imu'][key] for key in ['acc_n', 'gyr_n', 'acc_w', 'gyr_w', 'g_norm']})
    fs = cv2.FileStorage(str(directory/'vins.yaml'), cv2.FILE_STORAGE_WRITE)
    try:
        for key, value in values.items(): fs.write(key, int(value) if type(value) is bool else value)
        for i, camera in enumerate(p['cameras']):
            fs.write(f'cam{i}_calib', f'cam{i}.yaml')
            fs.write(f'body_T_cam{i}', np.asarray(camera['body_T_camera'], dtype=float).reshape(4, 4))
    finally:
        fs.release()
    return directory/'vins.yaml'
