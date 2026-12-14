"""Validated device and estimator settings; unknown calibration stays unknown."""
from pathlib import Path
import math
import os
import re

import numpy as np
import yaml


def workspace_root():
    for root in Path(__file__).resolve().parents:
        if (root/'src/VINS_Bringup/package.xml').is_file():
            return root
    raise ValueError('Set up the VINS package inside the UAL workspace')


def load_yaml(path):
    data = yaml.safe_load(Path(path).read_text())
    if not isinstance(data, dict):
        raise ValueError(f'Expected a YAML mapping: {path}')
    return data


def number(value, name, minimum=0, strict=False):
    if type(value) not in (int, float) or not math.isfinite(value) or (
            value <= minimum if strict else value < minimum):
        raise ValueError(f'Invalid numeric setting {name}: {value!r}')
    return float(value)


def boolean(value, name):
    if type(value) is not bool:
        raise ValueError(f'{name} must be a YAML true/false value')
    return value


def topic(value):
    if not isinstance(value, str) or not re.fullmatch(r'/(?:[A-Za-z_][A-Za-z0-9_]*)(?:/[A-Za-z_][A-Za-z0-9_]*)*', value):
        raise ValueError(f'Invalid absolute topic: {value!r}')
    return value


def matrix(value, name):
    m = np.asarray(value, dtype=float)
    if m.size != 16:
        raise ValueError(f'{name} must contain a 4x4 camera-to-body transform')
    m = m.reshape(4, 4)
    r = m[:3, :3]
    if (not np.isfinite(m).all() or not np.allclose(m[3], [0, 0, 0, 1])
            or not np.allclose(r.T@r, np.eye(3), atol=1e-5)
            or not math.isclose(np.linalg.det(r), 1, abs_tol=1e-5)):
        raise ValueError(f'{name} is not a finite rigid transform')
    return m


class Profile:
    def __init__(self, path):
        self.path = Path(path).expanduser().resolve()
        self.data = load_yaml(self.path)
        p = self.data
        if type(p.get('schema_version')) is not int or p['schema_version'] != 1:
            raise ValueError('Unsupported VINS profile schema_version')
        if p.get('mode') not in {'stereo', 'stereo_imu', 'mono_imu'}:
            raise ValueError('mode must be stereo, stereo_imu or mono_imu')
        self.backend = load_yaml(self.resolve(p['backend']))
        self.estimator = load_yaml(self.resolve(p['estimator']))
        self.pending = []
        if not boolean(p['calibration_confirmed'], 'calibration_confirmed'):
            self.pending.append('calibration_confirmed=false')
        cameras = p['cameras']
        expected = 1 if p['mode'] == 'mono_imu' else 2
        if not isinstance(cameras, list) or len(cameras) != expected:
            raise ValueError('Camera count differs from the selected sensor mode')
        self.calibrations, transforms = [], []
        for i, camera in enumerate(cameras):
            topic(camera['image_topic']); topic(camera['camera_info_topic'])
            calibration = load_yaml(self.resolve(camera['calibration_file']))
            for key in ['model_type', 'camera_name', 'image_width', 'image_height', 'projection_parameters']:
                if key not in calibration:
                    raise ValueError(f'Camera {i} calibration is missing {key}')
            for key in ['model_type', 'camera_name']:
                if not isinstance(calibration[key], str) or not calibration[key]:
                    raise ValueError(f'Camera {i} has invalid {key}')
            for key in ['image_width', 'image_height']:
                number(calibration[key], key, strict=True)
                if type(calibration[key]) is not int:
                    raise ValueError(f'{key} must be an integer')
            for group in ['projection_parameters', 'distortion_parameters', 'mirror_parameters']:
                for key, value in calibration.get(group, {}).items():
                    if value is None:
                        self.pending.append(f'camera[{i}].{group}.{key}')
                    elif type(value) not in (int, float) or not math.isfinite(value):
                        raise ValueError(f'Non-finite calibration value: camera[{i}].{key}')
            if calibration['model_type'] == 'PINHOLE':
                if not all(key in calibration.get('distortion_parameters', {}) for key in ['k1', 'k2', 'p1', 'p2']):
                    raise ValueError('PINHOLE camera requires explicit distortion parameters')
                for key in ['fx', 'fy', 'cx', 'cy']:
                    if key not in calibration['projection_parameters']:
                        raise ValueError(f'PINHOLE camera {i} missing {key}')
                for key in ['fx', 'fy']:
                    value = calibration['projection_parameters'][key]
                    if value is not None:
                        number(value, f'camera[{i}].{key}', strict=True)
            value = camera['body_T_camera']
            if value is None:
                self.pending.append(f'camera[{i}].body_T_camera')
                transforms.append(None)
            else:
                transforms.append(matrix(value, f'camera[{i}].body_T_camera'))
            self.calibrations.append(calibration)
        if len({c['image_topic'] for c in cameras}) != len(cameras):
            raise ValueError('Stereo cameras must have distinct image topics')
        if len({(c['image_width'], c['image_height']) for c in self.calibrations}) != 1:
            raise ValueError('The VINS-Fusion backend requires equal camera image sizes')
        driver = p.get('driver')
        if isinstance(driver, dict) and driver.get('package') == 'realsense2_camera':
            resolution = driver.get('parameters', {}).get('depth_module.infra_profile')
            if resolution:
                fields = re.split('[x,]', resolution)
                if len(fields) != 3 or not all(v.isdigit() and int(v)>0 for v in fields):
                    raise ValueError('Invalid RealSense infrared stream profile')
                if tuple(map(int, fields[:2])) != (self.calibrations[0]['image_width'], self.calibrations[0]['image_height']):
                    raise ValueError('Driver infrared resolution differs from calibration size')
        if len(transforms) == 2 and all(t is not None for t in transforms):
            if np.linalg.norm(transforms[0][:3, 3] - transforms[1][:3, 3]) < 1e-6:
                raise ValueError('Stereo baseline is zero; supply measured camera extrinsics')
        imu = p['imu']
        if boolean(imu['enabled'], 'imu.enabled') != (p['mode'] != 'stereo'):
            raise ValueError('IMU enablement differs from sensor mode')
        if imu['enabled']:
            topic(imu['topic'])
            for key in ['acc_n', 'gyr_n', 'acc_w', 'gyr_w', 'g_norm']:
                if imu.get(key) is None:
                    self.pending.append('imu.'+key)
                else:
                    number(imu[key], 'imu.'+key, strict=True)
        elif self.estimator['estimate_td'] or self.estimator['estimate_extrinsic']:
            raise ValueError('Stereo-only mode requires fixed extrinsics and time offset')
        for key in ['max_cnt', 'min_dist', 'F_threshold', 'max_solver_time', 'max_num_iterations', 'keyframe_parallax']:
            number(self.estimator[key], key, strict=True)
        number(self.estimator['freq'], 'freq')
        for key in ['multiple_thread', 'show_track', 'flow_back', 'estimate_td', 'use_gpu', 'use_gpu_acc_flow', 'use_gpu_ceres']:
            if self.estimator[key] not in (0, 1):
                raise ValueError(f'{key} must be 0 or 1')
        if self.estimator['estimate_extrinsic'] not in (0, 1, 2):
            raise ValueError('estimate_extrinsic must be 0, 1 or 2')
        if not math.isfinite(float(self.estimator['td'])):
            raise ValueError('td must be finite')
        odom = p['odometry']
        for key in ['input_topic', 'output_topic', 'status_topic']: topic(odom[key])
        if len({odom[key] for key in ['input_topic', 'output_topic', 'status_topic']}) != 3:
            raise ValueError('Input, output and status topics must be distinct')
        for key in ['world_frame', 'body_frame', 'camera_frame']:
            if not isinstance(odom[key], str) or not odom[key] or odom[key].startswith('/'):
                raise ValueError('Use explicit nonempty frame names without leading slash')
        for key in ['max_age_sec', 'future_tolerance_sec']: number(odom[key], key, strict=True)
        for key in ['input_timeout_sec', 'stereo_tolerance_sec']: number(p['monitor'][key], key, strict=True)
        for key in ['start_camera', 'use_sim_time']: boolean(p['runtime'][key], 'runtime.'+key)
        if p['runtime']['mode'] not in {'check', 'monitor', 'run'}:
            raise ValueError('runtime.mode must be check, monitor or run')
        b = self.backend
        for key in ['package', 'executable', 'name', 'namespace', 'arguments', 'parameters', 'remappings']:
            if key not in b: raise ValueError(f'Backend configuration missing {key}')
        if not isinstance(b['arguments'], list) or not all(isinstance(v, str) for v in b['arguments']):
            raise ValueError('Backend arguments must be a string list')
        if not any('{config}' in value for value in b['arguments']):
            raise ValueError('Backend arguments must contain {config}')
        if not isinstance(b['parameters'], dict) or not isinstance(b['remappings'], list):
            raise ValueError('Invalid backend parameters/remappings')

    def resolve(self, value):
        p = Path(value).expanduser()
        return p.resolve() if p.is_absolute() else (self.path.parent/p).resolve()

    def require_ready(self):
        if self.pending:
            raise ValueError('Calibration incomplete; fill config before run: '+', '.join(self.pending))

    def backend_available(self):
        try:
            from ament_index_python.packages import get_package_prefix
            p = Path(get_package_prefix(self.backend['package']))/'lib'/self.backend['package']/self.backend['executable']
            return p.is_file() and os.access(p, os.X_OK)
        except (ImportError, LookupError):
            return False

    def summary(self):
        return {'profile': str(self.path), 'device': self.data['name'], 'mode': self.data['mode'],
                'image_topics': [c['image_topic'] for c in self.data['cameras']],
                'imu_topic': self.data['imu']['topic'] if self.data['imu']['enabled'] else None,
                'calibration_ready': not self.pending, 'pending': self.pending,
                'backend': self.backend['package']+'/'+self.backend['executable'],
                'backend_installed': self.backend_available(), 'odometry': self.data['odometry'],
                'planner_world_config': str(workspace_root()/'config/vins_world.yaml')}
