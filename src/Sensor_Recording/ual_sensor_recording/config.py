"""Recording configuration, independent of ROS and camera hardware."""
from dataclasses import asdict, dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import re


DEFAULTS = {
    'output_dir': 'data/recordings', 'bag_name': '',
    'camera_namespace': 'camera', 'camera_name': 'camera', 'serial_no': '',
    'color_profile': '640x480x30', 'depth_profile': '640x480x30',
    'align_depth': 'true', 'pointcloud': 'false', 'infrared': 'false', 'start_camera': 'true',
    'duration': '0', 'startup_timeout': '30', 'extra_topics': '[]',
}
TOKEN = re.compile(r'^[A-Za-z_][A-Za-z0-9_]*$')


def boolean(value):
    text = str(value).lower()
    if text not in {'true', 'false', '1', '0'}:
        raise ValueError(f'Expected true/false, got {value!r}')
    return text in {'true', '1'}


def profile(value):
    fields = re.split('[x,]', value)
    if len(fields) != 3 or not all(v.isdigit() and int(v) > 0 for v in fields):
        raise ValueError(f'Invalid camera profile {value!r}; use WIDTHxHEIGHTxFPS')
    return 'x'.join(str(int(v)) for v in fields)


def topic(value):
    if not isinstance(value, str) or not value.startswith('/') or not all(
            TOKEN.fullmatch(part) for part in value.split('/')[1:]):
        raise ValueError(f'Invalid absolute ROS topic: {value!r}')
    return value


@dataclass(frozen=True)
class Recording:
    output: str
    camera_namespace: str
    camera_name: str
    serial_no: str
    color_profile: str
    depth_profile: str
    align_depth: bool
    pointcloud: bool
    infrared: bool
    start_camera: bool
    duration: float
    startup_timeout: float
    extra_topics: tuple

    @property
    def prefix(self):
        return '/' + '/'.join(filter(None, (self.camera_namespace, self.camera_name)))

    @property
    def required_topics(self):
        streams = [('color/image_raw', 'Image'), ('color/camera_info', 'CameraInfo'),
                   ('depth/image_rect_raw', 'Image'), ('depth/camera_info', 'CameraInfo')]
        if self.align_depth:
            streams += [('aligned_depth_to_color/image_raw', 'Image'),
                        ('aligned_depth_to_color/camera_info', 'CameraInfo')]
        if self.pointcloud:
            streams.append(('depth/color/points', 'PointCloud2'))
        if self.infrared:
            for name in ['infra1', 'infra2']:
                streams += [(name+'/image_rect_raw', 'Image'), (name+'/camera_info', 'CameraInfo')]
        return {f'{self.prefix}/{name}': kind for name, kind in streams}

    @property
    def topics(self):
        return list(dict.fromkeys([*self.required_topics, '/tf', '/tf_static', *self.extra_topics]))

    def json(self):
        return json.dumps(asdict(self))


def configure(values, root):
    values = {**DEFAULTS, **values}
    name = values['camera_name']
    namespace = values['camera_namespace'].strip('/')
    if not TOKEN.fullmatch(name) or (namespace and not all(
            TOKEN.fullmatch(part) for part in namespace.split('/'))):
        raise ValueError('Invalid camera_name or camera_namespace')
    bag_name = values['bag_name'] or datetime.now().strftime('d435_%Y%m%d_%H%M%S_%f')
    if bag_name in {'.', '..'} or '/' in bag_name or '\\' in bag_name:
        raise ValueError('bag_name must be a single directory name')
    folder = Path(values['output_dir']).expanduser()
    if not folder.is_absolute():
        folder = Path(root) / folder
    output = folder.resolve() / bag_name
    if output.exists():
        raise FileExistsError(f'Refusing to overwrite existing recording: {output}')
    duration, timeout = float(values['duration']), float(values['startup_timeout'])
    if not math.isfinite(duration) or duration < 0 or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('duration must be >= 0; startup_timeout must be > 0 (finite seconds)')
    extra = json.loads(values['extra_topics'])
    if not isinstance(extra, list):
        raise ValueError('extra_topics must be a JSON array of absolute topic names')
    extra = tuple(topic(t) for t in extra)
    return Recording(str(output), namespace, name, values['serial_no'],
                     profile(values['color_profile']), profile(values['depth_profile']),
                     boolean(values['align_depth']), boolean(values['pointcloud']),
                     boolean(values['infrared']), boolean(values['start_camera']), duration, timeout, extra)


def workspace_root():
    for root in Path(__file__).resolve().parents:
        if (root/'src/Sensor_Recording/package.xml').is_file():
            return root
    raise RuntimeError('Cannot locate UAL checkout; launch from the source workspace')
