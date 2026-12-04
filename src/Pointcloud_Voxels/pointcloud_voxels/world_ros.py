"""World-frame I/O owned by the selection node, so every output shares one origin."""

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PoseStamped, Quaternion
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from .core import filter_points
from .odometry_adapter import OdometryAdapter
from .transport import read_xyz, stamp_ns
from .world import PoseUnavailable, WorldFrame, rotation_quaternion, transform_points


class WorldGeometry:
    def __init__(self, node):
        self.node = node
        defaults = {
            'output_frame': '',  # empty explicitly retains the sensor-frame diagnostic
            'odometry_topic': '/Odometry',
            'odometry_frame': 'odom',
            'odometry_child_frame': 'base_link',
            'odometry_metric_frame': 'odometry_metric',
            'odometry_position_mode': 'cartesian',
            'odometry_convention': 'enu',
            'geodetic_reference_explicit': False,
            'geodetic_reference': [0.0, 0.0, 0.0],
            'lidar_to_body': np.eye(4).flatten().tolist(),
            'world_coordinates_confirmed': False,
            'world_origin_mode': 'first_pose',
            'world_origin': [0.0, 0.0, 0.0],
            'odometry_cache_size': 8192,
            'pose_max_gap': 0.2,
            'pose_tolerance': 0.03,
            'world_cloud_topic': '/ship/world_cloud',
            'planning_pose_topic': '/ship/planning_pose',
            'world_origin_topic': '/ship/world_origin',
        }
        for name, value in defaults.items():
            node.declare_parameter(name, value)
        self.cfg = {name: node.get_parameter(name).value for name in defaults}
        p = self.cfg
        self.enabled = bool(p['output_frame'])
        if not self.enabled:
            return
        if p['output_frame'] in (node.cfg['lidar_frame'], p['odometry_child_frame'], p['odometry_frame']):
            raise ValueError('output_frame must be a distinct fixed takeoff frame')
        if not p['odometry_frame'] or not p['odometry_child_frame']:
            raise ValueError('world mode requires explicit odometry parent and child frames')
        if p['world_origin_mode'] not in ('first_pose', 'explicit'):
            raise ValueError('world_origin_mode must be first_pose or explicit')
        self.poses = WorldFrame(
            p['lidar_to_body'],
            p['world_origin'] if p['world_origin_mode'] == 'explicit' else None,
            int(p['odometry_cache_size']), float(p['pose_max_gap']), float(p['pose_tolerance']),
            float(node.cfg['timestamp_reset_threshold_sec']))
        self.adapter = OdometryAdapter(
            p['odometry_position_mode'], p['odometry_convention'],
            p['geodetic_reference'] if p['geodetic_reference_explicit'] else None)
        self.origin_published = False
        self.cloud_pub = node.create_publisher(PointCloud2, p['world_cloud_topic'], 2)
        self.pose_pub = node.create_publisher(PoseStamped, p['planning_pose_topic'], 10)
        self.origin_pub = node.create_publisher(
            PoseStamped, p['world_origin_topic'],
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.sub = node.create_subscription(
            Odometry, p['odometry_topic'], self.on_odometry,
            QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.reset_service = node.create_service(Trigger, '~/set_takeoff_origin', self.set_origin)
        if not p['world_coordinates_confirmed']:
            node._warn('World output awaits confirmed METRIC odometry axes and LiDAR-to-body extrinsics; '
                       'set world_coordinates_confirmed only after checking the source.')

    def header(self, header):
        return Header(stamp=header.stamp, frame_id=self.cfg['output_frame']) if self.enabled else header

    def on_odometry(self, message):
        if not self.cfg['world_coordinates_confirmed']:
            return
        try:
            if (message.header.frame_id != self.cfg['odometry_frame']
                    or message.child_frame_id != self.cfg['odometry_child_frame']):
                raise ValueError('odometry parent/child frames differ from the configured rigid pose')
            p, q = message.pose.pose.position, message.pose.pose.orientation
            timestamp = stamp_ns(message)
            position, orientation = self.adapter.convert([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
            if self.poses.append(timestamp, position, orientation):
                self.node._reset_geometry(message.header)
                self.node._warn('Odometry time reset: cleared observations, retained the fixed takeoff origin.')
            if not self.origin_published:
                self.publish_origin(message.header)
            self.node._process_pending()
        except (ValueError, TypeError, OverflowError) as error:
            self.node._warn(f'Odometry rejected: {error}')

    def publish_origin(self, header):
        if self.poses.origin is None:
            return
        message = PoseStamped(header=Header(stamp=header.stamp, frame_id=self.cfg['odometry_metric_frame']))
        message.pose.position = Point(**dict(zip(('x', 'y', 'z'), map(float, self.poses.origin))))
        message.pose.orientation.w = 1.0
        self.origin_pub.publish(message)
        self.origin_published = True

    def set_origin(self, request, response):
        if not self.poses.poses:
            response.success, response.message = False, 'No valid metric odometry received'
            return response
        self.poses.origin = self.poses.poses[-1][0].copy()
        timestamp = self.poses.times[-1]
        header = Header(stamp=Time(sec=timestamp//10**9, nanosec=timestamp % 10**9))
        self.node._reset_geometry(header)
        # Do not reprocess old delayed detections in the new coordinate epoch.
        self.node.last_processed_ns = timestamp
        self.publish_origin(header)
        response.success, response.message = True, 'Takeoff origin fixed at the latest body position; old geometry cleared'
        return response

    def at(self, cloud):
        if not self.enabled:
            return None
        if not self.cfg['world_coordinates_confirmed']:
            raise PoseUnavailable('world coordinate convention/extrinsics not confirmed')
        if cloud.header.frame_id != self.node.cfg['lidar_frame']:
            raise ValueError('cloud frame differs from calibrated LiDAR frame')
        return self.poses.at(stamp_ns(cloud))

    def publish_context(self, cloud, transform):
        if transform is None:
            return
        header = self.header(cloud.header)
        # Sensor ROI is applied BEFORE the rigid transform, never to world XYZ.
        points = filter_points(read_xyz(cloud), self.node.cfg['roi_min'], self.node.cfg['roi_max'])
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(
            header, transform_points(points, transform).astype(np.float32)))
        pose = PoseStamped(header=header)
        pose.pose.position = Point(**dict(zip(('x', 'y', 'z'), map(float, transform[:3, 3]))))
        pose.pose.orientation = Quaternion(**dict(zip(('x', 'y', 'z', 'w'),
                                                       map(float, rotation_quaternion(transform[:3, :3])))))
        self.pose_pub.publish(pose)

    def clear_context(self, header):
        if self.enabled:
            self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(
                self.header(header), np.empty((0, 3), dtype=np.float32)))

    @staticmethod
    def groups(groups, transform):
        return ({key: transform_points(points, transform) for key, points in groups.items()}
                if transform is not None else groups)
