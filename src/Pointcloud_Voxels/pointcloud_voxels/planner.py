#!/usr/bin/env python3
"""Plan from the acquisition pose to a bbox target in one common fixed frame.

The sensor-frame diagnostic remains available with an empty planning_frame.
This is a planning demonstration, not a closed-loop flight controller.
"""

import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Transform, Twist, Vector3
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA, String
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from .core import filter_points
from .ego import plan_ego, require_native
from .planning import plan_path, planning_grid, point_bounds
from .transport import CloudCache, read_xyz, stamp_ns
from .world import rotation


class PathPlannerNode(Node):
    def __init__(self):
        super().__init__('ship_path_planner')
        defaults = {
            'planner_backend': 'ego',
            'target_cloud_topic': '/ship/points',
            'target_cloud_reliability': 'best_effort',
            'bbox_target_topic': '/ship/bbox_target',
            'bbox_target_reliability': 'best_effort',
            'obstacle_topic': '/livox/lidar/points',
            'pointcloud_reliability': 'best_effort',
            'path_topic': '/ship/path',
            'trajectory_topic': '/ship/trajectory',
            'target_topic': '/ship/target',
            'marker_topic': '/ship/path_markers',
            'status_topic': '/ship/path_status',
            'lidar_frame': 'avia_frame',
            'planning_frame': '',
            'start_pose_topic': '',
            'start_point': [0.0, 0.0, 0.0],
            'target_offset': [0.0, 0.0, 0.0],
            'resolution': 1.0,
            'obstacle_inflation': 0.5,
            'target_exclusion_margin': 0.5,
            'start_clearance': 0.5,
            'goal_clearance': 0.5,
            'margin_xy': 5.0,
            'margin_z': 3.0,
            'max_grid_cells': 200000,
            'smooth_path': True,
            'ego_max_velocity': 2.0,
            'ego_max_acceleration': 2.0,
            'ego_control_point_distance': 1.0,
            'ego_clearance': 0.5,
            'ego_sample_period': 0.1,
            'sync_slop': 0.2,
            'obstacle_cache_size': 20,
            'timestamp_reset_threshold_sec': 30.0,
            'roi_min': [0.5, -10.0, -25.0],
            'roi_max': [80.0, 10.0, 25.0],
            'marker_lifetime': 0.0,
            'marker_size': 0.5,
            'path_width': 0.08,
            'label_height': 1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = {name: self.get_parameter(name).value for name in defaults}
        self.cfg = p
        if p['planning_frame'] and not p['start_pose_topic']:
            raise ValueError('world planning requires a timestamped start_pose_topic')

        if p['planner_backend'] not in ('ego', 'astar'):
            raise ValueError('planner_backend must be ego or astar')
        if p['planner_backend'] == 'ego':
            require_native()
        for name in ('ego_max_velocity', 'ego_max_acceleration',
                     'ego_control_point_distance', 'ego_clearance', 'ego_sample_period'):
            if not np.isfinite(float(p[name])) or float(p[name]) <= 0.0:
                raise ValueError(f'{name} must be finite and positive')

        if p['target_cloud_reliability'] not in ('best_effort', 'reliable'):
            raise ValueError('target_cloud_reliability must be best_effort or reliable')
        if p['pointcloud_reliability'] not in ('best_effort', 'reliable'):
            raise ValueError('pointcloud_reliability must be best_effort or reliable')
        if p['bbox_target_reliability'] not in ('best_effort', 'reliable'):
            raise ValueError('bbox_target_reliability must be best_effort or reliable')
        for name in ('resolution', 'marker_size', 'path_width', 'label_height'):
            if not np.isfinite(float(p[name])) or float(p[name]) <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
        for name in ('obstacle_inflation', 'target_exclusion_margin',
                     'start_clearance', 'goal_clearance', 'margin_xy',
                     'margin_z', 'sync_slop', 'marker_lifetime'):
            if not np.isfinite(float(p[name])) or float(p[name]) < 0.0:
                raise ValueError(f'{name} must be finite and non-negative')
        if int(p['max_grid_cells']) <= 0 or int(p['obstacle_cache_size']) <= 0:
            raise ValueError('max_grid_cells and obstacle_cache_size must be positive')
        if not np.isfinite(float(p['timestamp_reset_threshold_sec'])) or float(p['timestamp_reset_threshold_sec']) <= 0:
            raise ValueError('timestamp_reset_threshold_sec must be finite and positive')
        self.start_point = np.asarray(p['start_point'], dtype=float)
        self.start_offset = self.start_point.copy()
        self.target_offset = np.asarray(p['target_offset'], dtype=float)
        if self.start_point.shape != (3,) or not np.isfinite(self.start_point).all():
            raise ValueError('start_point must contain three finite values')
        if self.target_offset.shape != (3,) or not np.isfinite(self.target_offset).all():
            raise ValueError('target_offset must contain three finite values')
        # Validate ROI and planning parameters before any sensor message.
        filter_points(np.empty((0, 3)), p['roi_min'], p['roi_max'])
        planning_grid(self.start_point, self.start_point + np.array([1.0, 0.0, 0.0]), [],
                      p['resolution'], p['obstacle_inflation'], p['margin_xy'],
                      p['margin_z'], p['start_clearance'], p['goal_clearance'],
                      p['max_grid_cells'])

        self.cache = CloudCache(int(p['obstacle_cache_size']),
                                float(p['timestamp_reset_threshold_sec']))
        self.pose_cache = CloudCache(int(p['obstacle_cache_size']),
                                     float(p['timestamp_reset_threshold_sec']))
        self.last_target = None
        self.bbox_target = None
        self.last_status = 'waiting_for_target'
        self.last_log = 0.0

        self.path_pub = self.create_publisher(Path, p['path_topic'], 1)
        self.trajectory_pub = self.create_publisher(
            MultiDOFJointTrajectory, p['trajectory_topic'], 1)
        self.target_pub = self.create_publisher(PointStamped, p['target_topic'], 1)
        self.marker_pub = self.create_publisher(MarkerArray, p['marker_topic'], 1)
        self.status_pub = self.create_publisher(String, p['status_topic'], 1)
        if p['start_pose_topic']:
            self.pose_sub = self.create_subscription(PoseStamped, p['start_pose_topic'], self._pose_callback, 20)
        self.target_sub = self.create_subscription(
            PointCloud2, p['target_cloud_topic'], self._target_callback,
            QoSProfile(depth=1, reliability=(
                ReliabilityPolicy.RELIABLE
                if p['target_cloud_reliability'] == 'reliable'
                else ReliabilityPolicy.BEST_EFFORT
            )),
        )
        self.bbox_target_sub = self.create_subscription(
            PointStamped, p['bbox_target_topic'], self._bbox_target_callback,
            QoSProfile(depth=1, reliability=(
                ReliabilityPolicy.RELIABLE
                if p['bbox_target_reliability'] == 'reliable'
                else ReliabilityPolicy.BEST_EFFORT
            )),
        )
        if str(p['obstacle_topic']).strip():
            self.obstacle_sub = self.create_subscription(
                PointCloud2, p['obstacle_topic'], self._obstacle_callback,
                QoSProfile(depth=3, reliability=(
                    ReliabilityPolicy.RELIABLE
                    if p['pointcloud_reliability'] == 'reliable'
                    else ReliabilityPolicy.BEST_EFFORT
                )),
            )
        self.get_logger().info(
            f"backend={p['planner_backend']} target={p['target_cloud_topic']} obstacle={p['obstacle_topic']} -> "
            f"{p['path_topic']}, {p['marker_topic']}"
        )

    def _warn(self, message):
        self.get_logger().warning(message, throttle_duration_sec=5.0)

    def _obstacle_callback(self, message):
        try:
            if self.cache.append(message):
                self.last_target = None
                self.bbox_target = None
                self._publish_failure(message.header, 'playback_time_reset', None, None)
            if self.last_target is not None and self.last_status == 'no_obstacle_cloud':
                self._plan_target(self.last_target)
        except (ValueError, TypeError, OverflowError) as error:
            self._warn(f'Obstacle cloud rejected: {error}')

    def _pose_callback(self, message):
        try:
            self.pose_cache.append(message)
            if self.last_target is not None and self.last_status == 'no_start_pose':
                self._plan_target(self.last_target)
        except (ValueError, TypeError, OverflowError) as error:
            self._warn(f'Start pose rejected: {error}')

    def _points(self, message):
        points = read_xyz(message)
        if self.cfg['planning_frame']:
            # Input was already cropped in the acquisition sensor frame by
            # the world adapter. A sensor ROI is not a fixed world AABB.
            return points[np.isfinite(points).all(axis=1)]
        return filter_points(points, self.cfg['roi_min'], self.cfg['roi_max'])

    def _target_callback(self, message):
        self.last_target = message
        self._plan_target(message)

    def _bbox_target_callback(self, message):
        self.bbox_target = message
        if self.last_target is None:
            return
        try:
            if abs(stamp_ns(message) - stamp_ns(self.last_target)) <= (
                    float(self.cfg['sync_slop']) * 1e9):
                self._plan_target(self.last_target)
        except (ValueError, TypeError, OverflowError):
            pass

    def _matching_bbox_target(self, message):
        if self.bbox_target is None:
            return None
        frame = message.header.frame_id
        if (self.bbox_target.header.frame_id and frame
                and self.bbox_target.header.frame_id != frame):
            return None
        try:
            slop = 0.0 if self.cfg['planning_frame'] else float(self.cfg['sync_slop'])
            if abs(stamp_ns(self.bbox_target) - stamp_ns(message)) > slop * 1e9:
                return None
        except (ValueError, TypeError, OverflowError):
            return None
        point = self.bbox_target.point
        return np.array([float(point.x), float(point.y), float(point.z)])

    def _plan_target(self, message):
        target = None
        bounds = None
        try:
            target_points = self._points(message)
            if len(target_points) == 0:
                self._publish_failure(message.header, 'empty_target_cloud', None, None)
                return
            frame = message.header.frame_id
            expected_frame = self.cfg['planning_frame'] or self.cfg['lidar_frame']
            if expected_frame and frame != expected_frame:
                raise ValueError('target cloud frame must match the configured planning frame')
            if self.cfg['start_pose_topic']:
                # The world adapter publishes the exact cloud acquisition pose.
                # Never start a historical snapshot at the current aircraft pose.
                pose = self.pose_cache.nearest(stamp_ns(message), 0.0)
                if pose is None:
                    self._publish_failure(message.header, 'no_start_pose', None, None)
                    return
                if pose.header.frame_id != frame:
                    raise ValueError('start pose and target frames differ')
                position, q = pose.pose.position, pose.pose.orientation
                self.start_point = (np.array([position.x, position.y, position.z])
                                    + rotation([q.x, q.y, q.z, q.w]) @ self.start_offset)
                if not np.isfinite(self.start_point).all():
                    raise ValueError('start pose position is not finite')
            lower, upper, center = point_bounds(target_points)
            bbox_target = self._matching_bbox_target(message)
            target = (bbox_target if bbox_target is not None else center) + self.target_offset
            bounds = (lower, upper)
            obstacles = np.empty((0, 3), dtype=float)
            if str(self.cfg['obstacle_topic']).strip():
                obstacle_message = self.cache.nearest(
                    stamp_ns(message), 0.0 if self.cfg['planning_frame'] else float(self.cfg['sync_slop']))
                if obstacle_message is None:
                    self._publish_failure(
                        message.header, 'no_obstacle_cloud', target, (lower, upper))
                    return
                if (obstacle_message.header.frame_id and frame
                        and obstacle_message.header.frame_id != frame):
                    raise ValueError('obstacle and target cloud frames differ')
                obstacles = self._points(obstacle_message)
                margin = float(self.cfg['target_exclusion_margin'])
                keep = ~np.all(
                    (obstacles >= lower - margin) & (obstacles <= upper + margin),
                    axis=1,
                )
                obstacles = obstacles[keep]
            started = time.perf_counter()
            planning_args = (
                self.start_point, target, obstacles,
                float(self.cfg['resolution']),
                float(self.cfg['obstacle_inflation']),
                float(self.cfg['margin_xy']),
                float(self.cfg['margin_z']),
                float(self.cfg['start_clearance']),
                float(self.cfg['goal_clearance']),
                int(self.cfg['max_grid_cells']),
            )
            if self.cfg['planner_backend'] == 'ego':
                result = plan_ego(
                    *planning_args,
                    max_velocity=float(self.cfg['ego_max_velocity']),
                    max_acceleration=float(self.cfg['ego_max_acceleration']),
                    control_point_distance=float(self.cfg['ego_control_point_distance']),
                    clearance=float(self.cfg['ego_clearance']),
                    sample_period=float(self.cfg['ego_sample_period']),
                )
            else:
                result = plan_path(*planning_args, smooth=bool(self.cfg['smooth_path']))
            elapsed = time.perf_counter() - started
            if result is None:
                self._publish_failure(message.header, 'no_path', target, (lower, upper))
                self._warn('No 3D path found for the current bbox target')
                return
            self._publish_success(
                message.header, target, lower, upper, result, elapsed)
        except (ValueError, TypeError, OverflowError, RuntimeError) as error:
            self._publish_failure(message.header, f'blocked: {error}', target, bounds)
            self._warn(f'Path planning rejected: {error}')

    def _publish_failure(self, header, status, target, bounds):
        self.last_status = status
        self._publish_path(header, np.empty((0, 3)))
        self._publish_trajectory(header, None)
        if target is not None:
            self._publish_target(header, target)
        self._publish_markers(header, target, bounds, np.empty((0, 3)), status, 0.0)
        self._publish_status(status)
        self._warn(f'Path planner: {status}')

    def _publish_success(self, header, target, lower, upper, result, elapsed):
        self.last_status = 'ok'
        self._publish_path(header, result.waypoints)
        self._publish_trajectory(header, result)
        self._publish_target(header, target)
        self._publish_markers(
            header, target, (lower, upper), result.waypoints, 'ok', result.length)
        self._publish_status(
            f"ok backend={self.cfg['planner_backend']} "
            f'waypoints={len(result.waypoints)} length={result.length:.2f}m')
        now = time.monotonic()
        if now - self.last_log >= 2.0:
            self.get_logger().info(
                f'path ok: target=({target[0]:.2f},{target[1]:.2f},{target[2]:.2f}) '
                f'points={len(result.waypoints)} length={result.length:.2f}m '
                f"backend={self.cfg['planner_backend']} plan={elapsed * 1000:.1f}ms"
            )
            self.last_log = now

    def _publish_path(self, header, waypoints):
        message = Path()
        message.header = header
        for point in waypoints:
            pose = PoseStamped()
            pose.header = header
            pose.pose.position = Point(
                x=float(point[0]), y=float(point[1]), z=float(point[2]))
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        self.path_pub.publish(message)

    def _publish_target(self, header, target):
        message = PointStamped()
        message.header = header
        message.point = Point(
            x=float(target[0]), y=float(target[1]), z=float(target[2]))
        self.target_pub.publish(message)

    def _publish_trajectory(self, header, result):
        # Observation stamp and relative sample times describe a replay
        # trajectory. This topic is not a flight-controller command stream.
        message = MultiDOFJointTrajectory(header=header, joint_names=['base_link'])
        if result is not None and self.cfg['planner_backend'] == 'ego':
            for position, velocity, acceleration, seconds in zip(
                    result.waypoints, result.velocities, result.accelerations,
                    result.time_from_start):
                transform = Transform(translation=Vector3(
                    x=float(position[0]), y=float(position[1]), z=float(position[2])))
                transform.rotation.w = 1.0
                nanos = int(round(float(seconds) * 1e9))
                message.points.append(MultiDOFJointTrajectoryPoint(
                    transforms=[transform],
                    velocities=[Twist(linear=Vector3(
                        x=float(velocity[0]), y=float(velocity[1]), z=float(velocity[2])))],
                    accelerations=[Twist(linear=Vector3(
                        x=float(acceleration[0]), y=float(acceleration[1]), z=float(acceleration[2])))],
                    time_from_start=Duration(sec=nanos // 10**9, nanosec=nanos % 10**9),
                ))
        self.trajectory_pub.publish(message)

    def _publish_status(self, status):
        self.status_pub.publish(String(data=status))

    def _publish_markers(self, header, target, bounds, waypoints, status, length):
        p = self.cfg
        markers = [Marker(header=header, action=Marker.DELETEALL)]
        lifetime_ns = int(float(p['marker_lifetime']) * 1e9)
        lifetime = Duration(sec=lifetime_ns // 10**9, nanosec=lifetime_ns % 10**9)

        def marker(namespace, marker_id, marker_type, rgba, scale):
            item = Marker(header=header, ns=namespace, id=marker_id,
                          type=marker_type, action=Marker.ADD)
            item.pose.orientation.w = 1.0
            item.scale.x, item.scale.y, item.scale.z = scale
            item.color = ColorRGBA(
                r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3]))
            item.lifetime = lifetime
            return item

        start = marker('path_start', 0, Marker.SPHERE, (0.1, 1.0, 0.2, 1.0),
                       (float(p['marker_size']),) * 3)
        start.pose.position = Point(
            x=float(self.start_point[0]), y=float(self.start_point[1]),
            z=float(self.start_point[2]))
        markers.append(start)
        if target is not None:
            target_marker = marker(
                'path_target', 0, Marker.SPHERE, (1.0, 0.2, 0.1, 1.0),
                (float(p['marker_size']),) * 3)
            target_marker.pose.position = Point(
                x=float(target[0]), y=float(target[1]), z=float(target[2]))
            markers.append(target_marker)
        if bounds is not None:
            lower, upper = bounds
            corners = np.array([
                [lower[0], lower[1], lower[2]], [upper[0], lower[1], lower[2]],
                [upper[0], upper[1], lower[2]], [lower[0], upper[1], lower[2]],
                [lower[0], lower[1], upper[2]], [upper[0], lower[1], upper[2]],
                [upper[0], upper[1], upper[2]], [lower[0], upper[1], upper[2]],
            ])
            edges = ((0, 1), (1, 2), (2, 3), (3, 0),
                     (4, 5), (5, 6), (6, 7), (7, 4),
                     (0, 4), (1, 5), (2, 6), (3, 7))
            bbox = marker('path_bbox', 0, Marker.LINE_LIST, (1.0, 0.85, 0.1, 1.0),
                          (0.06, 0.06, 0.06))
            bbox.points = [Point(x=float(corners[index][0]),
                                 y=float(corners[index][1]),
                                 z=float(corners[index][2]))
                           for edge in edges for index in edge]
            markers.append(bbox)
        if len(waypoints):
            path_marker = marker('path_line', 0, Marker.LINE_STRIP,
                                 (0.0, 0.9, 1.0, 1.0),
                                 (float(p['path_width']),) * 3)
            path_marker.points = [Point(x=float(point[0]), y=float(point[1]),
                                        z=float(point[2])) for point in waypoints]
            markers.append(path_marker)
        label = marker('path_label', 0, Marker.TEXT_VIEW_FACING,
                       (1.0, 1.0, 1.0, 1.0), (0.0, 0.0, 0.5))
        anchor = target if target is not None else self.start_point
        label.pose.position = Point(
            x=float(anchor[0]), y=float(anchor[1]),
            z=float(anchor[2] + float(p['label_height'])))
        label.text = f"{p['planner_backend'].upper()} {status} len={length:.1f}m"
        markers.append(label)
        self.marker_pub.publish(MarkerArray(markers=markers))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PathPlannerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
