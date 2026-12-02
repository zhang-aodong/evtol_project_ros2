"""Bounded asynchronous ROS inputs for exteroceptive ESKF observations."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field

import cv2
import numpy as np
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_msgs.msg import TFMessage

from evtol_simulation.coordinates import extrinsic, quaternion_matrix
from evtol_targeting.common import LATCHED, ns, xyz
from evtol_targeting.geometry import cloud_xyz

from .absolute import CameraDirection, RelativePose
from .exteroceptive import camera_direction, landing_surface, register_lidar
from .landing_reference import LandingHeight, surveyed_pad
from .vio import Calibration, gray_image


@dataclass
class InputLane:
    name: str
    interval: int
    frames: deque = field(default_factory=lambda: deque(maxlen=3))
    last_stamp: int = 0
    first: object = None
    work: object = None

    def reset(self):
        self.frames.clear()
        self.last_stamp = 0
        self.first = None
        if self.work is not None:
            self.work[1].cancel()
            self.work = None


class ExteroceptiveInputs:
    def __init__(self, node, config, options, landing):
        self.node = node
        self.lanes = {}
        self.calibrations = {}
        self.landing = landing
        self.landing_candidate = None
        self.body_frame = node.base_frame
        self.lidar_frame = node.root[1:] + '/lidar_link'
        self.camera_frame = node.root[1:] + '/camera_link'
        self.optical = node.root[1:] + '/camera_optical_frame'
        self.camera_from_optical = quaternion_matrix([-.5, .5, -.5, .5])
        # Keep OpenCV from starting a worker per CPU alongside the IMU path.
        cv2.setNumThreads(1)
        self.worker = ThreadPoolExecutor(max_workers=3, thread_name_prefix='ego_exteroceptive')
        extrinsics = config.get('extrinsics', {})
        if options.get('lidar_enabled'):
            self.lidar_translation, self.lidar_rotation = self.calibration(extrinsics['lidar'])
            self.lidar_sigma_scale = options.get('lidar_sigma_scale', 1.)
            self.subscribe_cloud('lidar', options['lidar_topic'],
                                 options['lidar_keyframe_interval_s'], (self.lidar_frame, self.body_frame))
        if options.get('camera_enabled'):
            camera = extrinsics['camera']
            surround = config.get('surround', {})
            if surround.get('enabled'):
                # Acquisition selects the first surround camera as /camera/rgb.
                primary = surround['cameras'][0]
                camera = dict(xyz_frd_m=[0., 0., 0.], rpy_deg=primary['rpy_deg'])
            self.camera_lever, body_from_cam = self.calibration(camera)
            self.body_from_optical = body_from_cam @ self.camera_from_optical
            self.camera_sigma_scale = options.get('camera_sigma_scale', 1.)
            self.image_width = options['camera_max_image_width']
            self.lanes['camera'] = InputLane('camera', round(options['camera_keyframe_interval_s'] * 1e9))
            node.create_subscription(CameraInfo, node.root + '/camera/rgb/camera_info',
                                     self.camera_info, qos_profile_sensor_data)
            node.create_subscription(Image, node.root + '/camera/rgb/image_raw',
                                     lambda msg: self.enqueue('camera', msg, (self.optical,)),
                                     qos_profile_sensor_data)
        if landing.get('enabled'):
            self.target = surveyed_pad(config, landing)
            self.subscribe_cloud('landing_height', landing['topic'], .15, (self.body_frame,))
        if 'camera' in self.lanes or 'lidar' in self.lanes:
            node.create_subscription(TFMessage, '/tf_static', self.static_extrinsics, LATCHED)
        self.timer = node.create_timer(.01, self.poll, clock=Clock(clock_type=ClockType.STEADY_TIME))

    @staticmethod
    def calibration(config):
        position, quaternion = extrinsic(config['xyz_frd_m'], config['rpy_deg'])
        return position, quaternion_matrix(quaternion)

    def subscribe_cloud(self, kind, suffix, interval, frames):
        self.lanes[kind] = InputLane(kind, round(interval * 1e9))
        self.node.create_subscription(PointCloud2, self.node.root + '/' + suffix.strip('/'),
                                      lambda msg: self.enqueue(kind, msg, frames), qos_profile_sensor_data)

    def count(self, kind, reason):
        self.node.timeline.counts[kind + '/' + reason] += 1

    def static_extrinsics(self, msg):
        for stamped in msg.transforms:
            if stamped.header.frame_id != self.body_frame:
                continue
            child = stamped.child_frame_id
            camera = child == self.camera_frame and 'camera' in self.lanes
            lidar = child == self.lidar_frame and 'lidar' in self.lanes
            if not camera and not lidar:
                continue
            kind = 'camera' if camera else 'lidar'
            transform = stamped.transform
            try:
                position = np.array(xyz(transform.translation))
                rotation = transform.rotation
                matrix = quaternion_matrix([rotation.x, rotation.y, rotation.z, rotation.w])
                if not np.isfinite(position).all():
                    raise ValueError('Invalid static translation')
            except ValueError:
                self.count(kind, 'invalid_static_extrinsics')
                continue
            if camera:
                matrix = matrix @ self.camera_from_optical
                old_position, old_matrix = self.camera_lever, self.body_from_optical
                self.camera_lever, self.body_from_optical = position, matrix
            else:
                old_position, old_matrix = self.lidar_translation, self.lidar_rotation
                self.lidar_translation, self.lidar_rotation = position, matrix
            if not np.allclose(position, old_position) or not np.allclose(matrix, old_matrix):
                self.lanes[kind].reset()
                self.count(kind, 'static_extrinsics_updated')

    def camera_info(self, msg):
        stamp = ns(msg.header.stamp)
        if msg.header.frame_id != self.optical or stamp < self.node.epoch or stamp <= 0:
            self.count('camera', 'calibration_frame_or_stamp')
            return
        try:
            self.calibrations[stamp] = Calibration.from_info(msg)
        except ValueError:
            self.count('camera', 'invalid_calibration')
            return
        while len(self.calibrations) > 24:
            self.calibrations.pop(min(self.calibrations))

    def enqueue(self, kind, msg, frames):
        stamp = ns(msg.header.stamp)
        if msg.header.frame_id not in frames or stamp < self.node.epoch or stamp <= 0:
            self.count(kind, 'frame_or_stamp')
            return
        lane = self.lanes[kind]
        if stamp <= lane.last_stamp or stamp - lane.last_stamp < lane.interval:
            return
        if len(lane.frames) == lane.frames.maxlen:
            self.count(kind, 'queue_overflow')
        lane.last_stamp = stamp
        lane.frames.append((stamp, msg))

    def reset(self):
        self.calibrations.clear()
        self.landing_candidate = None
        for lane in self.lanes.values():
            lane.reset()

    def close(self):
        self.worker.shutdown(wait=False, cancel_futures=True)

    def poll(self):
        for lane in self.lanes.values():
            self.poll_lane(lane)

    def poll_lane(self, lane):
        kind = lane.name
        timeline = self.node.timeline
        if lane.work is not None:
            stamp, future = lane.work
            if not future.done():
                return
            lane.work = None
            try:
                observation, result = future.result()
                if observation is None:
                    self.count(kind, 'front_end_' + result)
                    if kind == 'landing_height':
                        self.landing_candidate = dict(stamp_ns=stamp, down_range_m=None,
                                                      association='front_end_' + result)
                elif kind == 'landing_height':
                    self.associate_height(stamp, observation)
                else:
                    if result == 'accepted_partial':
                        self.count(kind, 'front_end_partial')
                    timeline.add(kind, stamp, observation)
            except (ValueError, cv2.error, np.linalg.LinAlgError):
                self.count(kind, 'invalid_input')
        if not lane.frames:
            return
        stamp, msg = lane.frames[0]
        if stamp > timeline.latest_imu:
            return
        pose = timeline.pose_at(stamp)
        if pose is None:
            lane.frames.popleft()
            self.count(kind, 'no_state_at_sample')
            return
        calibration = None
        if kind == 'camera':
            calibration = self.calibrations.get(stamp)
            if calibration is None:
                if timeline.latest_imu - stamp >= timeline.history_ns or len(lane.frames) == lane.frames.maxlen:
                    lane.frames.popleft()
                    self.count(kind, 'missing_synchronized_calibration')
                return
            if (msg.width, msg.height) != (calibration.width, calibration.height):
                lane.frames.popleft()
                self.count(kind, 'image_calibration_dimensions')
                return
        lane.frames.popleft()
        if kind == 'landing_height':
            if not self.node.is_landing(stamp):
                self.count(kind, 'flight_phase')
                return
            _, rotation = pose
            lane.work = stamp, self.worker.submit(self.measure_height, msg, rotation)
            return
        sample = stamp, msg, pose, calibration
        # Disjoint frame pairs avoid counting shared image/scan errors twice.
        if lane.first is None or stamp - lane.first[0] > max(750_000_000, 3*lane.interval):
            lane.first = sample if timeline.add(kind, stamp, None) else None
            return
        first, lane.first = lane.first, None
        measure = self.measure_lidar if kind == 'lidar' else self.measure_camera
        lane.work = stamp, self.worker.submit(measure, first, sample)

    def associate_height(self, stamp, observation):
        timeline = self.node.timeline
        point, variance, downward_range = observation
        height, reason = self.landing_measurement(stamp, point, variance)
        self.landing_candidate = dict(stamp_ns=stamp, down_range_m=downward_range,
                                      association=reason)
        if height is None:
            self.count('landing_height', reason)
            return
        timeline.add('landing_height', stamp, height)

    def landing_measurement(self, stamp, point, variance):
        if not self.node.is_landing(stamp):
            return None, 'flight_phase'
        if self.target is None:
            return None, 'unknown_surveyed_pad'
        reference, reason = self.node.landing_reference.estimate(stamp)
        if reference is None:
            return None, reason
        pose = self.node.timeline.pose_at(stamp)
        if pose is None:
            return None, 'no_state_at_sample'
        rotation = pose[1]
        height = LandingHeight(self.landing['plane_z_enu_m'], self.target, point,
                               variance, self.landing['max_agl_m'], reference)
        lever = self.node.cfg.gnss_lever_flu_m
        independent_agl = reference.position[2] - (rotation @ lever)[2] - height.plane_z
        if not -.5 <= independent_agl <= height.max_agl + 1.:
            return None, 'outside_height_range'
        reason = height.association(rotation, lever)
        return (height, reason) if reason == 'associated' else (None, reason)

    def lidar_points(self, msg):
        points = cloud_xyz(msg)
        if msg.header.frame_id == self.lidar_frame:
            points = points @ self.lidar_rotation.T + self.lidar_translation
        return points

    def measure_lidar(self, first, second):
        old_stamp, old_msg, (old_position, old_rotation), _ = first
        _, msg, (position, rotation), _ = second
        result, reason = register_lidar(self.lidar_points(old_msg), self.lidar_points(msg),
                                       old_rotation.T @ (position - old_position),
                                       old_rotation.T @ rotation)
        if result is None:
            return None, reason
        translation, relative_rotation, covariance, projection = result
        return RelativePose(old_stamp, translation, relative_rotation,
                            covariance * self.lidar_sigma_scale ** 2, projection), reason

    def measure_camera(self, first, second):
        old_stamp, old_msg, _, old_calibration = first
        _, msg, _, calibration = second
        result, reason = camera_direction(gray_image(old_msg, self.image_width),
                                          gray_image(msg, self.image_width),
                                          old_calibration, calibration)
        if result is None:
            return None, reason
        direction, sigma = result
        return CameraDirection(old_stamp, self.body_from_optical @ direction,
                               self.camera_lever, sigma * self.camera_sigma_scale), reason

    def measure_height(self, msg, rotation):
        result, reason = landing_surface(cloud_xyz(msg), rotation, self.landing['max_agl_m'])
        if result is None:
            return None, reason
        point, scatter = result
        variance = self.landing['sigma_m'] ** 2 + scatter ** 2
        return (point, variance, float(-(rotation @ point)[2])), reason
