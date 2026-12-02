"""ROS 2 adapter for absolute navigation and optional exteroceptive updates."""
import time
import json
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.clock import Clock as RclClock, ClockType
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from evtol_perception_interfaces.msg import ReferenceOrigin
from evtol_sim_interfaces.msg import FiveGObservations
from evtol_simulation.coordinates import matrix_quaternion
from evtol_simulation.localization_trace import LocalizationTrace
from evtol_targeting.common import args_config, Health, LATCHED, header, ns, put, xyz, clone

from .absolute import ImuSample, RangeLink, SessionMap, Settings, Timeline, geodetic, vector3
from .landing_reference import LandingReference
from .options import ABSOLUTE_MODES, DIFFERENTIAL_MODES, options, fault_at


RADIO_MODES = ('gnss_imu_5g', 'dgnss_imu_5g', 'dgnss_imu_5g_lidar_camera')


class AbsoluteNode(Node):
    def __init__(self, config):
        super().__init__('ego_localization')
        self.root = '/' + config['namespace'].strip('/')
        self.base_frame = self.root[1:] + '/base_link'
        self.options = options(config.get('localization'))
        self.mode = self.options['mode']
        if self.mode not in ABSOLUTE_MODES:
            raise ValueError('unsupported absolute localization mode')
        exteroceptive = (self.options.get('exteroceptive', {})
                         if self.mode == 'dgnss_imu_5g_lidar_camera' else {})
        landing = (self.options.get('landing_height', {})
                   if self.mode in ('dgnss_imu_5g', 'dgnss_imu_5g_lidar_camera') else {})
        self.landing_reference = LandingReference() if landing.get('enabled') else None
        filter_options = dict(self.options['absolute'])
        if exteroceptive.get('camera_enabled'):
            # The RGB publisher holds a 350 ms capture-order window. Retain
            # margin for image transport and matching while IMU output stays live.
            filter_options['history_s'] = max(.75, filter_options['history_s'])
        if self.options['gnss_fault']['enabled']:
            # The shared fault schedule takes precedence over the branch's
            # older first-IMU-relative experiment mask.
            filter_options.pop('gnss_outage_s', None)
        self.cfg = Settings(**filter_options)
        self.effective_filter_options = filter_options
        self.timeline = Timeline(self.cfg)
        self.timeout = float(config['state']['timeout_s'])
        self.origin = self.home = self.frame = None
        self.session = self.raw_frame = ''
        self.epoch = self.sim_now = self.published = 0
        self.get_logger().info('Starting absolute localization in mode ' + self.mode)
        self.last_imu_wall = None
        self.clock_wall = self.last_stalled_report = time.monotonic()
        self.resets = 0
        self.last_reset = ''
        self.flight_ns = None
        self.flight_phases = deque(maxlen=32)
        self.path = deque(maxlen=20000)
        self.last_path_ns = 0
        self.publish_times = deque(maxlen=1000)
        self.gnss_fault_mode = 'normal'
        self.recoveries = []
        self.pending_recovery = None
        self.health = Health(self, self.root + '/ego_localization')
        self.latency_trace = LocalizationTrace(self, self.root)
        self.exteroceptive = None
        self.pub = self.create_publisher(Odometry, config['state']['fused_topic'], qos_profile_sensor_data)
        self.path_pub = self.create_publisher(Path, self.root + '/localization/path', LATCHED)
        self.status_pub = self.create_publisher(String, self.root + '/localization/status', 10)
        self.create_subscription(ReferenceOrigin, '/simulation/reference_origin', self.on_origin, LATCHED)
        self.create_subscription(NavSatFix, self.root + '/gnss/home', self.on_home, LATCHED)
        # Existing bags publish the same datum under the earlier topic name.
        self.create_subscription(NavSatFix, '/simulation/geodetic_reference', self.on_home, LATCHED)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Imu, self.root + '/imu/data', self.on_imu, qos_profile_sensor_data)
        fix_suffix = '/gnss/differential_fix' if self.mode in DIFFERENTIAL_MODES else '/gnss/fix'
        self.create_subscription(NavSatFix, self.root + fix_suffix, self.on_fix, qos_profile_sensor_data)
        self.create_subscription(String, self.root + '/control/flight_status', self.on_flight, LATCHED)
        if self.mode in RADIO_MODES:
            self.create_subscription(FiveGObservations, self.root + '/five_ga/observations',
                                     self.on_radio, qos_profile_sensor_data)
        if exteroceptive.get('camera_enabled') or exteroceptive.get('lidar_enabled') or landing.get('enabled'):
            from .exteroceptive_node import ExteroceptiveInputs

            self.exteroceptive = ExteroceptiveInputs(self, config, exteroceptive, landing)
        self.create_timer(.2, self.report, clock=RclClock(clock_type=ClockType.STEADY_TIME))

    def reset(self, reason):
        self.timeline = Timeline(self.cfg)
        self.published = 0
        self.last_imu_wall = None
        self.resets += 1
        self.last_reset = reason
        self.health.last = None
        self.flight_ns = None
        self.flight_phases.clear()
        if self.landing_reference is not None:
            self.landing_reference.clear()
        if self.exteroceptive is not None:
            self.exteroceptive.reset()
        self.path.clear()
        self.last_path_ns = 0
        self.publish_times.clear()
        self.gnss_fault_mode = 'normal'
        self.recoveries.clear()
        self.pending_recovery = None
        self.path_pub.publish(Path(header=header(self.sim_now, 'map_enu')))

    def on_flight(self, msg):
        try:
            value = json.loads(msg.data)
            if not isinstance(value, dict) or value.get('session_id') != self.session:
                return
            phase, stamp = value.get('phase'), value.get('stamp_ns')
            if isinstance(stamp, int) and isinstance(phase, str) and stamp >= self.epoch and stamp > 0:
                if not self.flight_phases or stamp >= self.flight_phases[-1][0]:
                    self.flight_phases.append((stamp, phase))
            if phase in ('takeoff', 'flying') and self.flight_ns is None:
                self.flight_ns = value.get('takeoff_stamp_ns') or value.get('stamp_ns') or self.sim_now
        except (ValueError, TypeError):
            pass

    def is_landing(self, stamp):
        phase = next((phase for transition, phase in reversed(self.flight_phases)
                      if transition <= stamp), None)
        return phase == 'landing'

    def fault_base(self):
        return self.flight_ns if self.options['gnss_fault']['time_base'] == 'flight' else self.epoch

    def on_origin(self, msg):
        try:
            origin = vector3(xyz(msg.source_origin_enu))
            epoch = ns(msg.header.stamp)
            if not msg.session_id or not msg.source_frame or msg.header.frame_id != 'map_enu':
                raise ValueError('invalid session origin')
            if self.origin is not None and (
                self.session != msg.session_id or self.raw_frame != msg.source_frame
                or self.epoch != epoch or not np.array_equal(self.origin, origin)
            ):
                self.reset('session_origin_changed')
            self.session, self.epoch = msg.session_id, epoch
            self.origin, self.raw_frame = origin, msg.source_frame
            if self.home is not None:
                self.frame = SessionMap(self.home, self.origin)
        except ValueError as exc:
            self.health.error(exc)

    def on_home(self, msg):
        try:
            home = geodetic([msg.latitude, msg.longitude, msg.altitude])
            if msg.status.status < 0:
                raise ValueError('invalid GNSS georeference status')
            if self.home is not None and self.home != home:
                self.reset('geographic_origin_changed')
            self.home = home
            if self.origin is not None:
                self.frame = SessionMap(self.home, self.origin)
        except ValueError as exc:
            self.health.error(exc)

    def on_clock(self, msg):
        now = ns(msg.clock)
        if now < self.sim_now:
            self.reset('simulation_clock_rewind')
            if self.epoch > now:
                self.origin = self.frame = None
                self.epoch = 0
                self.session = self.raw_frame = ''
        if now != self.sim_now:
            self.clock_wall = time.monotonic()
        self.sim_now = now

    def add(self, kind, msg, data):
        t = ns(msg.header.stamp)
        if t < self.epoch:
            self.timeline.counts[kind + '/before_session'] += 1
            return False
        inserted = self.timeline.add(kind, t, data)
        if not inserted:
            self.health.dropped += 1
        return inserted

    def on_imu(self, msg):
        received_wall = self.latency_trace.now_ns() if self.latency_trace.enabled else None
        try:
            if msg.angular_velocity_covariance[0] < 0 or msg.linear_acceleration_covariance[0] < 0:
                raise ValueError('missing angular velocity or specific force')
            q = msg.orientation
            orientation = np.array([q.x, q.y, q.z, q.w])
            if (msg.orientation_covariance[0] < 0 or not np.isfinite(orientation).all()
                    or np.linalg.norm(orientation) < 1e-9):
                orientation = None
            sample = ImuSample(xyz(msg.angular_velocity), xyz(msg.linear_acceleration), orientation)
            previous = self.timeline.latest_imu
            if self.add('imu', msg, sample) and self.timeline.latest_imu > previous:
                self.last_imu_wall = time.monotonic()
                s = self.timeline.state
                if s.fixed and self.frame is not None and s.t > self.published:
                    if self.sim_now and (self.sim_now - s.t) * 1e-9 > self.timeout:
                        self.timeline.counts['output/stale'] += 1
                    else:
                        self.publish_state(s)
        except (ValueError, np.linalg.LinAlgError) as exc:
            self.health.error(exc)
        finally:
            if received_wall is not None:
                self.latency_trace.emit('estimator_receive', ns(msg.header.stamp), self.session,
                                        observed_ns=received_wall)

    def on_fix(self, msg):
        t = ns(msg.header.stamp)
        base = self.fault_base()
        mode, bias = fault_at(self.options['gnss_fault'], (t-base)*1e-9 if base is not None else None)
        if mode == 'normal' and self.gnss_fault_mode != 'normal':
            self.pending_recovery = t
        self.gnss_fault_mode = mode
        try:
            if self.frame is None:
                data = 'waiting_reference'
            elif mode in ('dropout', 'no_fix'):
                data = 'injected_' + mode
            elif msg.status.status < 0:
                data = 'no_fix'
            else:
                if msg.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
                    covariance = np.eye(3) * self.cfg.gnss_unknown_sigma_m ** 2
                else:
                    covariance = np.asarray(msg.position_covariance).reshape(3, 3)
                data = self.frame.fix([msg.latitude, msg.longitude, msg.altitude], covariance)
                if mode == 'bias':
                    data = (data[0] + np.asarray(bias), data[1])
        except ValueError:
            data = 'invalid_coordinates_or_covariance'
        if self.landing_reference is not None and t >= self.epoch and t > 0:
            outage = self.cfg.gnss_outage_s
            elapsed = (t - self.timeline.first_imu) * 1e-9
            masked = outage and self.timeline.first_imu and outage[0] <= elapsed < outage[1]
            independent = (isinstance(data, tuple) and mode == 'normal' and not masked
                           and msg.status.status == NavSatStatus.STATUS_GBAS_FIX
                           and msg.position_covariance_type == NavSatFix.COVARIANCE_TYPE_KNOWN)
            self.landing_reference.add(t, data if independent else None)
        self.add('fix', msg, data)

    def on_radio(self, msg):
        if self.frame is None or msg.header.frame_id != self.raw_frame:
            self.timeline.counts['radio/waiting_or_wrong_frame'] += 1
            return
        links = []
        for obs in msg.observations:
            # An invalid station should not discard other links in the epoch.
            station = self.frame.station(xyz(obs.base_station_enu))
            links.append(RangeLink(obs.gnb_id, station, obs.measured_range_m, obs.range_sigma_m,
                                   obs.prs_rsrp_dbm, obs.measurement_valid))
        self.add('radio', msg, links)

    def publish_state(self, s):
        msg = Odometry(header=header(s.t, 'map_enu'), child_frame_id=self.base_frame)
        put(msg.pose.pose.position, s.pos)
        q = msg.pose.pose.orientation
        q.x, q.y, q.z, q.w = map(float, matrix_quaternion(s.rot))
        # White gyro density converted to instantaneous sampled rate variance.
        keys = self.timeline.keys
        previous = next((t for t, p in reversed(keys) if p == 0 and t < s.imu_t), 0)
        period = max((s.imu_t - previous) * 1e-9, 1e-4) if previous else .01
        linear, angular, pose_cov, twist_cov = s.output(self.cfg.gyro_noise_density ** 2 / period)
        put(msg.twist.twist.linear, linear)
        put(msg.twist.twist.angular, angular)
        msg.pose.covariance = pose_cov.ravel().tolist()
        msg.twist.covariance = twist_cov.ravel().tolist()
        self.pub.publish(msg)
        if self.latency_trace.enabled:
            published_wall = self.latency_trace.now_ns()
            self.latency_trace.emit('estimator_publish', s.t, self.session,
                                    observed_ns=published_wall, imu_stamp_ns=s.imu_t)
        self.published = s.t
        self.publish_times.append(time.monotonic())
        if self.pending_recovery is not None and s.last_fix >= self.pending_recovery:
            self.recoveries.append(dict(stamp_ns=s.last_fix, correction_m=s.fix_jump, accepted=True))
            self.recoveries = self.recoveries[-100:]
            self.pending_recovery = None
        if s.t - self.last_path_ns >= 200_000_000:
            self.path.append(PoseStamped(header=clone(msg.header), pose=clone(msg.pose.pose)))
            self.path_pub.publish(Path(header=clone(msg.header), poses=list(self.path)))
            self.last_path_ns = s.t
        self.health.ok()

    def report(self):
        s = self.timeline.state
        age = (self.sim_now - self.published) * 1e-9 if self.sim_now and self.published else None
        filter_age = (self.sim_now - s.t) * 1e-9 if self.sim_now and s.fixed else None
        last_absolute = max(s.last_fix, s.last_range)
        last_exteroceptive = max(s.last_lidar, s.last_camera, s.last_landing_height)
        absolute_fresh = bool(last_absolute and (s.t - last_absolute) * 1e-9 <= self.timeout)
        exteroceptive_fresh = bool(last_exteroceptive and (s.t - last_exteroceptive) * 1e-9 <= self.timeout)
        if self.origin is None:
            status = 'waiting_session_origin'
        elif self.home is None:
            status = 'waiting_geographic_origin'
        elif self.last_imu_wall is None or not s.fixed:
            status = 'waiting_imu_attitude_and_valid_fix'
        elif time.monotonic() - self.last_imu_wall > self.timeout or (filter_age is not None and filter_age > self.timeout):
            status = 'stale'
        elif absolute_fresh:
            status = 'tracking'
        else:
            status = 'exteroceptive_aiding' if exteroceptive_fresh else 'inertial_only'
        self.health.details = dict(mode=self.mode, filter_status=status, session=self.session,
                                   state_stamp_ns=self.published, state_age_sim_s=age, filter_age_sim_s=filter_age,
                                   accepted_fix_stamp_ns=s.last_fix, accepted_range_stamp_ns=s.last_range,
                                   accepted_lidar_stamp_ns=s.last_lidar, accepted_camera_stamp_ns=s.last_camera,
                                   accepted_landing_height_stamp_ns=s.last_landing_height,
                                   absolute_update_fresh=absolute_fresh, exteroceptive_update_fresh=exteroceptive_fresh,
                                   fix_correction_m=s.fix_jump, resets=self.resets, last_reset=self.last_reset)
        self.health.details.update({'received_' + k + '_ns': v for k, v in self.timeline.last_received.items()})
        self.health.details.update({k: v for k, v in self.timeline.counts.items() if v})
        if self.exteroceptive is not None and self.exteroceptive.landing_candidate is not None:
            self.health.details['landing_height_candidate'] = self.exteroceptive.landing_candidate
        span = self.publish_times[-1] - self.publish_times[0] if len(self.publish_times) > 1 else 0.
        report = dict(self.health.details, status=status, estimator='absolute', session_id=self.session,
                      stamp_ns=self.sim_now, state_age_s=age,
                      publish_hz=(len(self.publish_times)-1)/span if span else 0.,
                      gnss_fault_time_base_ns=self.fault_base(), gnss_fault_mode=self.gnss_fault_mode,
                      recovery_events=self.recoveries, truth_used_for_estimation=False,
                      counts=dict(self.timeline.counts), effective_filter_config=self.effective_filter_options)
        self.status_pub.publish(String(data=json.dumps(report, allow_nan=False)))
        if status in ('stale', 'inertial_only'):
            self.health.last_error = status
        # The shared Health timer uses node time. Keep diagnostics alive when
        # the ROS clock pauses or its replay publisher vanishes.
        now = time.monotonic()
        if (self.get_parameter('use_sim_time').value and now - self.clock_wall > 1.
                and now - self.last_stalled_report > 1.):
            self.health.emit()
            self.last_stalled_report = now

    def destroy_node(self):
        if self.exteroceptive is not None:
            self.exteroceptive.close()
        return super().destroy_node()


def main(args=None):
    config, ros_args = args_config(args)
    rclpy.init(args=ros_args)
    node = AbsoluteNode(config)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
