from importlib.util import find_spec
import json
from pathlib import Path
import time
import unittest

import numpy as np

from evtol_localization.absolute import CameraDirection, ImuSample, RelativePose, Settings, Timeline, exp_rotation
from evtol_localization.exteroceptive import camera_direction, landing_surface, register_lidar
from evtol_localization.landing_reference import LandingHeight, LandingReference, surveyed_pad


def lidar_scene():
    rng = np.random.default_rng(224)
    surfaces = []
    for coordinate in range(3):
        face = rng.uniform(-2, 2, (350, 3))
        face[:, coordinate] = 2.
        surfaces.append(face)
    return np.vstack(surfaces)


def camera_scene():
    from evtol_localization.vio import Calibration

    rng = np.random.default_rng(23)
    camera = Calibration(640, 480, np.array([[390., 0., 320.], [0., 390., 240.], [0., 0., 1.]]),
                         np.zeros(5))
    world = np.column_stack((rng.uniform(-2, 2, (140, 2)), rng.uniform(3., 7., 140)))
    shift = np.array([.33, .12, .08])
    old = np.zeros((480, 640), np.uint8)
    new = old.copy()
    for point in world:
        texture = rng.integers(20, 255, (7, 7), dtype=np.uint8)
        for image, camera_point in ((old, point), (new, point - shift)):
            projected = camera.k @ (camera_point / camera_point[2])
            x, y = map(round, projected[:2])
            if 4 <= x < 636 and 4 <= y < 476:
                image[y-3:y+4, x-3:x+4] = texture
    return camera, old, new, shift


def ground_scene():
    xy = np.array([(x, y) for x in np.linspace(-1., 1., 25) for y in np.linspace(-1., 1., 25)])
    return np.column_stack((xy, np.full(len(xy), -2.)))


class ExteroceptiveTest(unittest.TestCase):
    def test_relative_updates_keep_shared_position_uncertainty(self):
        timeline = Timeline(Settings())
        imu = ImuSample([0, 0, 0], [0, 0, 9.80665], [0, 0, 0, 1])
        for stamp in (1_000_000_000, 1_100_000_000, 1_200_000_000):
            timeline.add('imu', stamp, imu)
        timeline.add('fix', 1_000_000_000, (np.zeros(3), np.eye(3) * 9))
        timeline.add('lidar', 1_100_000_000, None)
        timeline.add('lidar', 1_200_000_000, RelativePose(
            1_100_000_000, np.array([.1, 0., 0.]), np.eye(3), np.eye(6) * .01))
        self.assertEqual(timeline.counts['lidar/accepted'], 1)
        self.assertEqual(timeline.state.P.shape, (15, 15))
        self.assertGreater(timeline.state.pos[0], .05)
        self.assertGreaterEqual(np.min(np.diag(timeline.state.P[:3, :3])), 9 - 1e-8)
    def test_surveyed_pad_rejects_repeated_flat_obstacle(self):
        reference = LandingReference()
        settings = Settings(history_s=1.)
        timeline = Timeline(settings)
        imu = ImuSample([0, 0, 0], [0, 0, 9.80665], [0, 0, 0, 1])
        start = 1_000_000_000
        timeline.add('imu', start, imu)
        timeline.add('fix', start, (np.array([0, 0, 1.8]), np.eye(3) * .25))
        good_fix = (np.array([0, 0, 2.]), np.eye(3) * .05**2)
        for i in range(1, 8):
            stamp = start + i*100_000_000
            reference.add(stamp, good_fix)
            timeline.add('imu', stamp, imu)
            if i >= 3:
                snapshot, _ = reference.estimate(stamp)
                obstacle = LandingHeight(0., np.zeros(2), np.array([0, 0, -1.2]), .01, 5., snapshot)
                timeline.add('landing_height', stamp, obstacle)
        self.assertEqual(timeline.counts['landing_height/pad_height_disagreement'], 5)
        self.assertAlmostEqual(timeline.state.pos[2], 1.8)
        legitimate = start + 800_000_000
        reference.add(legitimate, good_fix)
        snapshot, _ = reference.estimate(legitimate)
        timeline.add('imu', legitimate, imu)
        pad = LandingHeight(0., np.zeros(2), np.array([0, 0, -2.]), .01, 5., snapshot)
        timeline.add('landing_height', legitimate, pad)
        self.assertEqual(timeline.counts['landing_height/accepted'], 1)
        self.assertGreater(timeline.state.pos[2], 1.9)
        reference.add(legitimate+100_000_000, (good_fix[0], np.eye(3) * 36.))
        self.assertEqual(reference.estimate(legitimate+100_000_000)[1], 'unreliable_dgnss')
        self.assertEqual(reference.estimate(legitimate+1_000_000_000)[1], 'stale_dgnss')

    def test_profile_uses_compiled_touchdown(self):
        profile = dict(heading_deg=0., points=[
            dict(speed_mps=0., height_m=2., distance_m=.1),
            dict(speed_mps=1., height_m=2., distance_m=10.),
            dict(speed_mps=0., height_m=0., distance_m=10.),
        ])
        config = dict(mission=dict(mode='profile', profile=profile, waypoints_enu_m=[[25., 45., 0.]]))
        pad = surveyed_pad(config, {'plane_z_enu_m': 0., 'pad_xy_enu_m': None})
        np.testing.assert_allclose(pad, [0., 10.], atol=1e-10)

    def test_pad_reference_uses_recent_differential_slope(self):
        reference = LandingReference()
        for stamp, height in ((1_000_000_000, 2.4), (1_100_000_000, 2.3), (1_200_000_000, 2.2)):
            reference.add(stamp, (np.array([0., 0., height]), np.eye(3) * .06**2))
        latest = 1_300_000_000
        reference.add(latest+100_000_000, (np.array([0., 0., 12.]), np.eye(3) * .06**2))
        snapshot, reason = reference.estimate(latest)
        self.assertEqual(reason, 'ready')
        self.assertAlmostEqual(snapshot.position[2], 2.1)
        self.assertGreaterEqual(snapshot.sigma[2], .06)
        missed_pad = LandingHeight(0., np.array([2., 0.]), np.array([0., 0., -2.1]), .01, 5., snapshot)
        self.assertEqual(missed_pad.association(np.eye(3), np.zeros(3)), 'outside_surveyed_pad')

    def test_seeded_code_differential_descent_accepts_pad_and_rejects_raised_plane(self):
        from evtol_simulation.configuration import load
        from evtol_simulation.differential_gnss import DifferentialGnssSimulator, solve_differential
        from evtol_simulation.fix_error import displace_fix

        root = Path(__file__).resolve().parents[1]
        legacy = load(root / 'src/evtol_simulation/config/simulation.perception_2k.yaml')['source']['gnss_raw']
        simulator = DifferentialGnssSimulator((47.6, -122.1, 140.), legacy)
        reference = LandingReference()
        timelines = {kind: Timeline(Settings()) for kind in ('pad', 'obstacle', 'baseline')}
        imu = ImuSample([0, 0, 0], [0, 0, 9.80665], [0, 0, 0, 1])
        xyz = ground_scene()
        for i in range(220):
            stamp = 1_000_000_000 + i*100_000_000
            height = 4.8 - i*.015
            rover = displace_fix(*simulator.base_geodetic, [0., 0., height])
            solution = solve_differential(simulator.simulate_epoch(stamp, rover))
            fix = None if solution is None else (solution.position_enu_m, solution.covariance_enu_m2)
            reference.add(stamp, fix)
            capture = stamp + 40_000_000
            for timeline in timelines.values():
                timeline.add('imu', stamp, imu)
                if fix is not None:
                    timeline.add('fix', stamp, fix)
                timeline.add('imu', capture, imu)
            snapshot, _ = reference.estimate(capture)
            if snapshot is None:
                continue
            true_height_at_capture = height - .15*.04
            for kind, surface in (('pad', 0.), ('obstacle', .8)):
                scene = xyz + [0., 0., 2. - true_height_at_capture + surface]
                observed, _ = landing_surface(scene, np.eye(3), 5.)
                self.assertIsNotNone(observed)
                point, scatter = observed
                measurement = LandingHeight(0., np.zeros(2), point, .15**2 + scatter**2, 5., snapshot)
                timelines[kind].add('landing_height', capture, measurement)
        self.assertGreater(timelines['pad'].counts['landing_height/accepted'], 10)
        self.assertGreater(timelines['obstacle'].counts['landing_height/pad_height_disagreement'], 100)
        self.assertEqual(timelines['obstacle'].counts['landing_height/accepted'], 0)
        np.testing.assert_allclose(timelines['obstacle'].state.pos, timelines['baseline'].state.pos, atol=1e-10)

    def test_lidar_registration_retains_only_observable_plane_directions(self):
        old = lidar_scene()
        shift, rotation = np.array([.2, -.1, .13]), exp_rotation(np.array([.03, .04, -.02]))
        new = (old - shift) @ rotation
        result, reason = register_lidar(old, new, np.zeros(3), np.eye(3))
        self.assertEqual(reason, 'accepted')
        position, orientation, covariance, projection = result
        np.testing.assert_allclose(position, shift, atol=.04)
        np.testing.assert_allclose(orientation, rotation, atol=.03)
        self.assertGreater(np.min(np.linalg.eigvalsh(covariance)), 0.)
        result, reason = register_lidar(old[:350], new[:350], np.zeros(3), np.eye(3))
        self.assertEqual(reason, 'accepted_partial')
        _, _, covariance, projection = result
        self.assertEqual(projection.shape, (3, 6))
        np.testing.assert_allclose(projection[:, [1, 2, 3]], 0., atol=.01)
        self.assertGreater(np.min(np.linalg.eigvalsh(covariance)), 0.)

    def test_downward_surface_returns_body_point(self):
        scene = ground_scene()
        rotation = exp_rotation(np.array([.10, .20, 0.]))
        result, reason = landing_surface(scene @ rotation, rotation, 5.)
        self.assertEqual(reason, 'accepted')
        point, sigma = result
        self.assertAlmostEqual((rotation @ point)[2], -2.)
        self.assertGreaterEqual(sigma, 0.)
        self.assertIsNone(landing_surface(scene + [0, 0, 4.], np.eye(3), 5.)[0])

    def test_camera_uses_only_translation_direction(self):
        camera, old, new, shift = camera_scene()
        result, reason = camera_direction(old, new, camera, camera)
        self.assertEqual(reason, 'accepted')
        direction, sigma = result
        self.assertGreater(direction @ (shift / np.linalg.norm(shift)), .93)
        self.assertGreater(sigma, 0.)
        self.assertIsNone(camera_direction(old, old, camera, camera)[0])

        timeline = Timeline(Settings())
        imu = ImuSample([0, 0, 0], [0, 0, 9.80665], [0, 0, 0, 1])
        timeline.add('imu', 1_000_000_000, imu)
        timeline.add('fix', 1_000_000_000, (np.zeros(3), np.eye(3)))
        timeline.add('camera', 1_000_000_000, None)
        timeline.add('imu', 1_100_000_000, imu)
        timeline.add('camera', 1_100_000_000, CameraDirection(
            1_000_000_000, np.array([1., 0., 0.]), np.zeros(3), .08))
        self.assertEqual(timeline.counts['camera/zero_baseline'], 1)
        np.testing.assert_allclose(timeline.state.pos, np.zeros(3))

    def test_old_pose_clone_survives_history_trimming(self):
        def estimate(scale):
            timeline = Timeline(Settings(history_s=.25))
            imu = ImuSample([0, 0, 0], [0, 0, 9.80665], [0, 0, 0, 1])
            timeline.add('imu', 1_000_000_000, imu)
            timeline.add('fix', 1_000_000_000, (np.zeros(3), np.eye(3)))
            timeline.add('lidar', 1_000_000_000, None)
            for stamp in range(1_100_000_000, 1_600_000_000, 100_000_000):
                timeline.add('imu', stamp, imu)
            self.assertGreater(timeline.base.t, 1_000_000_000)
            timeline.add('lidar', 1_400_000_000, RelativePose(
                1_000_000_000, np.array([.2, 0, 0]), np.eye(3), np.eye(6) * .04 * scale**2))
            self.assertEqual(timeline.counts['lidar/accepted'], 1)
            return timeline.state

        nominal, downweighted = estimate(1.), estimate(10.)
        self.assertGreater(nominal.pos[0], downweighted.pos[0])
        self.assertLess(nominal.P[0, 0], downweighted.P[0, 0])


@unittest.skipUnless(find_spec('rclpy'), 'requires built ROS 2 workspace')
class ExteroceptiveRosTest(unittest.TestCase):
    def test_five_source_node_accepts_independent_aids_and_keeps_baseline_output(self):
        from unittest.mock import Mock

        import rclpy
        from evtol_perception_interfaces.msg import ReferenceOrigin
        from sensor_msgs.msg import CameraInfo, Image, Imu, NavSatFix, NavSatStatus, PointCloud2, PointField
        from std_msgs.msg import String

        from evtol_localization.absolute_node import AbsoluteNode
        from evtol_simulation.coordinates import quaternion_matrix
        from evtol_targeting.common import header, put

        calibration, first_image, second_image, optical_shift = camera_scene()
        shift = quaternion_matrix([-.5, .5, -.5, .5]) @ optical_shift
        start, first, second = 1_000_000_000, 1_250_000_000, 1_700_000_000
        acceleration = shift / (.5 * (.70**2 - .25**2))
        acceleration[2] += 9.80665
        extrinsics = dict(xyz_frd_m=[0., 0., 0.], rpy_deg=[0., 0., 0.])
        localization = {
            'mode': 'dgnss_imu_5g_lidar_camera',
            'landing_height': {'enabled': True, 'plane_z_enu_m': 0., 'pad_xy_enu_m': [0., 0.]},
        }
        config = dict(namespace='test_uav', localization=localization,
                      extrinsics={'lidar': extrinsics, 'camera': extrinsics},
                      state={'timeout_s': .3, 'fused_topic': '/test_uav/localization/odometry'})

        def initialize(node):
            node.pub = Mock()
            node.on_origin(ReferenceOrigin(header=header(start, 'map_enu'),
                                           source_frame='map', session_id='test'))
            home = NavSatFix(latitude=45., longitude=120., altitude=560.)
            home.status.status = home.status.STATUS_FIX
            node.on_home(home)
            send_imu(node, start)
            send_differential(node, start)

        def send_differential(node, stamp):
            fix = NavSatFix(header=header(stamp, 'test_uav/gnss_link'),
                            latitude=45., longitude=120., altitude=562.,
                            position_covariance=(np.eye(3) * .05**2).ravel().tolist(),
                            position_covariance_type=NavSatFix.COVARIANCE_TYPE_KNOWN)
            fix.status.status = NavSatStatus.STATUS_GBAS_FIX
            node.on_fix(fix)

        def send_imu(node, stamp):
            msg = Imu(header=header(stamp, 'test_uav/imu_link'))
            msg.orientation.w = 1.
            put(msg.linear_acceleration, acceleration)
            node.on_imu(msg)

        def cloud(stamp, frame, points):
            data = np.asarray(points, dtype='<f4')
            return PointCloud2(header=header(stamp, frame), width=len(data), height=1,
                               fields=[PointField(name=axis, offset=i*4, datatype=7, count=1)
                                       for i, axis in enumerate(('x', 'y', 'z'))],
                               data=data.tobytes(), point_step=12, row_step=12*len(data))

        def enqueue_frame(node, stamp, image, scan):
            adapter = node.exteroceptive
            tag = header(stamp, adapter.optical)
            adapter.camera_info(CameraInfo(header=tag, width=calibration.width, height=calibration.height,
                                           distortion_model='plumb_bob', k=calibration.k.ravel().tolist(),
                                           d=calibration.d.tolist()))
            adapter.enqueue('camera', Image(header=tag, width=calibration.width, height=calibration.height,
                                             step=calibration.width, data=image.tobytes(), encoding='mono8'),
                            (adapter.optical,))
            adapter.enqueue('lidar', cloud(stamp, adapter.lidar_frame, scan), (adapter.lidar_frame,))

        def wait_counts(node, *keys):
            deadline = time.monotonic() + 8.
            while time.monotonic() < deadline:
                node.exteroceptive.poll()
                if all(node.timeline.counts[key] for key in keys):
                    return
                time.sleep(.005)
            self.fail(f'Unapplied sensor updates: {node.timeline.counts}')

        rclpy.init(domain_id=214)
        node = AbsoluteNode(config)
        try:
            initialize(node)
            self.assertAlmostEqual(node.cfg.history_s, .75)
            for stamp in range(start + 10_000_000, first + 1, 10_000_000):
                send_imu(node, stamp)
            self.assertGreater(node.pub.publish.call_count, 0)
            scan = lidar_scene()
            enqueue_frame(node, first, first_image, scan)
            node.exteroceptive.poll()
            self.assertEqual(node.timeline.counts['camera/anchor'], 1)
            self.assertEqual(node.timeline.counts['lidar/anchor'], 1)
            for stamp in range(first + 10_000_000, second + 1, 10_000_000):
                send_imu(node, stamp)
            enqueue_frame(node, second, second_image, scan-shift)
            wait_counts(node, 'lidar/accepted', 'camera/accepted')
            node.exteroceptive.enqueue('landing_height', cloud(second, node.base_frame, ground_scene()),
                                      (node.base_frame,))
            node.exteroceptive.poll()
            self.assertEqual(node.timeline.counts['landing_height/flight_phase'], 1)
            shadow = second + 160_000_000
            node.on_flight(String(data=json.dumps(dict(session_id='test', stamp_ns=shadow, phase='landing'))))
            for stamp in range(second + 10_000_000, shadow + 1, 10_000_000):
                send_imu(node, stamp)
            node.exteroceptive.enqueue('landing_height', cloud(shadow, node.base_frame, ground_scene()),
                                      (node.base_frame,))
            wait_counts(node, 'landing_height/stale_dgnss')
            self.assertEqual(node.exteroceptive.landing_candidate['association'], 'stale_dgnss')
            self.assertEqual(node.timeline.counts['landing_height/accepted'], 0)
            landing = shadow + 160_000_000
            for stamp in range(shadow + 10_000_000, landing + 1, 10_000_000):
                send_imu(node, stamp)
            for stamp in (landing-180_000_000, landing-100_000_000, landing-20_000_000):
                send_differential(node, stamp)
            obstacle = ground_scene() + [0., 0., .8]
            node.exteroceptive.enqueue('landing_height', cloud(landing, node.base_frame, obstacle),
                                      (node.base_frame,))
            wait_counts(node, 'landing_height/pad_height_disagreement')
            valid_pad = landing + 160_000_000
            for stamp in range(landing + 10_000_000, valid_pad + 1, 10_000_000):
                send_imu(node, stamp)
            send_differential(node, valid_pad - 100_000_000)
            send_differential(node, valid_pad - 20_000_000)
            node.exteroceptive.enqueue('landing_height', cloud(valid_pad, node.base_frame, ground_scene()),
                                      (node.base_frame,))
            wait_counts(node, 'landing_height/accepted')
        finally:
            node.destroy_node()
            rclpy.shutdown()

        rclpy.init(domain_id=214)
        config['localization'] = {'mode': 'dgnss_imu_5g_lidar_camera',
                                  'exteroceptive': {'camera_enabled': False, 'lidar_enabled': False}}
        node = AbsoluteNode(config)
        try:
            initialize(node)
            send_imu(node, start + 10_000_000)
            self.assertIsNone(node.exteroceptive)
            self.assertAlmostEqual(node.cfg.history_s, .5)
            self.assertEqual(node.pub.publish.call_count, 1)
        finally:
            node.destroy_node()
            rclpy.shutdown()
