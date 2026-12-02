from dataclasses import replace
from importlib.util import find_spec
from itertools import count
from pathlib import Path
import sys

import numpy as np
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'evtol_simulation'))
from evtol_simulation.configuration import load
from evtol_simulation.fix_error import displace_fix


class DifferentialGnssTests(unittest.TestCase):
    def test_replay_solver_recovers_rover_and_clock_without_truth(self):
        assert find_spec('evtol_simulation.differential_gnss') is not None
        from evtol_simulation.differential_gnss import DifferentialCode, solve_differential

        rover = np.array([27., -11., 9.])
        satellites = 20_200_000. * np.array([
            [0.85, 0.2, 0.4], [-0.8, 0.1, 0.2], [0.1, -0.53, 0.95],
            [0.3, 0.9, 0.2], [0.05, 0.12, 1.1], [-0.5, -0.66, 0.4],
            [0.68, -0.75, 0.22],
        ])
        # The same large, unequal satellite effects are present at both receivers.
        common_errors = (25, -36, 10, 3, -47, 80, 19)
        codes = [DifferentialCode(prn, satellite, np.linalg.norm(satellite) + common + 110.,
                                 np.linalg.norm(satellite - rover) + common + 134., 0.5)
                 for prn, (satellite, common) in enumerate(zip(satellites, common_errors), 1)]
        solution = solve_differential(codes)
        np.testing.assert_allclose(solution.position_enu_m, rover, atol=1e-6)
        assert abs(solution.clock_difference_m - 24.) < 1e-6
        assert np.min(np.linalg.eigvalsh(solution.covariance_enu_m2)) > 0.
        codes[3] = replace(codes[3], rover_pseudorange_m=codes[3].rover_pseudorange_m + 80.)
        np.testing.assert_allclose(solve_differential(codes).position_enu_m, rover, atol=1e-6)


    def test_replay_solver_rejects_insufficient_or_rank_deficient_satellites(self):
        from evtol_simulation.differential_gnss import DifferentialCode, solve_differential

        codes = [DifferentialCode(prn, np.array([prn * 1e6, 0., 2e7]), 2.1e7, 2.1e7, .5)
                 for prn in range(1, 8)]
        assert solve_differential(codes[:3]) is None
        assert solve_differential(codes) is None


    def test_simulated_differential_code_noise_matches_each_mode(self):
        from evtol_simulation.differential_gnss import DifferentialGnssSimulator

        config = load(ROOT / 'src' / 'evtol_simulation' / 'config' / 'simulation.yaml')
        legacy = config['source']['gnss_raw']
        base = (47.6, -122.1, 140.)
        rover_enu = np.array([5., -8., 12.])
        rover = displace_fix(*base, rover_enu)
        for mode, sigma in [('dgnss_imu', .65), ('dgnss_imu_5g', .5),
                            ('dgnss_imu_5g_lidar_camera', .5)]:
            with self.subTest(mode=mode):
                simulator = DifferentialGnssSimulator(base, legacy, mode=mode)
                squared_errors, degrees_of_freedom = 0., 0
                for epoch in range(400):
                    codes = simulator.simulate_epoch(1_000_000_000 + epoch * 100_000_000, rover)
                    values = np.array([code.rover_pseudorange_m - code.base_pseudorange_m
                                       - (np.linalg.norm(code.satellite_enu_m - rover_enu)
                                          - np.linalg.norm(code.satellite_enu_m)) for code in codes])
                    self.assertGreaterEqual(len(codes), 5)
                    self.assertTrue(all(code.residual_sigma_m == sigma for code in codes))
                    # Remove this epoch's common receiver clock before measuring code noise.
                    squared_errors += np.sum((values - values.mean()) ** 2)
                    degrees_of_freedom += len(codes) - 1
                self.assertAlmostEqual(np.sqrt(squared_errors / degrees_of_freedom), sigma, delta=.025)

        previous_settings = dict(legacy)
        del previous_settings['differential_noise_scale_by_mode']
        self.assertEqual(DifferentialGnssSimulator(base, previous_settings, mode='dgnss_imu').residual_sigma_m, .5)


    @unittest.skipUnless(find_spec('rclpy') and find_spec('evtol_sim_interfaces'),
                         'requires a built ROS 2 workspace')
    @patch('evtol_simulation.backend.time')
    def test_ros_epoch_round_trip_keeps_base_stamp_and_covariance(self, mock_clock):
        # Manual ticks represent distinct samples even on a coarse Windows clock.
        mock_clock.time_ns.side_effect = count(1_700_000_000_000_000_000, 100_000_000)
        from evtol_perception_interfaces.msg import ReferenceOrigin
        from evtol_sim_interfaces.msg import DifferentialGnssObservations
        import rclpy
        from rclpy.serialization import deserialize_message, serialize_message
        from sensor_msgs.msg import NavSatStatus
        from evtol_simulation.differential_ros import differential_fix
        from evtol_simulation.sensor_node import SensorNode, header

        config = load(ROOT / 'src' / 'evtol_simulation' / 'config' / 'simulation.yaml')
        config.update(backend='mock', namespace='test_differential',
                      localization={'enabled': True, 'mode': 'dgnss_imu'})
        config['source']['gnss_raw']['enabled'] = False
        rclpy.init()
        sensor = SensorNode(config, 'gnss')
        try:
            sensor.timer.cancel()
            sensor.tick()
            assert 'gnss/differential_fix' not in sensor.pubs
            origin = ReferenceOrigin(header=header(sensor.last_stamp, 'map_enu'),
                                     session_id='differential-test', source_frame='map')
            origin.source_origin_enu.x = 20.
            origin.source_origin_enu.z = 5.
            sensor.on_differential_origin(origin)
            home = sensor.backend.home()
            expected_base = displace_fix(home['latitude'], home['longitude'], home['altitude'], [20., 0., 5.])
            sensor.tick()
            assert sensor.errors == 0, sensor.last_error
            assert 'gnss/fix' in sensor.pubs and 'gnss/differential_fix' in sensor.pubs
            assert 'gnss/raw_observations' not in sensor.pubs
            epoch = sensor.differential_epoch_message(sensor.backend.truth())
            serialized = deserialize_message(serialize_message(epoch), DifferentialGnssObservations)
            self.assertTrue(serialized.observations)
            self.assertTrue(all(code.residual_sigma_m == .65 for code in serialized.observations))
            np.testing.assert_allclose([serialized.base_latitude_deg, serialized.base_longitude_deg,
                                        serialized.base_altitude_m], expected_base, atol=1e-7)
            fix = differential_fix(serialized)
            assert fix.header == serialized.header
            assert fix.status.status == NavSatStatus.STATUS_GBAS_FIX
            assert np.min(np.linalg.eigvalsh(np.asarray(fix.position_covariance).reshape(3, 3))) > 0.
            serialized.observations = []
            invalid = differential_fix(serialized)
            assert invalid.status.status == NavSatStatus.STATUS_NO_FIX
            assert np.isnan(invalid.altitude)
        finally:
            sensor.close()
            sensor.destroy_node()
            rclpy.shutdown()
