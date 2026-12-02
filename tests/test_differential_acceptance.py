"""Acceptance statistics for differential navigation flight/latency evidence."""
from pathlib import Path
from contextlib import redirect_stdout
from io import StringIO
import json
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for package in ('evtol_localization', 'evtol_simulation'):
    sys.path.insert(0, str(ROOT / 'src' / package))

from evtol_localization import metrics

M = 1_000_000
T = 1_000_000_000


def track(stamps, heights):
    stamps = np.asarray(stamps, dtype=np.int64)
    return stamps, np.column_stack((np.zeros((len(stamps), 2)), heights)), np.zeros(len(stamps))


class FlightAccuracyTests(unittest.TestCase):
    def test_signed_error_and_twice_sample_std_for_surveyed_descent(self):
        stamps = T + np.arange(4) * 50 * M
        truth = track(stamps, [8, 7, 6, 5])
        estimate = track(stamps, [8.2, 7.4, 6.2, 5.4])
        report = metrics.summarize(
            truth, estimate, False, max_gap_s=.11,
            flight_window_ns=(stamps[0], stamps[-1]),
            descent_window_ns=(stamps[1], stamps[-1]), ground_z_m=5.,
        )
        flight = report['full_trajectory']
        descent = report['terminal_descent']
        self.assertAlmostEqual(flight['position_2sigma_m'], .2309401076758503)
        self.assertAlmostEqual(descent['up']['signed_mean_m'], 1 / 3)
        self.assertAlmostEqual(descent['up']['two_sigma_m'], .2309401076758503)
        self.assertAlmostEqual(descent['up']['absolute_p95_m'], .4)
        self.assertEqual(descent['truth_agl_m']['end_m'], 0.)
        self.assertTrue(flight['passed'])
        self.assertTrue(descent['passed'])

    def test_gaps_and_unverified_window_prevent_acceptance(self):
        stamps = T + np.array([0, 50, 100, 150, 500, 550]) * M
        truth = track(stamps, [5, 4, 3, 2, 1, 0])
        keep = [0, 1, 4, 5]
        estimate = track(stamps[keep], np.array([5, 4, 3, 2, 1, 0])[keep])
        report = metrics.summarize(truth, estimate, False, max_gap_s=.11, max_truth_gap_s=.15)
        flight = report['full_trajectory']
        self.assertEqual((flight['matched_epochs'], flight['truth_epochs']), (4, 6))
        self.assertEqual(flight['truth_gaps'], 1)
        self.assertTrue(flight['within_limit'])
        self.assertFalse(flight['eligible'])
        self.assertFalse(flight['passed'])
        self.assertIsNone(report['terminal_descent'])


class LatencyTests(unittest.TestCase):
    @staticmethod
    def event(stage, stamp, wall_ms, **metadata):
        return dict(stage=stage, stamp_ns=stamp, wall_ns=wall_ms * M,
                    run_id='run', clock_domain='clock', session_id='',
                    **metadata)

    def test_publish_epoch_is_matched_through_its_exact_imu(self):
        from evtol_localization.latency import LatencyAudit
        audit = LatencyAudit('run', 'clock')
        for output, source, delay in [(T, T - 20 * M, 29), (T + 10 * M, T, 30)]:
            audit.add(self.event('source_sample', source, 100, source='airsim_shared_memory'))
            audit.add(self.event('bridge_acquire', source, 102, source='airsim_shared_memory'))
            audit.add(self.event('estimator_publish', output, 110, imu_stamp_ns=source))
            audit.add(self.event('downstream_receive', output, 100 + delay))
        result = audit.summarize('downstream_receive', T, T + 10 * M, window_verified=True)
        source = result['source_to_endpoint']
        self.assertEqual(source['max_ms'], 30.)
        self.assertEqual(source['at_or_above_limit'], 1)
        self.assertEqual(source['count'], 2)
        self.assertTrue(result['eligible'])
        self.assertFalse(result['within_limit'])
        self.assertFalse(result['passed'])

    def test_bridge_only_cross_host_and_missing_output_do_not_pass(self):
        from evtol_localization.latency import LatencyAudit
        audit = LatencyAudit('run', 'clock')
        audit.add(self.event('bridge_acquire', T, 100, source='airsim_rpc'))
        audit.add(self.event('estimator_publish', T, 105, imu_stamp_ns=T))
        audit.add(self.event('downstream_receive', T, 108))
        outsider = self.event('source_sample', T, 99, source='airsim_shared_memory')
        outsider['clock_domain'] = 'other-host'
        audit.add(outsider)
        audit.add(self.event('estimator_publish', T + 10 * M, 115, imu_stamp_ns=T + 10 * M))
        result = audit.summarize('downstream_receive', T, T + 10 * M, window_verified=True)
        self.assertEqual(result['bridge_to_endpoint']['max_ms'], 8.)
        self.assertEqual(result['missing_endpoint_epochs'], 1)
        self.assertEqual(result['source_to_endpoint']['count'], 0)
        self.assertEqual(result['rejected_clock_events'], 1)
        self.assertIsNone(result['within_limit'])
        self.assertFalse(result['passed'])

    def test_saved_capture_scores_complete_flight_after_landing(self):
        from evtol_localization.accuracy import main
        stamps = [T + index * 50 * M for index in range(4)]
        trace = []
        for index, stamp in enumerate(stamps):
            wall = 100 + 50 * index
            for stage, offset, fields in (
                ('source_sample', 0, dict(source='airsim_shared_memory')),
                ('bridge_acquire', 2, dict(source='airsim_shared_memory')),
                ('estimator_publish', 5, dict(imu_stamp_ns=stamp)),
                ('downstream_receive', 8, {}),
            ):
                trace.append(self.event(stage, stamp, wall + offset, **fields))
        tracks = [[(stamp, [0., 0., 3. - index + offset], 0.)
                   for index, stamp in enumerate(stamps)] for offset in (0., .1)]
        capture = dict(version=1, mode='dgnss_imu_5g_lidar_camera',
                       topics=['/drone1/ground_truth/local_odometry', '/drone1/localization/odometry'],
                       frames=['map_enu', 'map_enu'], tracks=tracks, origin_sessions=['test'], errors=[],
                       statuses=[['test', stamps[0], 'takeoff', stamps[0]],
                                 ['test', stamps[0], 'landed', stamps[-1]]],
                       trace=dict(run_id='run', clock_domain='clock', events=trace,
                                  rejected_clock_events=0, invalid_events=0, conflicts=0))
        with TemporaryDirectory() as folder, redirect_stdout(StringIO()) as report:
            evidence = Path(folder) / 'evidence.json'
            evidence.write_text(json.dumps(capture), encoding='utf8')
            main(['--mode', capture['mode'], '--evidence-input', str(evidence), '--flight-window',
                  '--descent-start-ns', str(stamps[1]), '--ground-z-m', '0.', '--require-pass'])
        result = json.loads(report.getvalue())
        self.assertTrue(result['acceptance_passed'])
        self.assertEqual(result['latency']['source_to_endpoint']['max_ms'], 8.)
        self.assertEqual(result['terminal_descent']['window_end_ns'], stamps[-1])


if __name__ == '__main__':
    unittest.main()
