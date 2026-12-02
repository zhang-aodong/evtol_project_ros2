"""Exact-epoch, same-host wall latency accounting for a live acceptance run."""
from collections import defaultdict
from statistics import mean

import numpy as np


SOURCE = 'airsim_shared_memory'
LIMIT_NS = 30_000_000
STAGES = frozenset({
    'source_sample', 'bridge_acquire', 'bridge_dequeue', 'imu_publish',
    'estimator_receive', 'estimator_publish', 'state_receive', 'state_publish',
    'downstream_receive',
})
ENDPOINTS = {
    'downstream_receive': 'independent acceptance observer receives estimator odometry',
    'estimator_publish': 'estimator odometry publisher returns',
    'state_receive': 'fused state adapter receives estimator odometry',
    'state_publish': 'fused state adapter state odometry publisher returns',
}


def distribution(durations_ns):
    count = len(durations_ns)
    milliseconds = np.asarray(durations_ns) / 1_000_000.
    return dict(
        count=count, mean_ms=mean(durations_ns) / 1_000_000. if count else None,
        p50_ms=float(np.percentile(milliseconds, 50)) if count else None,
        p95_ms=float(np.percentile(milliseconds, 95)) if count else None,
        p99_ms=float(np.percentile(milliseconds, 99)) if count else None,
        max_ms=float(max(milliseconds)) if count else None,
        at_or_above_limit=sum(delay >= LIMIT_NS for delay in durations_ns),
    )


class LatencyAudit:
    def __init__(self, run_id, clock_domain):
        self.run_id = run_id
        self.clock_domain = clock_domain
        self.events = defaultdict(dict)
        self.rejected_clock_events = 0
        self.invalid_events = 0
        self.conflicts = 0

    def add(self, event):
        if not isinstance(event, dict):
            self.invalid_events += 1
            return
        if event.get('run_id') != self.run_id:
            return
        if event.get('clock_domain') != self.clock_domain:
            self.rejected_clock_events += 1
            return
        stage, epoch, wall = (event.get(field) for field in ('stage', 'stamp_ns', 'wall_ns'))
        if (not isinstance(stage, str) or stage not in STAGES or type(epoch) is not int
                or type(wall) is not int or min(epoch, wall) <= 0):
            self.invalid_events += 1
            return
        previous = self.events[stage].setdefault(epoch, event)
        if previous != event:
            self.conflicts += 1

    def summarize(self, endpoint, start_ns, end_ns, window_verified=False, max_output_gap_s=.15,
                  start_stage="source_sample", observed_epochs=()):
        outputs = self.events['estimator_publish']
        destinations = self.events[endpoint]
        epochs = sorted(stamp for stamp in set(outputs) | set(destinations) | set(observed_epochs)
                        if (start_ns is None or start_ns <= stamp) and (end_ns is None or stamp <= end_ns))
        spans = {
            'source_to_endpoint': [], 'bridge_to_endpoint': [],
            'source_to_bridge': [], 'bridge_buffer': [],
            'imu_publish_to_estimator_receive': [], 'imu_receive_to_estimator_publish': [],
            'estimator_publish_to_endpoint': [],
        }
        source_types = set()
        sessions = set()
        missing = incomplete = invalid_interval = 0
        for epoch in epochs:
            destination = destinations.get(epoch)
            published = outputs.get(epoch)
            if not destination or not published:
                missing += destination is None
                incomplete += published is None
                continue
            imu_stamp = published.get('imu_stamp_ns')
            if type(imu_stamp) is not int or not 0 < imu_stamp <= epoch:
                incomplete += 1
                continue
            bridge = self.events['bridge_acquire'].get(imu_stamp, {})
            source = self.events['source_sample'].get(imu_stamp, {})
            dequeue = self.events['bridge_dequeue'].get(imu_stamp, {})
            imu_published = self.events['imu_publish'].get(imu_stamp, {})
            receive = self.events['estimator_receive'].get(imu_stamp, {})
            for event in (published, destination, receive):
                if isinstance(event.get('session_id'), str) and event['session_id']:
                    sessions.add(event['session_id'])
            if isinstance(bridge.get('source'), str):
                source_types.add(bridge['source'])
            endpoint_wall = destination['wall_ns']
            if start_stage == 'imu_publish':
                if imu_published:
                    duration = endpoint_wall - imu_published['wall_ns']
                    if duration >= 0:
                        spans['source_to_endpoint'].append(duration)
                    else:
                        invalid_interval += 1
            elif source.get('source') == SOURCE == bridge.get('source'):
                duration = endpoint_wall - source['wall_ns']
                if source['wall_ns'] <= bridge['wall_ns'] <= endpoint_wall:
                    spans['source_to_endpoint'].append(duration)
                    spans['source_to_bridge'].append(bridge['wall_ns'] - source['wall_ns'])
                else:
                    invalid_interval += 1
            if bridge and bridge['wall_ns'] <= endpoint_wall:
                spans['bridge_to_endpoint'].append(endpoint_wall - bridge['wall_ns'])
            # Publish API return can follow the receiver callback on some DDS paths.
            comparisons = (
                ('bridge_buffer', bridge.get('wall_ns'), dequeue.get('wall_ns')),
                ('imu_publish_to_estimator_receive', imu_published.get('wall_ns'), receive.get('wall_ns')),
                ('imu_receive_to_estimator_publish', receive.get('wall_ns'), published['wall_ns']),
                ('estimator_publish_to_endpoint', published['wall_ns'], endpoint_wall),
            )
            for name, start, end in comparisons:
                if start is not None and end is not None:
                    spans[name].append(end - start)
        scores = {name: distribution(values) for name, values in spans.items()}
        source_count = scores['source_to_endpoint']['count']
        expected = len(epochs)
        intervals = [(b-a) * 1e-9 for a, b in zip(epochs, epochs[1:])]
        boundary_gap_s = (max(epochs[0] - start_ns, end_ns - epochs[-1]) * 1e-9
                          if epochs and start_ns is not None and end_ns is not None else None)
        issues = {
            'window_unverified': not window_verified,
            'too_few_outputs': expected < 2,
            'missing_output_at_window_boundary': boundary_gap_s is None or boundary_gap_s > max_output_gap_s,
            'output_gaps': sum(gap > max_output_gap_s for gap in intervals),
            'missing_endpoint_epochs': missing,
            'missing_estimator_lineage_epochs': incomplete,
            ('missing_imu_publish_epochs' if start_stage == 'imu_publish' else 'missing_native_source_epochs'): expected - source_count,
            'invalid_source_intervals': invalid_interval,
            'multiple_sessions': len(sessions) > 1,
            'rejected_clock_events': self.rejected_clock_events,
            'invalid_trace_events': self.invalid_events,
            'conflicting_trace_events': self.conflicts,
        }
        at_or_above_limit = scores['source_to_endpoint']['at_or_above_limit']
        within_limit = at_or_above_limit == 0 if source_count else None
        eligible = not any(issues.values())
        return dict(
            start_stage=start_stage, endpoint=endpoint, endpoint_description=ENDPOINTS[endpoint], source_clock='same-host monotonic',
            strict_limit_ms=LIMIT_NS / 1_000_000., expected_output_epochs=expected,
            window_start_ns=start_ns, window_end_ns=end_ns,
            output_boundary_gap_s=boundary_gap_s,
            max_output_gap_s=max(intervals, default=None),
            source_coverage=source_count / expected if expected else 0.,
            source_transports=sorted(source_types), sessions=sorted(sessions),
            source_at_or_above_limit=at_or_above_limit,
            within_limit=within_limit, eligible=eligible, passed=bool(eligible and within_limit),
            **issues, **scores,
        )
