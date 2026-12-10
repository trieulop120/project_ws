"""Repeat the Phase 2 fixture in a temporary database without a ROS runtime."""

import argparse
from copy import deepcopy
import json
from pathlib import Path
import resource
from tempfile import TemporaryDirectory
import time

from amr_web.analytics.collector import PassiveCollector
from amr_web.analytics.contract import NSEC, NavigationContext, ReceiveTime, resolve_owner
from amr_web.analytics.live import live_page
from amr_web.analytics.recording import Recorder, RecordingConfig


def p95(values):
    ordered = sorted(values)
    return round(ordered[int(0.95 * (len(ordered) - 1))] / 1e6, 3) if ordered else None


def shift_stamps(value, seconds):
    if isinstance(value, dict):
        if set(value) == {'sec', 'nanosec'}:
            value['sec'] += seconds
        else:
            for child in value.values():
                shift_stamps(child, seconds)


def benchmark(cycles, pace_hz=None):
    path = Path(__file__).parent / 'fixtures' / 'analytics_provenance_v1.jsonl'
    with path.open() as stream:
        fixture = [json.loads(line) for line in stream]
    collector = PassiveCollector()
    nav = NavigationContext('benchmark', 'replay', 'fixture-map')
    owner = resolve_owner([('amcl', 'benchmark-amcl')])
    quat = (0.0, 0.0, 0.0, 1.0)
    commit_delays, ingest_calls, live_calls = [], [], []
    with TemporaryDirectory() as directory:
        recorder = Recorder(collector, RecordingConfig(Path(directory)))
        append = recorder.store.append

        def timed_append(db, recording_id, rows):
            counts = append(db, recording_id, rows)
            committed = time.monotonic_ns()
            commit_delays.extend(committed - row.received.monotonic_ns for row in rows)
            return counts

        recorder.store.append = timed_append
        recorder.launch()
        if not recorder.wait_ready():
            raise RuntimeError(recorder.status())
        try:
            recording = recorder.start()
            rss_before = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
            cpu, wall = time.process_time(), time.perf_counter()
            for cycle in range(cycles):
                if pace_hz:
                    time.sleep(max(0.0, wall + cycle / pace_hz - time.perf_counter()))
                shift = 1_796_000_000 + cycle
                arrival = ReceiveTime((shift + 100) * NSEC + 7, time.monotonic_ns(), 'fixture')
                started = time.perf_counter_ns()
                collector.odometry('odom', 'base_footprint', arrival.ros_ns, 0, 0, quat, 0, 0, 0, arrival, nav)
                collector.map_odom('map', 'odom', arrival.ros_ns + 875_000_001, .21 + .001 * cycle,
                                   -.12, quat, owner, arrival, nav)
                ingest_calls.append(time.perf_counter_ns() - started)
                for item in fixture:
                    payload = deepcopy(item['payload'])
                    shift_stamps(payload, shift)
                    if item['source'] == 'pallet_status':
                        payload['operation_id'] = cycle + 1
                    else:
                        payload['analytics']['producer_session_id'] = f'benchmark-aruco-{cycle}'
                    arrival = ReceiveTime(shift * NSEC + round(item['received'] * NSEC) + 7,
                                          time.monotonic_ns(), 'fixture')
                    started = time.perf_counter_ns()
                    getattr(collector, item['source'])(payload, arrival, nav)
                    ingest_calls.append(time.perf_counter_ns() - started)
            stopping = time.perf_counter_ns()
            final = recorder.stop(recording['id'])
            flush_ms = (time.perf_counter_ns() - stopping) / 1e6
            record_wall = time.perf_counter() - wall
            record_cpu = time.process_time() - cpu
            for _ in range(30):
                started = time.perf_counter_ns()
                page = live_page(collector)
                json.dumps(page, separators=(',', ':'), allow_nan=False)
                live_calls.append(time.perf_counter_ns() - started)
            rss_peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
            storage_bytes = recorder.store._disk_bytes()
        finally:
            recorder.shutdown()
    return {
        'fixture_cycles': cycles, 'input_calls': len(ingest_calls), 'recording_status': final['status'],
        'recorded_samples': final['sample_count'], 'recorded_events': final['event_count'],
        'dropped': final['dropped_count'], 'queue_peak': recorder.status()['queue_peak'],
        'paced_fixture_cycles_hz': pace_hz,
        'record_wall_s': round(record_wall, 3), 'record_cpu_s': round(record_cpu, 3),
        'cpu_core_pct': round(100 * record_cpu / record_wall, 1), 'rss_peak_kib': rss_peak,
        'rss_peak_increase_kib': rss_peak - rss_before, 'db_plus_wal_bytes': storage_bytes,
        'ingest_p95_ms': p95(ingest_calls), 'receive_to_commit_p95_ms': p95(commit_delays),
        'stop_flush_ms': round(flush_ms, 3), 'live_64_serialize_p95_ms': p95(live_calls),
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cycles', type=int, default=200, choices=range(1, 1001), metavar='1..1000')
    parser.add_argument('--pace-hz', type=float, help='Fixture cycles per second; omit for burst replay')
    args = parser.parse_args()
    if args.pace_hz is not None and not 1 <= args.pace_hz <= 1000:
        parser.error('--pace-hz must be between 1 and 1000')
    print(json.dumps(benchmark(args.cycles, args.pace_hz), indent=2))
