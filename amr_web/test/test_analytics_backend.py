"""Offline storage, REST and live transport tests using temporary databases."""

import asyncio
import csv
import io
import json
from pathlib import Path
import sqlite3
from concurrent.futures import ThreadPoolExecutor
from contextlib import asynccontextmanager
from tempfile import TemporaryDirectory
from threading import Barrier, Event as ThreadEvent
import time
import unittest
from unittest.mock import patch
from uuid import uuid4

from httpx import ASGITransport, AsyncClient

from amr_web.analytics.collector import PassiveCollector
from amr_web.analytics.contract import Event, NavigationContext, NSEC, ReceiveTime, Source
from amr_web.analytics.export import xlsx_available
from amr_web.analytics.live import LiveSubscriptions
from amr_web.analytics.recording import Recorder, RecordingConfig
from amr_web.analytics.storage import APPLICATION_ID, SCHEMA_VERSION, row_payload
from amr_web.state_bridge import StateBridge
from amr_web.web_server import create_app
from amr_web.websocket_manager import WebSocketManager

from test_analytics import AMCL, IDENTITY


WEB_ROOT = Path(__file__).resolve().parents[1]
FIXTURE = Path(__file__).parent / 'fixtures' / 'analytics_provenance_v1.jsonl'
NAV = NavigationContext('test-bridge', 'test-nav', 'test-map')
ROS_ORIGIN = 1_796_000_000 * NSEC + 7


def replay(collector, origin=ROS_ORIGIN, mono=None, fixture=FIXTURE, *, initial_tf=True):
    mono = time.monotonic_ns() if mono is None else mono
    shift = origin // NSEC

    def shift_stamps(value):
        if isinstance(value, dict):
            if set(value) == {'sec', 'nanosec'}:
                value['sec'] += shift
            else:
                for child in value.values():
                    shift_stamps(child)

    start = ReceiveTime(origin + 100 * NSEC, mono, 'fixture')
    if initial_tf:
        collector.odometry('odom', 'base_footprint', start.ros_ns, 0, 0, IDENTITY, 0, 0, 0, start, NAV)
        collector.map_odom('map', 'odom', start.ros_ns + 875_000_001, .21, -.12, IDENTITY, AMCL, start, NAV)
    with fixture.open() as file:
        for line in file:
            item = json.loads(line)
            offset = round(item['received'] * NSEC)
            arrival = ReceiveTime(origin + offset, mono + offset - 100 * NSEC, 'fixture')
            shift_stamps(item['payload'])
            getattr(collector, item['source'])(item['payload'], arrival, NAV)
    return start


def event(cursor):
    return Event('test_event', ReceiveTime(ROS_ORIGIN + cursor, time.monotonic_ns(), 'fixture'),
                 NAV, None, cursor=cursor)


def new_recorder(directory, *, collector=None, **settings):
    return Recorder(collector or PassiveCollector(), RecordingConfig(Path(directory), **settings))


class RecordingTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

    def launch(self, **settings):
        recorder = new_recorder(self.temp.name, **settings)
        self.addCleanup(recorder.shutdown)
        recorder.launch()
        self.assertTrue(recorder.wait_ready())
        return recorder

    def test_schema_wal_and_live_only_until_start(self):
        recorder = self.launch()
        replay(recorder.collector)
        self.assertEqual(recorder.store.recordings()['items'], [])
        self.assertTrue(recorder.collector.samples(Source.PALLET))
        db = sqlite3.connect(recorder.store.path)
        self.addCleanup(db.close)
        self.assertEqual(db.execute('PRAGMA user_version').fetchone()[0], SCHEMA_VERSION)
        self.assertEqual(db.execute('PRAGMA application_id').fetchone()[0], APPLICATION_ID)
        self.assertEqual(db.execute('PRAGMA journal_mode').fetchone()[0], 'wal')
        self.assertEqual(db.execute('SELECT COUNT(*) FROM samples').fetchone()[0], 0)

    def test_concurrent_start_stop_idempotent_and_flush(self):
        recorder = self.launch()
        barrier = Barrier(2, timeout=3)

        def start():
            barrier.wait()
            return recorder.start()

        with ThreadPoolExecutor(2) as pool:
            first, second = pool.submit(start), pool.submit(start)
            recording_id = first.result()['id']
            self.assertEqual(second.result()['id'], recording_id)
        for index in range(1, 10):
            recorder.accept(event(index))
        result = recorder.stop(recording_id)
        self.assertEqual((result['status'], result['event_count']), ('complete', 9))
        self.assertEqual(recorder.stop(recording_id), result)
        self.assertEqual(len(recorder.store.recordings()['items']), 1)

    def test_start_key_survives_restart_and_stop_is_targeted(self):
        key = str(uuid4())
        rec1 = self.launch()
        first = rec1.start(key)['id']
        rec1.stop(first)
        rec1.shutdown()
        rec2 = self.launch()
        self.assertEqual(rec2.start(key)['id'], first)
        second = rec2.start()['id']
        self.assertNotEqual(first, second)
        self.assertEqual(rec2.stop(first)['status'], 'complete')
        self.assertEqual(rec2.status()['current']['id'], second)

    def test_round_trip_fixture_nanoseconds_epoch_and_correction(self):
        recorder = self.launch()
        collector = recorder.collector
        recording_id = recorder.start()['id']
        start = replay(collector)
        with FIXTURE.open() as source:
            outcome = json.loads(list(source)[-1])['payload']['analytics']
        timeout = outcome['correction'] | {
            'attempt_id': '2', 'request_stamp': {'sec': ROS_ORIGIN // NSEC + 101, 'nanosec': 111},
            'ack_stamp': None, 'state': 'timeout', 'reason': 'amcl_ack_timeout',
            'outcome_stamp': {'sec': ROS_ORIGIN // NSEC + 106, 'nanosec': 123},
        }
        collector.aruco_status({'analytics': outcome | {'correction': timeout}},
                               ReceiveTime(start.ros_ns + 7 * NSEC, start.monotonic_ns + 7 * NSEC, 'fixture'), NAV)
        result = recorder.stop(recording_id)
        self.assertEqual(result['status'], 'complete')
        expected = sorted((row_payload(row) for source in Source for row in collector.samples(source)),
                          key=lambda row: row['cursor'])
        samples = recorder.store.rows(recording_id, 'samples')['items']
        self.assertEqual(samples, expected)
        self.assertEqual(int(samples[0]['source_stamp_ns']), start.ros_ns + 875_000_001)
        self.assertEqual(samples[0]['baseline']['x_m'], .21)
        self.assertEqual(samples[0]['baseline']['y_m'], -.12)
        invalid = next(row for row in samples if row['validity'] == 'invalid')
        self.assertIsNone(invalid['values'])
        self.assertTrue(invalid['reason'])
        self.assertTrue(any(row['target_revision'] == 1 for row in samples))
        epochs = recorder.store.epochs(recording_id)['items']
        self.assertEqual(epochs[0]['baseline'], samples[0]['baseline'])
        events = recorder.store.rows(recording_id, 'events')['items']
        self.assertEqual(events, list(map(row_payload, collector.events())))
        self.assertEqual([row['kind'] for row in events if row['correction_attempt_id']],
                         ['aruco_anchor_sent', 'aruco_amcl_ack', 'aruco_anchor_sent', 'aruco_amcl_ack_timeout'])
        self.assertEqual(events[-1]['request_stamp_ns'], str((ROS_ORIGIN // NSEC + 101) * NSEC + 111))

    def test_recording_started_mid_epoch_retains_original_baseline(self):
        recorder = self.launch()
        collector = recorder.collector
        arrival = ReceiveTime(ROS_ORIGIN + 99 * NSEC, time.monotonic_ns(), 'fixture')
        collector.odometry('odom', 'base_footprint', arrival.ros_ns, 0, 0, IDENTITY, 0, 0, 0, arrival, NAV)
        original = collector.map_odom('map', 'odom', arrival.ros_ns + 900_000_000, .42, -.24,
                                      IDENTITY, AMCL, arrival, NAV)
        recording_id = recorder.start()['id']
        replay(collector, initial_tf=False)
        self.assertEqual(recorder.stop(recording_id)['status'], 'complete')
        epoch = recorder.store.epochs(recording_id)['items'][0]
        self.assertEqual(epoch['baseline'], row_payload(original)['baseline'])
        self.assertFalse(any(row['kind'] == 'localization_epoch_started' for row in
                             recorder.store.rows(recording_id, 'events')['items']))

    def test_writer_overflow_stops_new_admission_and_drains_accepted_rows(self):
        recorder = self.launch(batch_size=1, queue_capacity=2)
        entered, release = ThreadEvent(), ThreadEvent()
        self.addCleanup(release.set)
        original = recorder.store.append

        def slow(db, recording_id, rows):
            entered.set()
            if not release.wait(3):
                raise RuntimeError('test writer blocked')
            return original(db, recording_id, rows)

        with patch.object(recorder.store, 'append', side_effect=slow):
            recording_id = recorder.start()['id']
            recorder.accept(event(1))
            self.assertTrue(entered.wait(2))
            for index in range(2, 6):
                recorder.accept(event(index))
            self.assertEqual(recorder.status()['queue_peak'], 2)
            release.set()
            result = recorder.stop(recording_id)
        self.assertEqual((result['status'], result['reason']), ('partial', 'queue_overflow'))
        self.assertEqual((result['event_count'], result['dropped_count']), (3, 1))

    def test_disk_full_and_other_write_failure_do_not_break_live_collector(self):
        recorder = self.launch()
        for message, reason in [('database or disk is full', 'sqlite_full'), ('write I/O failure', 'storage_write_failed')]:
            with self.subTest(reason=reason), patch.object(recorder.store, 'append', side_effect=sqlite3.OperationalError(message)):
                recording_id = recorder.start()['id']
                recorder.accept(event(1))
                result = recorder.stop(recording_id)
                self.assertEqual((result['status'], result['reason'], result['dropped_count']), ('failed', reason, 1))
                self.assertEqual(recorder.store.recording(recording_id)['status'], 'failed')
        replay(recorder.collector)
        self.assertTrue(recorder.collector.samples(Source.MAP_ODOM))

    def test_restart_marks_unclosed_recording_interrupted_and_keeps_committed_rows(self):
        crashed = new_recorder(self.temp.name)
        entry = {'id': str(uuid4()), 'stream_id': 'previous', 'start_key': None,
                 'started_wall_ns': ROS_ORIGIN, 'started_monotonic_ns': 10,
                 'max_duration_s': 10, 'quota_bytes': 1000000}
        db = crashed.store.open_writer()
        try:
            crashed.store.start(db, entry)
            crashed.store.append(db, entry['id'], [event(1)])
        finally:
            db.close()
        restarted = self.launch()
        old = restarted.store.recording(entry['id'])
        self.assertEqual((old['status'], old['reason'], old['event_count']), ('interrupted', 'bridge_restarted', 1))
        self.assertIsNone(old['ended_monotonic_ns'])
        self.assertNotEqual(restarted.start()['id'], entry['id'])

    def test_concurrent_backend_cannot_interrupt_a_live_writer(self):
        first = self.launch()
        recording_id = first.start()['id']
        second = new_recorder(self.temp.name)
        self.addCleanup(second.shutdown)
        with self.assertLogs('amr_web.analytics.recording', level='ERROR'):
            second.launch()
            self.assertFalse(second.wait_ready())
        self.assertEqual(first.store.recording(recording_id)['status'], 'recording')
        first.accept(event(1))
        first.shutdown()
        self.assertEqual((first.store.recording(recording_id)['status'],
                          first.store.recording(recording_id)['event_count']), ('interrupted', 1))

    def test_storage_quota_refuses_start_without_overwriting_other_files(self):
        history = Path(self.temp.name) / 'amr_history.db'
        history.write_bytes(b'history fixture')
        recorder = self.launch(quota_bytes=4096)
        refused = recorder.start()
        self.assertEqual((refused['status'], refused['reason']), ('failed', 'storage_quota'))
        self.assertEqual(history.read_bytes(), b'history fixture')

    def test_stop_timeout_reports_stopping_and_preserves_admitted_data(self):
        recorder = self.launch(batch_size=1, wait_s=.2)
        entered, release = ThreadEvent(), ThreadEvent()
        self.addCleanup(release.set)
        append = recorder.store.append

        def slow(db, recording_id, rows):
            entered.set()
            if not release.wait(3):
                raise RuntimeError('test writer blocked')
            return append(db, recording_id, rows)

        with patch.object(recorder.store, 'append', side_effect=slow):
            recording_id = recorder.start()['id']
            recorder.accept(event(1))
            self.assertTrue(entered.wait(2))
            recorder.accept(event(2))
            self.assertEqual(recorder.stop(recording_id)['status'], 'stopping')
            recorder.accept(event(3))
            self.assertEqual(recorder.start()['id'], recording_id)
            release.set()
            result = recorder.stop(recording_id)
        self.assertEqual((result['status'], result['event_count']), ('complete', 2))

    def test_duration_limit_ends_recording_even_when_input_is_idle(self):
        recorder = self.launch(max_duration_s=1)
        recording_id = recorder.start()['id']
        with recorder._condition:
            self.assertTrue(recorder._condition.wait_for(lambda: recorder._current is None, timeout=3))
        result = recorder.store.recording(recording_id)
        self.assertEqual((result['status'], result['reason']), ('complete', 'duration_limit'))


@asynccontextmanager
async def websocket(app):
    """Exercise the real ASGI route without opening a listening socket."""
    incoming, outgoing = asyncio.Queue(), asyncio.Queue()
    scope = {'type': 'websocket', 'asgi': {'version': '3.0'}, 'scheme': 'ws', 'path': '/ws',
             'raw_path': b'/ws', 'root_path': '', 'headers': [], 'query_string': b'',
             'client': ('127.0.0.1', 42000), 'server': ('test', 80), 'subprotocols': []}

    class Client:
        async def send_json(self, data):
            await incoming.put({'type': 'websocket.receive', 'text': json.dumps(data)})

        async def receive_json(self):
            return json.loads((await asyncio.wait_for(outgoing.get(), 2))['text'])

    await incoming.put({'type': 'websocket.connect'})
    task = asyncio.create_task(app(scope, incoming.get, outgoing.put))
    try:
        accepted = await asyncio.wait_for(outgoing.get(), 2)
        if accepted['type'] != 'websocket.accept':
            raise AssertionError(accepted)
        yield Client()
    finally:
        await incoming.put({'type': 'websocket.disconnect', 'code': 1000})
        await asyncio.wait_for(task, 2)


class ApiTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.recorder = new_recorder(temp.name)
        with patch('amr_web.web_server.get_package_share_directory', return_value=str(WEB_ROOT)):
            self.app = create_app(StateBridge(), WebSocketManager(), analytics=self.recorder)
        lifespan = self.app.router.lifespan_context(self.app)
        await lifespan.__aenter__()
        self.addAsyncCleanup(lifespan.__aexit__, None, None, None)
        self.client = AsyncClient(transport=ASGITransport(app=self.app), base_url='http://test')
        self.addAsyncCleanup(self.client.aclose)
        self.assertTrue(await asyncio.to_thread(self.recorder.wait_ready))
        self.prefix = '/api/analytics'

    async def record(self):
        recording = (await self.client.post(self.prefix + '/recordings/start')).json()
        location = self.prefix + '/recordings/' + recording['id']
        replay(self.recorder.collector)
        (await self.client.post(location + '/stop')).raise_for_status()
        return location

    async def test_rest_pagination_range_history_and_live(self):
        history_before = (await self.client.get('/api/history/events')).json()
        location = await self.record()
        samples = (await self.client.get(location + '/samples', params={'limit': 1})).json()
        second = (await self.client.get(location + '/samples', params={'after': samples['next_after'], 'limit': 1})).json()
        self.assertNotEqual(samples['items'][0]['cursor'], second['items'][0]['cursor'])
        stamp = second['items'][0]['received']['monotonic_ns']
        matches = (await self.client.get(location + '/samples', params={'start_ns': stamp, 'end_ns': stamp})).json()
        self.assertIn(second['items'][0], matches['items'])
        for params in ({'limit': 1001}, {'start_ns': '1e3'}, {'start_ns': '2', 'end_ns': '1'}, {'source': 'other'}):
            self.assertEqual((await self.client.get(location + '/samples', params=params)).status_code, 422)
        self.assertEqual((await self.client.get(location + '/events', params={'kind': 'aruco_amcl_ack'})).json()['items'][0]['kind'],
                         'aruco_amcl_ack')
        self.assertTrue((await self.client.get(location + '/epochs')).json()['items'])
        self.assertEqual((await self.client.get('/api/history/events')).json(), history_before)
        live = (await self.client.get(self.prefix + '/live', params={'limit': 2})).json()
        self.assertEqual(len(live['items']), 2)
        reset = (await self.client.get(self.prefix + '/live', params={'after': 100, 'stream_id': 'a' * 32})).json()
        self.assertEqual(reset['gap']['reason'], 'stream_reset')

    async def test_csv_and_xlsx_snapshot_round_trip(self):
        location = await self.record()
        samples = (await self.client.get(location + '/samples')).json()['items']
        response = await self.client.get(location + '/export.csv')
        response.raise_for_status()
        rows = list(csv.DictReader(io.StringIO(response.text)))
        self.assertEqual(rows[0]['record_type'], 'recording')
        self.assertEqual(rows[1]['record_type'], 'units')
        self.assertEqual([json.loads(row['payload_json']) for row in rows if row['record_type'] == 'sample'], samples)
        self.assertEqual((await self.client.get(location + '/export.csv?max_rows=1')).status_code, 413)
        if xlsx_available():
            from openpyxl import load_workbook
            response = await self.client.get(location + '/export.xlsx')
            response.raise_for_status()
            with io.BytesIO(response.content) as file:
                book = load_workbook(file, read_only=True)
                try:
                    for source in Source:
                        rows = iter(book[source.value].values)
                        header = next(rows)
                        self.assertEqual([json.loads(row[header.index('payload_json')]) for row in rows],
                                         [row for row in samples if row['source'] == source.value])
                finally:
                    book.close()
            self.assertEqual((await self.client.get(location + '/export.xlsx?max_rows=1')).status_code, 413)
        else:
            self.assertEqual((await self.client.get(location + '/export.xlsx')).status_code, 503)

    async def test_existing_websocket_subscription_disconnect_and_reconnect(self):
        started = (await self.client.post(self.prefix + '/recordings/start')).json()
        async with websocket(self.app) as subscriber, websocket(self.app) as normal:
            self.assertEqual((await subscriber.receive_json())['type'], 'system_status')
            self.assertEqual((await normal.receive_json())['type'], 'system_status')
            await subscriber.send_json({'type': 'analytics.subscribe'})
            batch = await subscriber.receive_json()
            self.assertEqual(batch['type'], 'analytics.batch')
            self.assertEqual(batch['recording']['current']['id'], started['id'])
            await normal.send_json({'command': 'unknown_test_command', 'request_id': 'unchanged'})
            self.assertEqual((await normal.receive_json())['type'], 'command_response')
        replay(self.recorder.collector)
        async with websocket(self.app) as reconnected:
            await reconnected.receive_json()
            await reconnected.send_json({'type': 'analytics.subscribe', 'after': batch['next_cursor'], 'stream_id': batch['stream_id']})
            resumed = await reconnected.receive_json()
            self.assertGreater(resumed['next_cursor'], batch['next_cursor'])
            await reconnected.send_json({'type': 'analytics.unsubscribe'})
            await reconnected.send_json({'command': 'unknown_test_command', 'request_id': 'after-unsubscribe'})
            self.assertEqual((await reconnected.receive_json())['type'], 'command_response')
        stopped = (await self.client.post(self.prefix + '/recordings/' + started['id'] + '/stop')).json()
        self.assertEqual(stopped['status'], 'complete')
        self.assertGreater(stopped['sample_count'], 0)

    async def test_operational_command_keeps_priority_over_analytics_type(self):
        async with websocket(self.app) as client:
            await client.receive_json()
            await client.send_json({'command': 'emergency_stop', 'request_id': 'scope',
                                    'type': 'analytics.subscribe'})
            response = await client.receive_json()
            self.assertEqual((response['type'], response['command'], response['request_id']),
                             ('command_response', 'emergency_stop', 'scope'))
            self.assertEqual(response['message'], 'Bridge node not available')

    async def test_concurrent_rest_starts_and_live_status_sync_on_existing_connections(self):
        endpoint = self.prefix + '/recordings/start'
        key = str(uuid4())
        async with websocket(self.app) as first, websocket(self.app) as second:
            for socket in (first, second):
                await socket.receive_json()
                await socket.send_json({'type': 'analytics.subscribe'})
                self.assertIsNone((await socket.receive_json())['recording']['current'])
            start, retry = await asyncio.gather(self.client.post(endpoint, headers={'Idempotency-Key': key}),
                                               self.client.post(endpoint, headers={'Idempotency-Key': key}))
            recording_id = start.json()['id']
            self.assertEqual(retry.json()['id'], recording_id)
            for socket in (first, second):
                self.assertEqual((await socket.receive_json())['recording']['current']['id'], recording_id)
            endpoint = f'{self.prefix}/recordings/{recording_id}/stop'
            self.assertEqual((await self.client.post(endpoint)).json()['status'], 'complete')
            for socket in (first, second):
                status = (await socket.receive_json())['recording']
                self.assertIsNone(status['current'])
                self.assertEqual(status['last']['status'], 'complete')


class BackpressureTests(unittest.IsolatedAsyncioTestCase):
    async def test_operational_priority_and_cursor_gap_after_live_eviction(self):
        manager = WebSocketManager()
        started = asyncio.Event()
        messages = asyncio.Queue()
        collector = PassiveCollector(capacity=2)
        slow = True

        class Socket:
            async def send_text(self, text):
                if text == 'operation':
                    await messages.put(text)
                elif slow:
                    started.set()
                    await asyncio.Future()
                else:
                    await messages.put(json.loads(text))

        class StubRecorder:
            def __init__(self):
                self.collector = collector

            def recording_status(self):
                return {'current': None, 'last': None}

        socket = Socket()
        manager.add(socket)
        hub = LiveSubscriptions(StubRecorder(), manager, interval=0.005)
        self.addAsyncCleanup(hub.shutdown)
        hub.handle(socket, {'type': 'analytics.subscribe', 'after': 0, 'stream_id': collector.stream_id})
        await asyncio.wait_for(started.wait(), 1)
        self.assertTrue(await asyncio.wait_for(manager.send(socket, 'operation'), 0.1))
        self.assertEqual(await messages.get(), 'operation')
        for index in range(10):
            collector.pallet_status({'state': 'ALIGNING', 'err': {'lat_cm': index}},
                                    ReceiveTime(ROS_ORIGIN + index, index, 'fixture'), NAV)
        slow = False
        batch = await asyncio.wait_for(messages.get(), 1)
        self.assertEqual(batch['gap']['reason'], 'cursor_evicted')
        self.assertEqual(len(batch['items']), 2)
        hub.unsubscribe(socket)
        self.assertEqual(len(hub._tasks), 0)
