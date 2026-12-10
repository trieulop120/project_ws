"""Single recording lifecycle and bounded asynchronous writer."""

from collections import deque
from dataclasses import dataclass
import fcntl
import logging
import os
from pathlib import Path
import sqlite3
from threading import Condition, Thread
import time
from uuid import uuid4

from .contract import NSEC
from .storage import AnalyticsStore, SCHEMA_VERSION, StorageQuota, wire_dict


log = logging.getLogger(__name__)


@dataclass(frozen=True)
class RecordingConfig:
    directory: Path
    max_duration_s: int = 4 * 3600
    quota_bytes: int = 512 * 1024 * 1024
    queue_capacity: int = 4096
    batch_size: int = 128
    flush_interval_s: float = 0.5
    wait_s: float = 5.0

    @classmethod
    def from_env(cls):
        directory = os.environ.get('AMR_ANALYTICS_DIR') or os.environ.get('AMR_LOG_DIR') or '~/amr_logs'

        def positive_int(name, default):
            try:
                value = int(os.environ.get(name, default))
                if 0 < value <= 2**63 - 1:
                    return value
            except ValueError:
                pass
            log.warning('Invalid %s; using %s', name, default)
            return default

        return cls(Path(directory).expanduser(),
                   max_duration_s=positive_int('AMR_ANALYTICS_MAX_DURATION_S', 4 * 3600),
                   quota_bytes=positive_int('AMR_ANALYTICS_QUOTA_BYTES', 512 * 1024 * 1024))


class Recorder:
    def __init__(self, collector, config):
        self.collector = collector
        self.config = config
        self.store = AnalyticsStore(config.directory / 'amr_analytics.db', config.quota_bytes)
        self._condition = Condition()
        self._queue = deque()
        self._peak_queue = 0
        self._in_flight = 0
        self._current = None
        self._stop_on_start = None
        self._last = None
        self._thread = None
        self._closing = False
        self._ready = False
        self._init_done = False
        self._error = None
        collector.attach_sink(self.accept)

    def launch(self):
        with self._condition:
            if self._thread is None and not self._closing:
                self._thread = Thread(target=self._run, name='amr-analytics-writer', daemon=True)
                self._thread.start()

    def wait_ready(self):
        with self._condition:
            self._condition.wait_for(lambda: self._init_done, timeout=self.config.wait_s)
            return self._ready

    def shutdown(self):
        with self.collector.ingestion_fence(), self._condition:
            self._closing = True
            if self._current and self._current['status'] == 'recording':
                self._stop_locked('bridge_shutdown')
            self._condition.notify_all()
            thread = self._thread
        if thread is not None:
            thread.join(timeout=self.config.wait_s)
        return thread is None or not thread.is_alive()

    @staticmethod
    def _public(entry):
        if entry is None:
            return None
        return wire_dict({key: value for key, value in entry.items() if key != 'start_key'})

    def status(self):
        with self._condition:
            return {
                'storage': 'ready' if self._ready and not self._closing else
                           ('initializing' if not self._init_done and not self._closing else 'unavailable'),
                'storage_error': self._error, 'schema_version': SCHEMA_VERSION,
                'current': self._public(self._current), 'last': self._public(self._last),
                'queue_depth': len(self._queue), 'in_flight': self._in_flight,
                'queue_peak': self._peak_queue, 'queue_capacity': self.config.queue_capacity,
                'max_duration_s': self.config.max_duration_s, 'quota_bytes': self.config.quota_bytes,
            }

    def recording_status(self):
        with self._condition:
            return {'current': self._public(self._current), 'last': self._public(self._last)}

    def start(self, start_key=None):
        with self._condition:
            if self._closing or not self._ready:
                return None
            if self._current is None:
                self._error = None
                self._peak_queue = 0
                self._current = {
                    'id': str(uuid4()), 'stream_id': self.collector.stream_id, 'start_key': start_key,
                    'status': 'starting', 'reason': None, 'durable': False,
                    'started_wall_ns': time.time_ns(), 'started_monotonic_ns': time.monotonic_ns(),
                    'ended_wall_ns': None, 'ended_monotonic_ns': None,
                    'sample_count': 0, 'event_count': 0, 'dropped_count': 0,
                    'max_duration_s': self.config.max_duration_s, 'quota_bytes': self.config.quota_bytes,
                }
                self._condition.notify()
            entry = self._current
            self._condition.wait_for(lambda: entry['status'] != 'starting', timeout=self.config.wait_s)
            return self._public(entry)

    def stop(self, recording_id):
        with self.collector.ingestion_fence(), self._condition:
            entry = self._current
            if entry and entry['id'] == recording_id:
                if entry['status'] == 'starting':
                    self._stop_on_start = recording_id
                elif entry['status'] == 'recording':
                    self._stop_locked('operator_stop')
            elif self._last and self._last['id'] == recording_id:
                return self._public(self._last)
            else:
                entry = None
        if entry is not None:
            with self._condition:
                self._condition.wait_for(lambda: self._current is not entry, timeout=self.config.wait_s)
                return self._public(entry)
        return self.store.recording(recording_id)

    def accept(self, row):
        """Collector callback. Scheduling only, with no serialization or disk I/O."""
        with self._condition:
            entry = self._current
            if entry is None or entry['status'] != 'recording':
                return
            if time.monotonic_ns() >= self._deadline(entry):
                self._stop_locked('duration_limit')
                return
            if len(self._queue) >= self.config.queue_capacity:
                entry['dropped_count'] += 1
                self._stop_locked('queue_overflow')
                return
            self._queue.append(row)
            self._peak_queue = max(self._peak_queue, len(self._queue))
            self._condition.notify()

    @staticmethod
    def _deadline(entry):
        return entry['started_monotonic_ns'] + entry['max_duration_s'] * NSEC

    def _stop_locked(self, reason):
        entry = self._current
        entry.update(status='stopping', reason=reason, ended_wall_ns=time.time_ns(),
                     ended_monotonic_ns=time.monotonic_ns())
        self._condition.notify_all()

    def _run(self):
        try:
            self.config.directory.mkdir(parents=True, exist_ok=True)
            # Avoid a second bridge falsely recovering a still-active writer.
            with self.store.path.with_suffix('.writer.lock').open('a') as lockfile:
                fcntl.flock(lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
                db = self.store.open_writer()
                try:
                    last = self.store.last_recording(db)
                    with self._condition:
                        self._last = dict(last, durable=True) if last else None
                        self._ready = self._init_done = True
                        self._condition.notify_all()
                    self._write_loop(db)
                finally:
                    db.close()
        except Exception:
            log.exception('Analytics writer unavailable')
            with self._condition:
                self._error = 'writer_unavailable'
                if self._current is not None:
                    self._current['dropped_count'] += len(self._queue) + self._in_flight
                    entry = self._current
                    entry.update(status='interrupted' if entry['durable'] else 'failed', reason=self._error,
                                 ended_wall_ns=time.time_ns(), ended_monotonic_ns=time.monotonic_ns(),
                                 durable=False)
                    self._last, self._current = entry, None
                    self._queue.clear()
                    self._in_flight = 0
        finally:
            with self._condition:
                self._init_done = True
                self._ready = False
                self._condition.notify_all()

    def _write_loop(self, db):
        flush_at = time.monotonic() + self.config.flush_interval_s
        while True:
            rows = []
            with self._condition:
                entry = self._current
                if entry is None:
                    if self._closing:
                        return
                    self._condition.wait()
                    continue
                now = time.monotonic_ns()
                if entry['status'] == 'recording' and now >= self._deadline(entry):
                    self._stop_locked('duration_limit')
                status = entry['status']
                if status == 'recording' and (len(self._queue) < self.config.batch_size and
                                              (not self._queue or time.monotonic() < flush_at)):
                    wait = min((self._deadline(entry) - now) / NSEC, 3600.0)
                    if self._queue:
                        wait = min(wait, max(0.0, flush_at - time.monotonic()))
                    self._condition.wait(timeout=wait)
                    continue
                if status != 'starting':
                    rows = [self._queue.popleft() for _ in range(min(len(self._queue), self.config.batch_size))]
                    self._in_flight = len(rows)
            try:
                if status == 'starting':
                    self._start_entry(db, entry)
                    flush_at = time.monotonic() + self.config.flush_interval_s
                elif rows:
                    samples, events = self.store.append(db, entry['id'], rows)
                    with self._condition:
                        entry['sample_count'] += samples
                        entry['event_count'] += events
                        self._in_flight = 0
                        self._condition.notify_all()
                    flush_at = time.monotonic() + self.config.flush_interval_s
                else:
                    terminal = {'bridge_shutdown': 'interrupted', 'queue_overflow': 'partial'}.get(
                        entry['reason'], 'complete')
                    self._finish_entry(db, entry, terminal)
            except (sqlite3.Error, OSError, StorageQuota, ValueError) as error:
                self._write_failed(db, entry, error)

    def _start_entry(self, db, entry):
        existing = self.store.by_start_key(db, entry['start_key'])
        if existing is not None:
            with self._condition:
                entry.update(existing, durable=True)
                self._current = None
                self._condition.notify_all()
            return
        self.store.start(db, entry)
        with self._condition:
            entry.update(status='recording', durable=True)
            if self._closing:
                self._stop_locked('bridge_shutdown')
            elif self._stop_on_start == entry['id']:
                self._stop_locked('operator_stop')
            self._stop_on_start = None
            self._condition.notify_all()

    def _finish_entry(self, db, entry, terminal):
        # Keep reads at 'stopping' until the durable final state is committed.
        final = dict(entry, status=terminal)
        if final['durable']:
            self.store.finish(db, final)
        self._publish_final(entry, final)

    def _publish_final(self, entry, final):
        with self._condition:
            entry.update(final)
            self._last, self._current = entry, None
            self._condition.notify_all()

    def _write_failed(self, db, entry, error):
        if isinstance(error, StorageQuota):
            reason = 'storage_quota'
        elif (getattr(error, 'sqlite_errorname', None) == 'SQLITE_FULL'
              or 'database or disk is full' in str(error).lower()):
            reason = 'sqlite_full'
        else:
            reason = 'storage_write_failed'
        log.warning('Analytics recording %s: %s (%s)', entry['id'], reason, error)
        with self._condition:
            self._error = reason
            entry['dropped_count'] += self._in_flight + len(self._queue)
            self._in_flight = 0
            self._queue.clear()
            if entry['ended_monotonic_ns'] is None:
                self._stop_locked(reason)
            entry['reason'] = reason
        terminal = 'partial' if entry['sample_count'] or entry['event_count'] else 'failed'
        try:
            self._finish_entry(db, entry, terminal)
        except (sqlite3.Error, OSError):
            log.exception('Analytics could not persist the recording outcome')
            self._publish_final(entry, dict(entry, status=terminal, durable=False))
