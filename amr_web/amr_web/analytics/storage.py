"""Independent SQLite storage. Connections belong to the calling worker."""

from contextlib import closing, contextmanager
from dataclasses import asdict
from heapq import merge
import json
from pathlib import Path
import sqlite3
import time

from .contract import Event, Sample


SCHEMA_VERSION = 1
APPLICATION_ID = 0x414D5241  # AMRA
SCHEMA = """
CREATE TABLE recordings (
    id TEXT PRIMARY KEY,
    stream_id TEXT NOT NULL,
    start_key TEXT UNIQUE,
    status TEXT NOT NULL CHECK(status IN ('recording','complete','partial','interrupted','failed')),
    reason TEXT,
    started_wall_ns INTEGER NOT NULL,
    started_monotonic_ns INTEGER NOT NULL,
    ended_wall_ns INTEGER,
    ended_monotonic_ns INTEGER,
    sample_count INTEGER NOT NULL DEFAULT 0,
    event_count INTEGER NOT NULL DEFAULT 0,
    dropped_count INTEGER NOT NULL DEFAULT 0,
    max_duration_s INTEGER NOT NULL,
    quota_bytes INTEGER NOT NULL
);
CREATE TABLE localization_epochs (
    recording_id TEXT NOT NULL REFERENCES recordings(id),
    epoch_id TEXT NOT NULL,
    started_ros_ns INTEGER NOT NULL,
    started_monotonic_ns INTEGER NOT NULL,
    baseline_tf_stamp_ns INTEGER NOT NULL,
    ended_ros_ns INTEGER,
    ended_monotonic_ns INTEGER,
    end_reason TEXT,
    payload_json TEXT NOT NULL,
    PRIMARY KEY(recording_id, epoch_id)
);
CREATE TABLE samples (
    recording_id TEXT NOT NULL REFERENCES recordings(id),
    cursor INTEGER NOT NULL,
    source TEXT NOT NULL,
    operation_id INTEGER,
    epoch_id TEXT,
    source_stamp_ns INTEGER,
    ros_receive_ns INTEGER NOT NULL,
    monotonic_receive_ns INTEGER NOT NULL,
    clock_domain TEXT NOT NULL,
    payload_json TEXT NOT NULL,
    PRIMARY KEY(recording_id, cursor)
);
CREATE TABLE events (
    recording_id TEXT NOT NULL REFERENCES recordings(id),
    cursor INTEGER NOT NULL,
    kind TEXT NOT NULL,
    operation_id INTEGER,
    epoch_id TEXT,
    source_stamp_ns INTEGER,
    ros_receive_ns INTEGER NOT NULL,
    monotonic_receive_ns INTEGER NOT NULL,
    clock_domain TEXT NOT NULL,
    producer_session_id TEXT,
    correction_attempt_id TEXT,
    payload_json TEXT NOT NULL,
    PRIMARY KEY(recording_id, cursor)
);
CREATE INDEX recordings_start ON recordings(started_wall_ns);
CREATE INDEX epochs_by_time ON localization_epochs(recording_id, started_monotonic_ns);
CREATE INDEX samples_source ON samples(recording_id, source, cursor);
CREATE INDEX samples_operation ON samples(recording_id, operation_id, cursor);
CREATE INDEX samples_epoch ON samples(recording_id, epoch_id, cursor);
CREATE INDEX samples_time ON samples(recording_id, monotonic_receive_ns, cursor);
CREATE INDEX samples_stamp ON samples(recording_id, source_stamp_ns, cursor);
CREATE INDEX events_kind ON events(recording_id, kind, cursor);
CREATE INDEX events_operation ON events(recording_id, operation_id, cursor);
CREATE INDEX events_epoch ON events(recording_id, epoch_id, cursor);
CREATE INDEX events_time ON events(recording_id, monotonic_receive_ns, cursor);
CREATE INDEX events_stamp ON events(recording_id, source_stamp_ns, cursor);
CREATE INDEX events_attempt ON events(recording_id, producer_session_id, correction_attempt_id, cursor);
"""


class StorageQuota(Exception):
    pass


def wire_dict(data):
    """Encode integer nanoseconds as decimal text for JavaScript and Excel."""
    if isinstance(data, dict):
        return {key: str(value) if key.endswith('_ns') and type(value) is int else wire_dict(value)
                for key, value in data.items()}
    if isinstance(data, (tuple, list)):
        return [wire_dict(value) for value in data]
    return data


def row_payload(row):
    return wire_dict(asdict(row))


def _json(value):
    return json.dumps(value, allow_nan=False, ensure_ascii=False, separators=(',', ':'))


class AnalyticsStore:
    def __init__(self, path, quota_bytes):
        self.path = Path(path)
        self.quota_bytes = quota_bytes

    def open_writer(self):
        if self.path.is_symlink():
            raise OSError('Analytics database cannot be a symbolic link')
        connection = sqlite3.connect(self.path, timeout=1.0)
        try:
            connection.row_factory = sqlite3.Row
            version, = connection.execute('PRAGMA user_version').fetchone()
            application_id, = connection.execute('PRAGMA application_id').fetchone()
            if version == 0:
                if application_id or connection.execute('SELECT 1 FROM sqlite_schema LIMIT 1').fetchone():
                    raise sqlite3.DatabaseError('Existing database is not Analytics')
                connection.executescript(f'BEGIN;\n{SCHEMA}\nPRAGMA application_id={APPLICATION_ID};'
                                         f'\nPRAGMA user_version={SCHEMA_VERSION};\nCOMMIT;')
            elif version != SCHEMA_VERSION or application_id != APPLICATION_ID:
                raise sqlite3.DatabaseError(f'Unsupported Analytics schema version {version}')
            mode, = connection.execute('PRAGMA journal_mode=WAL').fetchone()
            if mode != 'wal':
                raise sqlite3.DatabaseError('Unable to enable Analytics WAL')
            connection.execute('PRAGMA synchronous=FULL')
            connection.execute('PRAGMA foreign_keys=ON')
            connection.execute('PRAGMA wal_autocheckpoint=256')
            page_size, = connection.execute('PRAGMA page_size').fetchone()
            connection.execute(f'PRAGMA max_page_count={max(1, self.quota_bytes // page_size)}')
            with connection:
                connection.execute("""UPDATE recordings SET status='interrupted', reason='bridge_restarted',
                    ended_wall_ns=? WHERE status='recording'""", (time.time_ns(),))
            return connection
        except BaseException:
            connection.close()
            raise

    def _reader(self):
        db = sqlite3.connect(self.path.resolve().as_uri() + '?mode=ro', uri=True, timeout=1.0)
        db.row_factory = sqlite3.Row
        return closing(db)

    def check_quota(self, connection):
        if self._disk_bytes() < self.quota_bytes:
            return
        # At the limit, try to reclaim the WAL without waiting for a reader.
        connection.execute('PRAGMA busy_timeout=0')
        try:
            connection.execute('PRAGMA wal_checkpoint(TRUNCATE)').fetchone()
        finally:
            connection.execute('PRAGMA busy_timeout=1000')
        if self._disk_bytes() >= self.quota_bytes:
            raise StorageQuota('storage_quota')

    def _disk_bytes(self):
        total = 0
        for path in (self.path, self.path.with_name(self.path.name + '-wal')):
            try:
                total += path.stat().st_size
            except FileNotFoundError:
                pass
        return total

    def start(self, db, entry):
        self.check_quota(db)
        with db:
            db.execute("""INSERT INTO recordings
                (id, stream_id, start_key, status, started_wall_ns, started_monotonic_ns, max_duration_s, quota_bytes)
                VALUES (:id,:stream_id,:start_key,'recording',:started_wall_ns,:started_monotonic_ns,:max_duration_s,:quota_bytes)
                """, entry)

    def append(self, db, recording_id, rows):
        self.check_quota(db)
        samples, events = [], []
        epochs, endings = {}, []
        for row in rows:
            payload = row_payload(row)
            packed = _json(payload)
            rx = row.received
            epoch_id = row.localization_epoch_id
            if row.baseline and epoch_id not in epochs:
                origin = row.baseline.received
                epochs[epoch_id] = (recording_id, epoch_id, origin.ros_ns, origin.monotonic_ns,
                                    row.baseline.tf_stamp_ns, _json({'baseline': payload['baseline'],
                                                                  'navigation': payload['navigation']}))
            if isinstance(row, Sample):
                samples.append((recording_id, row.cursor, row.source.value, row.operation_id, epoch_id,
                                row.source_stamp_ns, rx.ros_ns, rx.monotonic_ns, rx.clock_domain, packed))
            elif isinstance(row, Event):
                events.append((recording_id, row.cursor, row.kind, row.operation_id, epoch_id,
                               row.source_stamp_ns, rx.ros_ns, rx.monotonic_ns, rx.clock_domain,
                               row.producer_session_id, row.correction_attempt_id, packed))
                if row.kind == 'localization_epoch_ended' and epoch_id:
                    endings.append((rx.ros_ns, rx.monotonic_ns, row.detail, recording_id, epoch_id))
        with db:
            db.executemany("""INSERT OR IGNORE INTO localization_epochs
                (recording_id,epoch_id,started_ros_ns,started_monotonic_ns,baseline_tf_stamp_ns,payload_json)
                VALUES (?,?,?,?,?,?)""", epochs.values())
            db.executemany('INSERT INTO samples VALUES (?,?,?,?,?,?,?,?,?,?)', samples)
            db.executemany('INSERT INTO events VALUES (?,?,?,?,?,?,?,?,?,?,?,?)', events)
            db.executemany("""UPDATE localization_epochs SET ended_ros_ns=?, ended_monotonic_ns=?, end_reason=?
                WHERE recording_id=? AND epoch_id=?""", endings)
            db.execute("UPDATE recordings SET sample_count=sample_count+?, event_count=event_count+? WHERE id=?",
                       (len(samples), len(events), recording_id))
        return len(samples), len(events)

    def finish(self, db, entry):
        with db:
            db.execute("""UPDATE recordings SET status=:status, reason=:reason,
                ended_wall_ns=:ended_wall_ns, ended_monotonic_ns=:ended_monotonic_ns,
                dropped_count=:dropped_count WHERE id=:id""", entry)

    def recording(self, recording_id):
        with self._reader() as db:
            row = db.execute('SELECT * FROM recordings WHERE id=?', (recording_id,)).fetchone()
        return self._recording_payload(row) if row else None

    @staticmethod
    def _recording_payload(row):
        result = dict(row)
        del result['start_key']
        result['durable'] = True
        return wire_dict(result)

    def last_recording(self, db):
        row = db.execute('SELECT * FROM recordings ORDER BY rowid DESC LIMIT 1').fetchone()
        return dict(row) if row else None

    def by_start_key(self, db, key):
        if key is None:
            return None
        row = db.execute('SELECT * FROM recordings WHERE start_key=?', (key,)).fetchone()
        return dict(row) if row else None

    def recordings(self, before=None, limit=100):
        with self._reader() as db:
            rows = db.execute('SELECT rowid AS ordinal, * FROM recordings WHERE rowid<? ORDER BY rowid DESC LIMIT ?',
                              (before if before is not None else 2**63 - 1, limit + 1)).fetchall()
        return {'items': [self._recording_payload(row) for row in rows[:limit]],
                'next_before': rows[limit - 1]['ordinal'] if len(rows) > limit else None}

    def epochs(self, recording_id, after=0, limit=100):
        with self._reader() as db:
            rows = db.execute('SELECT rowid AS ordinal, * FROM localization_epochs '
                              'WHERE recording_id=? AND rowid>? ORDER BY rowid LIMIT ?',
                              (recording_id, after, limit + 1)).fetchall()
        items = []
        for row in rows[:limit]:
            entry = dict(row)
            payload = json.loads(entry.pop('payload_json'))
            items.append(wire_dict(entry) | payload)
        return {'items': items, 'next_after': rows[limit - 1]['ordinal'] if len(rows) > limit else None}

    def rows(self, recording_id, table, after=0, limit=100, *, start_ns=None, end_ns=None,
             operation_id=None, epoch_id=None, source=None):
        if table not in ('samples', 'events'):
            raise ValueError('Unknown Analytics table')
        where = ['recording_id=?', 'cursor>?']
        values = [recording_id, after]
        for predicate, value in [('monotonic_receive_ns>=?', start_ns), ('monotonic_receive_ns<=?', end_ns),
                                 ('operation_id=?', operation_id), ('epoch_id=?', epoch_id),
                                 ('source=?' if table == 'samples' else 'kind=?', source)]:
            if value is not None:
                where.append(predicate)
                values.append(value)
        with self._reader() as db:
            rows = db.execute(f"SELECT cursor,payload_json FROM {table} WHERE {' AND '.join(where)} "
                              'ORDER BY cursor LIMIT ?', (*values, limit + 1)).fetchall()
        return {'items': [json.loads(row['payload_json']) for row in rows[:limit]],
                'next_after': rows[limit - 1]['cursor'] if len(rows) > limit else None}

    @contextmanager
    def export_snapshot(self, recording_id, start_ns, end_ns):
        """One consistent read snapshot; release it before HTTP streaming."""
        with self._reader() as db:
            db.execute('BEGIN')
            rec = db.execute('SELECT * FROM recordings WHERE id=?', (recording_id,)).fetchone()
            if rec is None:
                raise LookupError(recording_id)

            def records():
                epoch_query = """SELECT * FROM localization_epochs WHERE recording_id=?
                    AND started_monotonic_ns<=? AND (ended_monotonic_ns IS NULL OR ended_monotonic_ns>=?)
                    ORDER BY started_monotonic_ns, rowid"""
                start = start_ns if start_ns is not None else 0
                end = end_ns if end_ns is not None else 2**63 - 1
                for row in db.execute(epoch_query, (recording_id, end, start)):
                    entry = dict(row)
                    payload = json.loads(entry.pop('payload_json'))
                    yield 'epoch', wire_dict(entry) | payload

                def telemetry(table, kind):
                    rows = db.execute(f"""SELECT cursor,payload_json FROM {table} WHERE recording_id=?
                        AND monotonic_receive_ns BETWEEN ? AND ? ORDER BY cursor""", (recording_id, start, end))
                    return ((row['cursor'], kind, row['payload_json']) for row in rows)

                for _, kind, packed in merge(telemetry('samples', 'sample'), telemetry('events', 'event')):
                    yield kind, json.loads(packed)

            yield self._recording_payload(rec), records()
