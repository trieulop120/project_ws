"""Bounded data export to CSV and optional XLSX."""

import csv
import io
import json
from pathlib import Path
from tempfile import SpooledTemporaryFile

from .contract import CHARTS, Source
from .storage import SCHEMA_VERSION

try:
    from openpyxl import Workbook
    from openpyxl.cell import WriteOnlyCell
except ImportError:
    Workbook = None


class ExportLimit(Exception):
    pass


UNITS = {
    'stamps': 'ns (decimal text)',
    'lateral_cm': 'cm', 'yaw_deg': 'deg', 'delta_x_cm': 'cm', 'delta_y_cm': 'cm', 'xy_cm': 'cm',
    'baseline.x_m': 'm', 'baseline.y_m': 'm', 'baseline.yaw_rad': 'rad',
    'charts': [{'title': chart.title, 'source': chart.source.value, 'unit': chart.unit,
                'fields': list(chart.fields)} for chart in CHARTS],
}
MAX_CELL_LENGTH = 32767
MAX_EXPORT_BYTES = 64 * 1024 * 1024
HEADERS = (
    'record_type', 'recording_id', 'cursor', 'source', 'kind', 'source_stamp_ns',
    'ros_receive_ns', 'monotonic_receive_ns', 'clock_domain', 'producer_session_id', 'operation_id',
    'localization_epoch_id', 'validity', 'invalid_reason', 'segment', 'producer_sequence', 'target_revision',
    'baseline_tf_stamp_ns', 'correction_attempt_id', 'request_stamp_ns', 'ack_stamp_ns', 'outcome_stamp_ns',
    'lateral_cm', 'yaw_deg', 'delta_x_cm', 'delta_y_cm', 'xy_cm',
    'gate_lateral_cm', 'gate_yaw_deg', 'lock_lateral_cm', 'lock_yaw_deg', 'payload_json',
)


def xlsx_available():
    return Workbook is not None


def _columns(recording_id, kind, payload):
    rx = payload.get('received') or {}
    values = payload.get('values') or {}
    thresholds = payload.get('thresholds') or {}
    gate = thresholds.get('gate_acceptance') or {}
    lock = thresholds.get('lock_abort') or {}
    data = {
        **payload, **values, 'record_type': kind, 'recording_id': recording_id,
        'localization_epoch_id': payload.get('localization_epoch_id') or payload.get('epoch_id'),
        'ros_receive_ns': rx.get('ros_ns'), 'monotonic_receive_ns': rx.get('monotonic_ns'),
        'clock_domain': rx.get('clock_domain'), 'invalid_reason': payload.get('reason'),
        'gate_lateral_cm': gate.get('lateral_cm'), 'gate_yaw_deg': gate.get('yaw_deg'),
        'lock_lateral_cm': lock.get('lateral_cm'), 'lock_yaw_deg': lock.get('yaw_deg'),
        'payload_json': json.dumps(payload, ensure_ascii=False, allow_nan=False, separators=(',', ':')),
    }
    return [data.get(name) for name in HEADERS]


def _entries(store, recording_id, start_ns, end_ns, max_rows):
    with store.export_snapshot(recording_id, start_ns, end_ns) as (recording, rows):
        yield 'recording', _columns(recording_id, 'recording', {
            **recording, 'schema_version': SCHEMA_VERSION,
            'range_start_monotonic_ns': None if start_ns is None else str(start_ns),
            'range_end_monotonic_ns': None if end_ns is None else str(end_ns),
        })
        yield 'units', _columns(recording_id, 'units', UNITS)
        for index, (kind, payload) in enumerate(rows):
            if index >= max_rows:
                raise ExportLimit('Narrow the time range to export fewer rows')
            sheet = payload['source'] if kind == 'sample' else kind
            yield sheet, _columns(recording_id, kind, payload)


def _csv_cell(value):
    # CSV has no native string type. Preserve the unmodified value in payload_json.
    if isinstance(value, str) and value.lstrip().startswith(('=', '+', '-', '@')):
        return "'" + value
    return value


def _csv(file, entries):
    with io.StringIO(newline='') as output:
        writer = csv.writer(output)

        def write(row):
            writer.writerow(row)
            file.write(output.getvalue().encode('utf-8'))
            output.seek(0)
            output.truncate()

        write(HEADERS)
        for _, columns in entries:
            write([_csv_cell(value) for value in columns])
            if file.tell() > MAX_EXPORT_BYTES:
                raise ExportLimit('Export exceeds the byte limit')


def _xlsx(file, entries):
    workbook = Workbook(write_only=True)
    sheets = {name: workbook.create_sheet(title) for name, title in (
        ('recording', 'Recording'), ('units', 'Units'), ('epoch', 'Localization epochs'),
        *((source.value, source.value) for source in Source), ('event', 'Events'),
    )}
    try:
        for sheet in sheets.values():
            sheet.append(HEADERS)
        size = 0
        for name, columns in entries:
            cells = []
            for value in columns:
                if isinstance(value, str):
                    if len(value) > MAX_CELL_LENGTH:
                        raise ExportLimit('A value exceeds the XLSX cell limit; use CSV')
                    size += len(value.encode('utf-8'))
                    cell = WriteOnlyCell(sheets[name], value=value)
                    cell.data_type = 's'
                    cells.append(cell)
                else:
                    cells.append(value)
            if size > MAX_EXPORT_BYTES:
                raise ExportLimit('Export exceeds the byte limit')
            sheets[name].append(cells)
        workbook.save(file)
    finally:
        # openpyxl's write-only sheets use their own temporary XML files.
        # On a failed export save() may not have reached their cleanup path.
        for sheet in sheets.values():
            if not sheet.closed:
                sheet.close()
            writer = sheet._writer
            if writer is not None and Path(writer.out).exists():
                writer.cleanup()
        workbook.close()


def build_export(store, recording_id, format_name, *, start_ns=None, end_ns=None, max_rows=10000):
    file = SpooledTemporaryFile(max_size=2 * 1024 * 1024, mode='w+b')
    entries = _entries(store, recording_id, start_ns, end_ns, max_rows)
    try:
        (_csv if format_name == 'csv' else _xlsx)(file, entries)
        file.seek(0)
        return file
    except BaseException:
        file.close()
        raise
    finally:
        entries.close()
