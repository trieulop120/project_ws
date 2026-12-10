"""Bounded read and recording endpoints under /api/analytics."""

from functools import wraps
import sqlite3
from threading import BoundedSemaphore
from uuid import UUID

from fastapi import APIRouter, Depends, Header, HTTPException, Query
from fastapi.responses import JSONResponse, StreamingResponse
from starlette.background import BackgroundTask

from .contract import CHARTS, Source
from .export import ExportLimit, build_export, xlsx_available
from .live import MAX_CURSOR, live_page


def _time_range(start_ns: str = Query(None, max_length=19), end_ns: str = Query(None, max_length=19)):
    bounds = []
    for value in (start_ns, end_ns):
        if value is None:
            bounds.append(None)
        elif value.isascii() and value.isdecimal() and int(value) <= MAX_CURSOR:
            bounds.append(int(value))
        else:
            raise HTTPException(422, 'Time bounds must be nonnegative int64 decimal nanoseconds')
    start, end = bounds
    if start is not None and end is not None and start > end:
        raise HTTPException(422, 'start_ns must be less than or equal to end_ns')
    return {'start_ns': start, 'end_ns': end}


def _storage_errors(endpoint):
    @wraps(endpoint)
    def guarded(*args, **kwargs):
        try:
            return endpoint(*args, **kwargs)
        except (sqlite3.Error, OSError) as error:
            raise HTTPException(503, 'Analytics storage unavailable') from error
    return guarded


def make_router(recorder):
    router = APIRouter(prefix='/api/analytics', tags=['analytics'])
    store = recorder.store
    export_slot = BoundedSemaphore(1)

    def recording_or_404(recording_id):
        recorded = store.recording(recording_id)
        if recorded is None:
            raise HTTPException(404, 'Analytics recording not found')
        return recorded

    def actionable(result):
        code = 202 if result['status'] in ('starting', 'stopping') else 200
        return JSONResponse(result, status_code=code)

    @router.get('/status')
    def status():
        return {'stream_id': recorder.collector.stream_id, 'xlsx_available': xlsx_available(),
                'charts': [{'title': c.title, 'source': c.source.value, 'unit': c.unit, 'fields': c.fields}
                           for c in CHARTS], **recorder.status()}

    @router.get('/recordings/status')
    def recording_status():
        return recorder.recording_status()

    @router.post('/recordings/start')
    @_storage_errors
    def start(idempotency_key: UUID = Header(None)):
        result = recorder.start(str(idempotency_key) if idempotency_key else None)
        if result is None:
            raise HTTPException(503, 'Analytics writer is not ready')
        if result['status'] == 'failed' and not result.get('durable'):
            return JSONResponse(result, status_code=507 if result['reason'] in ('storage_quota', 'sqlite_full') else 503)
        return actionable(result)

    @router.post('/recordings/{recording_id}/stop')
    @_storage_errors
    def stop(recording_id: UUID):
        result = recorder.stop(str(recording_id))
        if result is None:
            raise HTTPException(404, 'Analytics recording not found')
        return actionable(result)

    @router.get('/recordings')
    @_storage_errors
    def recordings(before: int = Query(None, ge=1, le=MAX_CURSOR), limit: int = Query(100, ge=1, le=1000)):
        return store.recordings(before, limit)

    @router.get('/recordings/{recording_id}')
    @_storage_errors
    def recording(recording_id: UUID):
        states = recorder.recording_status()
        for state in (states['current'], states['last']):
            if state and state['id'] == str(recording_id):
                return state
        return recording_or_404(str(recording_id))

    @router.get('/recordings/{recording_id}/epochs')
    @_storage_errors
    def epochs(recording_id: UUID, after: int = Query(0, ge=0, le=MAX_CURSOR),
               limit: int = Query(100, ge=1, le=1000)):
        recording_or_404(str(recording_id))
        return store.epochs(str(recording_id), after, limit)

    @router.get('/recordings/{recording_id}/samples')
    @_storage_errors
    def samples(recording_id: UUID, after: int = Query(0, ge=0, le=MAX_CURSOR),
                limit: int = Query(100, ge=1, le=1000), source: Source = None,
                operation_id: int = Query(None, ge=0, le=MAX_CURSOR),
                epoch_id: str = Query(None, max_length=64), bounds: dict = Depends(_time_range)):
        recording_or_404(str(recording_id))
        return store.rows(str(recording_id), 'samples', after, limit,
                          source=source.value if source else None, operation_id=operation_id,
                          epoch_id=epoch_id, **bounds)

    @router.get('/recordings/{recording_id}/events')
    @_storage_errors
    def events(recording_id: UUID, after: int = Query(0, ge=0, le=MAX_CURSOR),
               limit: int = Query(100, ge=1, le=1000), kind: str = Query(None, max_length=64),
               operation_id: int = Query(None, ge=0, le=MAX_CURSOR),
               epoch_id: str = Query(None, max_length=64), bounds: dict = Depends(_time_range)):
        recording_or_404(str(recording_id))
        return store.rows(str(recording_id), 'events', after, limit, source=kind,
                          operation_id=operation_id, epoch_id=epoch_id, **bounds)

    @router.get('/live')
    def live(after: int = Query(None, ge=0, le=MAX_CURSOR), limit: int = Query(100, ge=1, le=1000),
             stream_id: str = Query(None, min_length=32, max_length=32)):
        if after is not None and stream_id is None:
            raise HTTPException(422, 'stream_id is required with after')
        return {**live_page(recorder.collector, after, limit, stream_id), 'recording': recorder.recording_status()}

    def export_file(recording_id, format_name, max_rows, bounds):
        if not export_slot.acquire(blocking=False):
            raise HTTPException(429, 'An Analytics export is already being built')
        try:
            file = build_export(store, recording_id, format_name, max_rows=max_rows, **bounds)
        except LookupError as error:
            raise HTTPException(404, 'Analytics recording not found') from error
        except ExportLimit as error:
            raise HTTPException(413, str(error)) from error
        finally:
            export_slot.release()
        media = 'text/csv' if format_name == 'csv' else 'application/vnd.openxmlformats-officedocument.spreadsheetml.sheet'

        def chunks():
            try:
                yield from iter(lambda: file.read(64 * 1024), b'')
            finally:
                file.close()

        return StreamingResponse(chunks(), media_type=media, background=BackgroundTask(file.close),
                                 headers={'Content-Disposition': f'attachment; filename="analytics-{recording_id}.{format_name}"'})

    @router.get('/recordings/{recording_id}/export.csv')
    @_storage_errors
    def export_csv(recording_id: UUID, max_rows: int = Query(10000, ge=1, le=20000),
                   bounds: dict = Depends(_time_range)):
        return export_file(str(recording_id), 'csv', max_rows, bounds)

    @router.get('/recordings/{recording_id}/export.xlsx')
    @_storage_errors
    def export_xlsx(recording_id: UUID, max_rows: int = Query(10000, ge=1, le=20000),
                    bounds: dict = Depends(_time_range)):
        if not xlsx_available():
            raise HTTPException(503, 'XLSX export requires openpyxl')
        return export_file(str(recording_id), 'xlsx', max_rows, bounds)

    return router
