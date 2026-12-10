"""Opt-in live telemetry on the existing WebSocket transport."""

import asyncio
from concurrent.futures import ThreadPoolExecutor
import json
import logging

from .contract import Sample
from .storage import row_payload


log = logging.getLogger(__name__)
LIVE_INTERVAL_S = 0.2
LIVE_BATCH_SIZE = 64
MAX_LIVE_CLIENTS = 16
MAX_CURSOR = 2**63 - 1


def live_page(collector, after=None, limit=LIVE_BATCH_SIZE, stream_id=None):
    page = collector.live_page(after, limit, stream_id)
    page['items'] = [{'kind': 'sample' if isinstance(row, Sample) else 'event',
                      'cursor': row.cursor, 'data': row_payload(row)} for row in page['items']]
    return page


class LiveSubscriptions:
    def __init__(self, recorder, manager, *, interval=LIVE_INTERVAL_S):
        self.recorder = recorder
        self.manager = manager
        self.interval = interval
        self._tasks = {}
        self._errors = {}
        self._encoder = ThreadPoolExecutor(max_workers=1, thread_name_prefix='analytics-live')
        self._encode_slot = asyncio.Semaphore(1)

    def handle(self, websocket, message):
        kind = message.get('type')
        if kind == 'analytics.unsubscribe':
            self.unsubscribe(websocket)
            return True
        if kind != 'analytics.subscribe':
            return False
        after, stream_id = message.get('after'), message.get('stream_id')
        invalid_cursor = after is not None and (type(after) is not int or not 0 <= after <= MAX_CURSOR)
        invalid_stream = stream_id is not None and (not isinstance(stream_id, str) or len(stream_id) != 32)
        if invalid_cursor or invalid_stream or (after is not None and stream_id is None):
            self._error(websocket, 'invalid_cursor')
        elif self.recorder is None:
            self._error(websocket, 'analytics_unavailable')
        elif websocket not in self._tasks and len(self._tasks) >= MAX_LIVE_CLIENTS:
            self._error(websocket, 'subscription_limit')
        else:
            self.unsubscribe(websocket)
            self._track(self._tasks, websocket, self._publish(websocket, after, stream_id))
        return True

    def _track(self, tasks, websocket, coroutine):
        task = tasks[websocket] = asyncio.create_task(coroutine)

        def done(completed):
            if tasks.get(websocket) is completed:
                tasks.pop(websocket)
            if not completed.cancelled() and completed.exception() is not None:
                log.warning('Analytics WebSocket task failed: %s', completed.exception())

        task.add_done_callback(done)

    def _error(self, websocket, reason):
        if websocket not in self._errors:
            message = json.dumps({'type': 'analytics.error', 'reason': reason})
            self._track(self._errors, websocket, self.manager.send_ephemeral(websocket, message))

    def unsubscribe(self, websocket):
        for tasks in (self._tasks, self._errors):
            task = tasks.pop(websocket, None)
            if task is not None:
                task.cancel()

    async def shutdown(self):
        tasks = tuple(self._tasks.values()) + tuple(self._errors.values())
        self._tasks.clear()
        self._errors.clear()
        for task in tasks:
            task.cancel()
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)
        self._encoder.shutdown(wait=False, cancel_futures=True)

    def _frame(self, cursor, stream_id, last_status):
        page = live_page(self.recorder.collector, cursor, LIVE_BATCH_SIZE, stream_id)
        status = self.recorder.recording_status()
        message = None
        if page['items'] or page['gap'] or status != last_status:
            message = json.dumps({'type': 'analytics.batch', 'recording': status, **page},
                                 separators=(',', ':'), allow_nan=False)
        return page, status, message

    async def _publish(self, websocket, after, stream_id):
        last_status = None
        cursor = after
        loop = asyncio.get_running_loop()
        while True:
            await self._encode_slot.acquire()
            try:
                work = loop.run_in_executor(self._encoder, self._frame, cursor, stream_id, last_status)
            except BaseException:
                self._encode_slot.release()
                raise
            # One in-flight job even if a client repeatedly replaces subscriptions.
            work.add_done_callback(lambda _: self._encode_slot.release())
            page, status, message = await asyncio.shield(work)
            if message is not None:
                if await self.manager.send_ephemeral(websocket, message):
                    cursor, stream_id = page['next_cursor'], page['stream_id']
                    last_status = status
                elif cursor is None:
                    # Pin the initial cursor even if the first send was backpressured.
                    # A future eviction will then be visible to the client as a gap.
                    cursor = page['after']
            await asyncio.sleep(self.interval)
