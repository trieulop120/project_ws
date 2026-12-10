"""Run the installed Analytics UI against an isolated, paced WebBridge fixture.

Uses an existing Firefox, geckodriver, and psutil. No ROS nodes are created.
"""
import argparse
import asyncio
import base64
from collections import defaultdict
import io
import json
import math
import os
from pathlib import Path
import random
import subprocess
from tempfile import TemporaryDirectory
from threading import Event, Thread
import time
from types import SimpleNamespace
from unittest.mock import patch

import psutil
import uvicorn
from PIL import Image
from starlette.responses import HTMLResponse
from starlette.routing import Route

from amr_web.analytics.contract import ReceiveTime
from amr_web.state_bridge import StateBridge
from amr_web.web_server import create_app
from amr_web.websocket_manager import WebSocketManager
from browser_analytics import Firefox, free_port, http_json, wait_for
from test_analytics import AMCL, IDENTITY
from test_analytics_backend import NAV, new_recorder


def quantile(values, q=.95):
    if not values:
        return None
    return round(sorted(values)[math.floor((len(values) - 1) * q)], 3)


class FixtureBridge:
    """Only a WebSocket command spy. It has no ROS handles or publishers."""

    def __init__(self):
        self.commands = []
        self.llm = SimpleNamespace(last_status=None, handle=self.llm_reply)

    def llm_reply(self, command):
        self.commands.append((command['command'],))
        return {'status': 'ok', 'message': 'Fixture LLM reply'}

    def get_web_mission_status(self):
        return {}

    def get_slam_state(self):
        return False

    def get_available_maps(self):
        return []

    def get_available_routes(self, _map_id):
        return []

    def get_nav_state(self):
        return {'type': 'nav_state', 'state': 'IDLE', 'mode': 'MANUAL', 'nav2_running': True,
                'process_owned': True, 'nav2_ready': True, 'map_id': None, 'bridge_session_id': 'fixture'}

    def attach_server_loop(self, loop):
        self.loop = loop

    def set_camera_stream(self, enabled, mode):
        self.commands.append(('camera', enabled, mode))

    def web_control_command(self, command, *args):
        self.commands.append((command, *args))
        return True, 'Fixture ACK'

    def emergency_stop_robot(self):
        self.commands.append(('emergency_stop',))
        return True, 'Fixture E-stop ACK'


class Replay:
    def __init__(self, recorder, bridge, manager):
        self.recorder = recorder
        self.bridge = bridge
        self.manager = manager
        self.end = Event()
        self.camera = False
        self.speed = 1
        self.duration_ms = []
        self.commit_ms = []
        self.commit_age_ms = []
        self.stats = defaultdict(int)
        self.frame_job = None
        append = self.recorder.store.append

        def timed_append(db, recording, rows):
            start = time.monotonic_ns()
            result = append(db, recording, rows)
            now = time.monotonic_ns()
            self.commit_ms.append((now - start) / 1e6)
            self.commit_age_ms.extend((now - row.received.monotonic_ns) / 1e6 for row in rows)
            return result

        self.recorder.store.append = timed_append
        pixels = random.Random(42).randbytes(640 * 480)
        im = Image.frombytes('L', (640, 480), pixels)
        with io.BytesIO() as stream:
            im.save(stream, 'JPEG', quality=40)
            self.jpeg = base64.b64encode(stream.getvalue()).decode()
        self.thread = Thread(target=self.run, daemon=True)

    def run(self):
        collector = self.recorder.collector
        tick = 0
        while not self.end.is_set():
            begin = time.monotonic_ns()
            received = ReceiveTime(time.time_ns(), begin, 'system')
            stamp = received.ros_ns
            x = math.sin(tick / 90)
            collector.odometry('odom', 'base_footprint', stamp, 0., 0., IDENTITY, 0., 0., 0., received, NAV)
            if tick % 6 == 0:
                collector.map_odom('map', 'odom', stamp + 875_000_000, .21 + .002*x, -.12, IDENTITY,
                                   AMCL, received, NAV)
                if tick >= 6:
                    sec, ns = divmod(stamp, 1_000_000_000)
                    collector.comparison({'stamp': {'sec': sec, 'nanosec': ns}, 'delta_x': .02*x,
                                          'delta_y': -.01, 'error_xy': math.hypot(.02*x, .01),
                                          'delta_yaw': 1.2*x}, received, NAV)
            if tick % 25 == 0:
                collector.pallet_status({'session_id': 'fixture-pallet', 'operation_id': 1, 'state': 'INSERTING',
                                         'phase': 'LOCK', 'err': {'lat_cm': x * 4, 'yaw_deg': x * 3}},
                                        received, NAV)
            self.duration_ms.append((time.monotonic_ns() - begin)/1e6)
            if self.camera and tick % 5 == 0 and (self.frame_job is None or self.frame_job.done()):
                frame = json.dumps({'type': 'camera', 'cam_mode': 'rgb', 'data': self.jpeg, 'format': 'jpeg',
                                    'sent_ms': stamp // 1_000_000, 'width': 640, 'height': 480})
                pose = json.dumps({'type': 'pose', 'map_id': 'phase5-fixture', 'frame_id': 'map',
                                   'base_frame_id': 'base_footprint', 'position': {'x': 1.2+x, 'y': 1.2},
                                   'orientation': {'yaw': x}})
                self.frame_job = asyncio.run_coroutine_threadsafe(self.broadcast(frame, pose), self.bridge.loop)
                self.stats['camera_sent'] += 1
            tick += 1
            self.end.wait(max(0., .02 / self.speed - (time.monotonic_ns() - begin) / 1e9))

    def stop(self):
        self.end.set()
        self.thread.join(3)

    async def broadcast(self, frame, pose):
        await self.manager.broadcast(frame)
        await self.manager.broadcast(pose)


def cpu_rss(processes):
    ticks = rss = 0
    for p in processes:
        try:
            times = p.cpu_times()
            ticks += times.user + times.system
            rss += p.memory_info().rss
        except psutil.NoSuchProcess:
            pass
    return ticks, rss / (1024 * 1024)


def summarize_measure(browser, main, nav, name, seconds, replay, firefox):
    browser.command('/window', {'handle': main})
    browser.js('performance.clearMeasures("analytics.render"); window.bench={batches:0, ages:[], camera:0};')
    if nav:
        browser.command('/window', {'handle': nav})
        browser.js('window.bench={batches:0, ages:[], camera:0};')
    totals = []
    def snapshot():
        return time.monotonic(), cpu_rss([psutil.Process()]), cpu_rss(firefox.children(recursive=True)), replay.recorder.status()
    totals.append(snapshot())
    cursor = len(replay.duration_ms)
    camera_sent = replay.stats['camera_sent']
    for _ in range(seconds):
        time.sleep(1)
        totals.append(snapshot())
    elapsed = totals[-1][0] - totals[0][0]
    def process(index):
        return dict(avg_cpu_pct=round(100*(totals[-1][index][0]-totals[0][index][0])/elapsed, 2),
                    peak_cpu_pct=round(max(100*(b[index][0]-a[index][0])/(b[0]-a[0]) for a, b in zip(totals, totals[1:])), 2),
                    rss_first_mib=round(totals[0][index][1], 2), rss_peak_mib=round(max(t[index][1] for t in totals), 2),
                    rss_last_mib=round(totals[-1][index][1], 2))
    if nav:
        received = browser.js('return bench.camera')
        view = browser.js('return {hidden:document.hidden,digital_twin:!!document.querySelector("#navThreeLayer canvas") && !document.querySelector("#navThreeLayer").hidden,'
                          'map_id:window.navigation3D?.getMapSummary()?.map_id,'
                          'camera_img:document.querySelector("#navCameraFeed img")?.complete ?? false}')
    else:
        received, view = None, None
    browser.command('/window', {'handle': main})
    metrics = browser.js('return {batches:bench.batches,ages:bench.ages, render:performance.getEntriesByName("analytics.render").map(x=>x.duration),'
                         'canvases:document.querySelectorAll("#page-analytics canvas").length}')
    return dict(scenario=name, seconds=round(elapsed, 2), server=process(1), firefox=process(2),
                collector_replay_cycle_p95_ms=quantile(replay.duration_ms[cursor:]),
                ws_age_p95_ms=quantile(metrics['ages']), ws_batches=metrics['batches'],
                render_p95_ms=quantile(metrics['render']), canvases=metrics['canvases'],
                queue_peak=max(s[3]['queue_peak'] for s in totals),
                drops=max((s[3]['current'] or {}).get('dropped_count', 0) for s in totals),
                camera_sent_fps=round((replay.stats['camera_sent']-camera_sent)/elapsed, 2) if nav else None,
                camera_received_fps=round(received/elapsed, 2) if nav else None, camera_and_digital_twin=view)


def instrument(browser):
    browser.js('window.bench={batches:0,ages:[],camera:0};'
               'addEventListener("amr:analytics-message",e=>{const d=e.detail; if(d.type!=="analytics.batch")return;'
               'bench.batches++; for(const x of d.items) if(x.data.received?.clock_domain==="system") {'
               ' if(bench.ages.length===3000)bench.ages.shift();'
               ' bench.ages.push(Date.now()-Number(BigInt(x.data.received.ros_ns)/1000000n))}});'
               'const feed=window.updateCameraFeed; window.updateCameraFeed=d=>{bench.camera++; return feed?.(d)};')


def measure_hidden(browser, original, url, seconds, replay, driver_process):
    browser.js('localStorage.removeItem("amr.phase5.hidden");'
               'document.addEventListener("visibilitychange",()=>{if(document.hidden)queueMicrotask(()=>{'
               'localStorage.setItem("amr.phase5.hidden",JSON.stringify({canvases:document.querySelectorAll("#page-analytics canvas").length,'
               'active:document.querySelector("#page-analytics").classList.contains("active")}))})},{once:true});')
    other = browser.command('/window/new', {'type':'tab'})['handle']
    browser.command('/window', {'handle': other})
    browser.command('/url', {'url': url + '/__phase5_probe'})
    browser.until('JSON.parse(localStorage.getItem("amr.phase5.hidden"))?.canvases===0')
    instrument(browser)
    # Keep focus on the second tab during process sampling.
    result = summarize_measure(browser, other, None, 'G2 Analytics tab hidden', seconds, replay, driver_process)
    result['analytics_tab'] = browser.js('return JSON.parse(localStorage.getItem("amr.phase5.hidden"))')
    browser.command('/window', method='DELETE')
    browser.command('/window', {'handle': original})
    browser.until('document.querySelectorAll("#page-analytics canvas").length===6')
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--seconds', type=int, default=10)
    parser.add_argument('--soak', type=int, default=120)
    parser.add_argument('--soak-only', action='store_true', help='Run G2 and the recording soak')
    parser.add_argument('--driver', default='/snap/bin/geckodriver')
    args = parser.parse_args()
    assert args.seconds > 0 and args.soak > 0
    results = []
    with TemporaryDirectory(prefix='amr-analytics-benchmark-', dir=Path.cwd()) as tmp:
        root = Path(tmp)
        downloads = root / 'downloads'
        downloads.mkdir()
        recorder, bridge, manager = new_recorder(root / 'db'), FixtureBridge(), WebSocketManager()
        with patch('amr_web.web_server._HISTORY_OK', False):
            app = create_app(StateBridge(), manager, bridge_node=bridge, analytics=recorder)
            app.router.routes.insert(0, Route('/__phase5_probe', lambda _: HTMLResponse('<title>Probe tab</title>')))
            port, driver_port = free_port(), free_port()
            url = f'http://127.0.0.1:{port}'
            server = uvicorn.Server(uvicorn.Config(app, host='127.0.0.1', port=port, log_level='error'))
            thread = Thread(target=server.run, daemon=True)
            thread.start()
            wait_for(recorder.wait_ready, 'writer ready')
            log = (root / 'driver.log').open('w')
            driver = subprocess.Popen([args.driver, '--port', str(driver_port), '--profile-root', tmp],
                                      env=dict(os.environ, MOZ_HEADLESS_WIDTH='1700', MOZ_HEADLESS_HEIGHT='1440'),
                                      stdout=log, stderr=subprocess.STDOUT)
            log.close()
            driver_process = psutil.Process(driver.pid)
            browser = None
            replay = Replay(recorder, bridge, manager)
            try:
                base = f'http://127.0.0.1:{driver_port}'
                wait_for(lambda: http_json(base + '/status'), 'geckodriver ready')
                browser = Firefox(base, tmp, downloads)
                browser.size(1360, 950)
                browser.command('/url', {'url': url})
                browser.until('window.analyticsTransport?.isOpen()')
                original = browser.command('/window')
                instrument(browser)
                replay.thread.start()
                time.sleep(8)

                def measure(name, nav=None, duration=None):
                    time.sleep(1.5)
                    result = summarize_measure(browser, original, nav, name, duration or args.seconds, replay, driver_process)
                    results.append(result)
                    args.output.write_text(json.dumps(results, indent=2) + '\n')
                    print(name, result, flush=True)
                    return result

                def soak_probe():
                    results.append(measure_hidden(browser, original, url, args.seconds, replay, driver_process))
                    replay.speed = 4
                    replay.commit_ms.clear()
                    replay.commit_age_ms.clear()
                    recording = recorder.start()
                    assert recording and recording['status'] == 'recording'
                    soak = measure('Soak Live, 6 charts + Recording, 4x cadence', duration=args.soak)
                    terminal = recorder.stop(recording['id'])
                    collector = recorder.collector
                    soak.update(retained_samples={source.value: len(rows) for source, rows in collector._samples.items()},
                                retained_events=len(collector._events), floor=collector._evicted_through,
                                recorded_samples=terminal['sample_count'], recorded_events=terminal['event_count'],
                                recording_status=terminal['status'],
                                queue_final=recorder.status()['queue_depth'],
                                final_drops=terminal['dropped_count'],
                                commit_p95_ms=quantile(replay.commit_ms),
                                receive_to_commit_p95_ms=quantile(replay.commit_age_ms))
                    assert all(count <= 2048 for count in soak['retained_samples'].values())
                    args.output.write_text(json.dumps(results, indent=2) + '\n')

                if args.soak_only:
                    browser.click('[data-page="analytics"]')
                    browser.until('document.querySelectorAll("#page-analytics canvas").length===4')
                    browser.click('#page-analytics [data-action="select-all"]')
                    browser.until('document.querySelectorAll("#page-analytics canvas").length===6')
                    soak_probe()
                    return

                measure('A Overview, Analytics unsubscribed')
                browser.click('[data-page="analytics"]')
                browser.until('document.querySelectorAll("#page-analytics canvas").length===4')
                measure('C Live, 4 charts')
                for source in ('pallet-yaw','aruco-position','aruco-yaw'):
                    browser.click(f'#page-analytics [data-choice="{source}"]')
                browser.until('document.querySelectorAll("#page-analytics canvas").length===1')
                measure('B Live, 1 chart')
                browser.click('#page-analytics [data-action="select-all"]')
                browser.until('document.querySelectorAll("#page-analytics canvas").length===6')
                measure('D Live, 6 charts')
                browser.click('#page-analytics [data-action="start"]')
                wait_for(lambda: recorder.recording_status()['current'], 'recording started')
                begin = time.monotonic()
                result = measure('E Live, 6 charts + Recording')
                current = recorder.recording_status()['current']
                terminal = recorder.stop(current['id'])
                result.update(recording=dict(rows=terminal['sample_count'] + terminal['event_count'],
                                              rows_per_second=round((terminal['sample_count']+terminal['event_count'])/(time.monotonic()-begin), 2),
                                              commit_p95_ms=quantile(replay.commit_ms),
                                              receive_to_commit_p95_ms=quantile(replay.commit_age_ms),
                                              db_plus_wal_bytes=sum(path.stat().st_size for path in (root/'db').glob('*.db*'))))
                result['recording']['status'] = terminal['status']

                nav = browser.command('/window/new', {'type':'window'})['handle']
                browser.command('/window', {'handle': nav})
                browser.command('/url', {'url': url})
                browser.until('window.analyticsTransport?.isOpen()')
                instrument(browser)
                browser.click('[data-page="navigation"]')
                browser.js('window.setNavigationCameraMode("rgb"); document.querySelector("#navView3D")?.click()')
                browser.until('window.navigation3D && window.isNavigationActive')
                browser.js('window.commandResults=(async()=>{const results=[];'
                           'for(const m of [{command:"teleop",linear:0,angular:0},{command:"emergency_stop"},'
                           '{command:"llm_command",text:"offline fixture"}]) results.push(await window.sendCommandAndWait(m));'
                           'return results})().then(results=>{window.commandAcks=results});')
                wait_for(lambda: ('teleop', 0, 0) in bridge.commands and ('emergency_stop',) in bridge.commands
                         and ('llm_command',) in bridge.commands, 'fixture-only command dispatch')
                browser.until('window.commandAcks?.every(r=>r.status==="ok")')
                browser.js('window.selectedNavMap="phase5-fixture"; window.navigation3D.onMapSelectionChanged("phase5-fixture");'
                           'const cells=new Array(48*48).fill(254); for(let i=0;i<48;i++){cells[i]=0;cells[47*48+i]=0;cells[i*48]=0;cells[i*48+47]=0}'
                           'window.mapData={is_pgm_raw:true,map_id:"phase5-fixture",frame_id:"map",'
                           'info:{width:48,height:48,resolution:.1,origin:{x:0,y:0,theta:0}},data:btoa(String.fromCharCode(...cells))};'
                           'window.navigation3D.onMapLoaded("phase5-fixture")')
                browser.until('window.navigation3D.getMapSummary()?.map_id==="phase5-fixture"')
                replay.camera = True
                browser.until('document.querySelector("#navCameraFeed img")?.complete')
                measure('F Live, 6 charts + camera and Navigation client', nav)
                browser.click('[data-page="overview"]')
                measure('F0 Camera and Navigation client, Analytics unsubscribed', nav)
                replay.camera = False
                browser.command('/window', {'handle': nav})
                browser.command('/window', method='DELETE')
                browser.command('/window', {'handle': original})
                browser.click('[data-page="overview"]')
                browser.until('!document.querySelector("#page-analytics canvas")')
                measure('G1 Page inactive')
                browser.click('[data-page="analytics"]')
                browser.until('document.querySelectorAll("#page-analytics canvas").length===6')
                soak_probe()
            finally:
                if replay.thread.is_alive():
                    replay.stop()
                if browser:
                    browser.command('', method='DELETE')
                driver.terminate()
                driver.wait(timeout=10)
                server.should_exit = True
                thread.join(timeout=10)


if __name__ == '__main__':
    main()
