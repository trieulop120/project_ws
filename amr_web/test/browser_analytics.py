"""Firefox end-to-end checks using an isolated WebBridge and synthetic Analytics replay."""
import argparse
import base64
from contextlib import nullcontext
import csv
import json
import math
import os
from pathlib import Path
import shutil
import socket
import struct
import subprocess
from tempfile import TemporaryDirectory
from threading import Thread
import time
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import uvicorn

from amr_web.analytics.contract import (
    AlignmentThresholds, LocalizationDifference, MapOdomBaseline, PalletError,
    ReceiveTime, Source, Validity, resolve_owner,
)
from amr_web.state_bridge import StateBridge
from amr_web.web_server import create_app
from amr_web.websocket_manager import WebSocketManager
from test_analytics_backend import NAV, ROS_ORIGIN, WEB_ROOT, new_recorder, replay


def seed(recorder, ticks=720, origin=ROS_ORIGIN):
    """Synthetic display coverage. Each row has an original wire-format counterpart."""
    collector = recorder.collector
    mono = time.monotonic_ns()
    thresholds = AlignmentThresholds(PalletError(2.1, 3.8), PalletError(5.4, 8.2))
    owner = resolve_owner([('amcl', 'fixture-amcl')])
    for tick in range(ticks):
        t = tick * .125
        offset = round(t * 1e9)
        # Advance plot time synthetically while keeping receipt inside the actual recording.
        received = ReceiveTime(origin + offset, time.monotonic_ns(), 'system')
        epoch = 'synthetic-localization-epoch'
        baseline = MapOdomBaseline(.2, -.1, .04, origin + 875000000,
                                   ReceiveTime(origin, mono, 'system'), 'map', 'odom', owner)
        if tick == 0:
            collector._navigation, collector._epoch, collector._baseline_provenance = NAV, epoch, baseline
            collector._event('localization_epoch_started', received)
        x, y = 1.8 * math.sin(t / 7), 1.2 * math.cos(t / 5)
        collector._sample(Source.MAP_ODOM, '/tf', received, Validity.UNVERIFIED,
                          reason=owner.reason, owner=owner,
                          source_stamp_ns=received.ros_ns + 875000000,
                          values=LocalizationDifference(x, y, math.hypot(x, y), .7 * x))
        if tick % 4 == 0:
            cycle = tick % 192
            phase = 'GATE' if cycle < 88 else 'LOCK'
            revision = tick // 192 + 1
            if cycle == 0:
                collector._event('pallet_target_changed', received, operation_id=1, detail=str(revision))
            if cycle == 88:
                collector._event('pallet_phase_transition', received, operation_id=1, detail='GATE -> LOCK')
            if cycle == 144:
                collector._event('pallet_status_changed', received, operation_id=1, detail='RECOVERING')
                collector._gap(Source.PALLET, '/pallet_mission/status', received, 'alignment_tf_unavailable')
            else:
                collector._sample(Source.PALLET, '/pallet_mission/status', received, Validity.VERIFIED,
                                  phase=phase, thresholds=thresholds, operation_id=1, target_revision=revision,
                                  source_stamp_ns=received.ros_ns - 47000001,
                                  values=PalletError(x * 2.2 - (cycle / 70), y * 6))
        if tick % 3 == 0:
            cycle = tick % 96
            if cycle == 63:
                collector._gap(Source.COMPARISON, '/aruco_b1/comparison', received, 'marker_lost')
            elif cycle < 63 or cycle >= 84:
                dx, dy = x * 1.6 + .8 * math.sin(t * 2.2), y * 2.7
                collector._sample(Source.COMPARISON, '/aruco_b1/comparison', received, Validity.VERIFIED,
                                  source_stamp_ns=received.ros_ns - 23000003, producer_segment_id=tick // 96,
                                  values=LocalizationDifference(dx, dy, math.hypot(dx, dy), dx * 1.5))
            if cycle in (12, 24):
                request = cycle == 12
                collector._event('aruco_anchor_sent' if request else 'aruco_amcl_ack', received,
                                 correction_attempt_id=f'fixture-attempt-{tick // 96}', source_stamp_ns=received.ros_ns)


def free_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def http_json(url, method='GET', data=None):
    payload = None if data is None else json.dumps(data).encode()
    headers = {} if payload is None else {'Content-Type': 'application/json'}
    try:
        with urlopen(Request(url, data=payload, headers=headers, method=method), timeout=35) as result:
            return json.load(result)
    except HTTPError as error:
        raise RuntimeError(error.read().decode()) from error


def wait_for(fn, label, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            value = fn()
            if value:
                return value
        except (OSError, RuntimeError) as error:
            last = error
        time.sleep(.10)
    raise AssertionError(f'{label} {locals().get("last", "")}')


class Firefox:
    def __init__(self, base, profile_root, downloads, dpr=1):
        self.base = base
        session = http_json(base + '/session', 'POST', {'capabilities': {'alwaysMatch': {
            'browserName': 'firefox', 'moz:firefoxOptions': {'args': ['-headless'], 'prefs': {
                'network.proxy.type': 1, 'network.proxy.http': '127.0.0.1', 'network.proxy.http_port': 9,
                'network.proxy.ssl': '127.0.0.1', 'network.proxy.ssl_port': 9, 'network.proxy.no_proxies_on': 'localhost, 127.0.0.1',
                'browser.download.folderList': 2, 'browser.download.dir': str(downloads),
                'browser.helperApps.neverAsk.saveToDisk': 'image/png,text/csv,application/vnd.openxmlformats-officedocument.spreadsheetml.sheet',
                'browser.download.useDownloadDir': True, 'browser.download.alwaysOpenPanel': False,
                'layout.css.devPixelsPerPx': str(float(dpr)),
            }},
        }}})['value']
        self.base += '/session/' + session['sessionId']
        self.profile = session['capabilities'].get('moz:profile', profile_root)

    def command(self, path, data=None, method=None):
        return http_json(self.base + path, method or ('GET' if data is None else 'POST'), data)['value']

    def js(self, code, *args):
        return self.command('/execute/sync', {'script': code, 'args': args})

    def until(self, expression, label=None):
        return wait_for(lambda: self.js('return Boolean(' + expression + ')'), label or expression)

    def click(self, selector):
        assert self.js('const e=document.querySelector(arguments[0]); if(e&&!e.disabled){e.click();return true}', selector), selector

    def size(self, width, height):
        self.command('/window/rect', {'width': width, 'height': height})

    def screenshot(self, file):
        file.write_bytes(base64.b64decode(self.command('/screenshot')))


def exercise(browser, url, screenshots, downloads, recorder):
    b = browser
    b.size(1560, 1300)
    b.command('/url', {'url': url})
    b.until('typeof navigateToPage === "function" && window.analyticsTransport?.isOpen()', 'initial shared socket')
    b.js('window.analyticsErrors=[]; addEventListener("error",e=>analyticsErrors.push(String(e.message)));'
         'addEventListener("unhandledrejection",e=>analyticsErrors.push(String(e.reason))); localStorage.removeItem("amr.analytics.preferences.v1");'
         'window.transportMessages=[]; const send=WebSocket.prototype.send; WebSocket.prototype.send=function(s){'
         'try{const d=JSON.parse(s); if(d.type?.startsWith("analytics.")){transportMessages.push(d);window.testSocket=this}}catch{};return send.call(this,s)};'
         'window.canvasCount=()=>document.querySelectorAll("#page-analytics .ana-card:not([hidden]) canvas").length;'
         'window.a=(s)=>document.querySelector("#page-analytics "+s); window.over=()=>a(".u-over");')
    assert b.js('return !performance.getEntriesByType("resource").some(r=>r.name.includes("/vendor/uplot/"))')
    b.click('[data-page="analytics"]')
    b.until('canvasCount()===4 && a(".ana-card-meta").textContent.includes("samples")', 'four live charts')
    b.until('(() => {const c=a("canvas"), bytes=c.getContext("2d").getImageData(0,0,c.width,c.height).data;'
            'return bytes.some((v,i)=>i%4===2 && v>150 && bytes[i-2]<40 && bytes[i-1]>70 && bytes[i+1]>180)})()',
            'a rendered blue data series')
    b.until('(() => {const c=a("canvas"), bytes=c.getContext("2d").getImageData(0,0,c.width,c.height).data;'
            'return bytes.some((v,i)=>i%4===0 && v===166 && bytes[i+1]===41 && bytes[i+2]===68 && bytes[i+3]>50)})()',
            'a rendered LOCK abort threshold')
    b.screenshot(screenshots / 'analytics-4-light.png')
    assert b.js('return getComputedStyle(a("[data-role=grid]")).getPropertyValue("--ana-columns").trim()==="2"')
    b.click('#page-analytics [data-role="selector"] summary')
    b.click('#page-analytics [data-action="select-all"]')
    b.until('canvasCount()===6 && getComputedStyle(a("[data-role=grid]")).getPropertyValue("--ana-columns").trim()==="3"')
    b.click('#page-analytics [data-role="selector"] summary')
    b.screenshot(screenshots / 'analytics-6-light.png')

    b.js('window.originalCanvas=a("canvas"); window.firstPlot=a(".ana-card").dataset.chart;')
    b.click('#page-analytics [data-action="down"][data-id="pallet-lateral"]')
    b.until('a(".ana-card").dataset.chart==="pallet-yaw"')
    b.js('const dt=new DataTransfer(); const from=a("li[data-id=pallet-lateral] .ana-grip");'
         'from.dispatchEvent(new DragEvent("dragstart",{bubbles:true,dataTransfer:dt}));'
         'const to=a("li[data-id=pallet-yaw]"); to.dispatchEvent(new DragEvent("dragover",{bubbles:true,cancelable:true,dataTransfer:dt}));'
         'to.dispatchEvent(new DragEvent("drop",{bubbles:true,cancelable:true,dataTransfer:dt}));')
    b.until('a(".ana-card").dataset.chart===firstPlot && a("canvas")===originalCanvas')
    for count, chart in reversed(list(enumerate(['pallet-yaw', 'aruco-position', 'aruco-yaw', 'map-translation', 'map-yaw'], 1))):
        b.click(f'#page-analytics [data-choice="{chart}"]')
        b.until(f'canvasCount()==={count}')
    b.screenshot(screenshots / 'analytics-1-light.png')
    b.click('#page-analytics [data-action="select-all"]')
    b.until('canvasCount()===6')
    b.click('#page-analytics [data-action="expand"][data-id="pallet-lateral"]')
    b.until('canvasCount()===1')
    b.click('#page-analytics [data-action="grid"]')
    b.until('canvasCount()===6 && a("canvas")===originalCanvas')

    b.js('const e=over(),r=e.getBoundingClientRect(); e.dispatchEvent(new PointerEvent("pointermove",{clientX:r.left+r.width/2,clientY:r.top+30,bubbles:true}));')
    b.until('document.querySelectorAll("#page-analytics .ana-cursor:not([hidden])").length===6 && !a(".ana-tooltip").hidden')
    b.js('over().dispatchEvent(new KeyboardEvent("keydown",{key:"+",bubbles:true}))')
    b.until('a("[data-action=follow]").getAttribute("aria-pressed")==="false"')
    b.js('over().dispatchEvent(new KeyboardEvent("keydown",{key:"ArrowRight",bubbles:true}));'
         'window.socketCount=transportMessages.length; window.canvasBefore=a("canvas");')
    b.click('#page-analytics [data-action="theme"]')
    b.until('document.querySelector("#page-analytics").dataset.theme==="dark" && a("canvas")===canvasBefore')
    assert b.js('return socketCount===transportMessages.length && a("[data-action=follow]").getAttribute("aria-pressed")==="false"')
    b.until('(() => {const c=a("[data-chart=pallet-yaw] canvas"), bytes=c.getContext("2d").getImageData(0,0,c.width,c.height).data;'
            'return bytes.some((v,i)=>i%4===0 && v===231 && bytes[i+1]===162 && bytes[i+2]===205 && bytes[i+3]>50)})()',
            'Canvas refreshed to the dark series palette')
    b.js('over().dispatchEvent(new PointerEvent("pointerleave"))')
    b.screenshot(screenshots / 'analytics-6-dark.png')
    b.click('#page-analytics [data-action="reset"]')
    b.click('#page-analytics [data-action="follow"]')
    b.click('#page-analytics [data-action="series"][data-id="aruco-position"][data-series="1"]')
    b.until('a("[data-action=series][data-id=aruco-position]:nth-child(2)").getAttribute("aria-pressed")==="false"')
    b.size(980, 1000)
    b.until('getComputedStyle(a("[data-role=grid]")).getPropertyValue("--ana-columns").trim()==="2"')
    b.size(410, 900)
    b.until('getComputedStyle(a("[data-role=grid]")).getPropertyValue("--ana-columns").trim()==="1"')
    b.click('#page-analytics [data-action="zoom-in"]')
    b.until('a("[data-action=follow]").getAttribute("aria-pressed")==="false"')
    b.click('#page-analytics [data-action="zoom-out"]')
    b.click('#page-analytics [data-action="follow"]')
    b.click('#sidebarToggle')
    b.click('#sidebarToggle')
    assert b.js('return a(".ana-grid").scrollWidth<=a(".ana-grid").clientWidth+1')
    b.size(1560, 1300)
    b.click('#page-analytics [data-action="table"]')
    b.until('canvasCount()===0 && a("tbody tr") && a("thead").textContent.includes("Provenance")')
    b.screenshot(screenshots / 'analytics-table-dark.png')
    b.click('#page-analytics [data-action="table-page"]:not([disabled])')
    b.until('a(".ana-table-nav .ana-muted").textContent.startsWith("2 /")')

    b.click('#page-analytics [data-action="recorded"]')
    b.until('a("[data-role=windowInfo]").textContent.includes("1000 rows")')
    b.click('#page-analytics [data-action="next-window"]')
    b.until('a("[data-role=windowInfo]").textContent.startsWith("Window 2") && !a("[data-action=previous-window]").disabled')
    b.click('#page-analytics [data-action="previous-window"]')
    b.until('a("[data-role=windowInfo]").textContent.startsWith("Window 1") && !a("[data-action=next-window]").disabled')
    recording_id = b.js('return a("[data-role=recordings]").value')
    prefix = f'{url}api/analytics/recordings/{recording_id}'
    chart_fields = {
        'pallet-lateral': ('pallet_status', ['lateral_cm']),
        'pallet-yaw': ('pallet_status', ['yaw_deg']),
        'aruco-position': ('aruco_comparison', ['delta_x_cm', 'delta_y_cm', 'xy_cm']),
        'aruco-yaw': ('aruco_comparison', ['yaw_deg']),
        'map-translation': ('map_odom_tf', ['delta_x_cm', 'delta_y_cm', 'xy_cm']),
        'map-yaw': ('map_odom_tf', ['yaw_deg']),
    }
    checked = {}
    for chart, (source, fields) in chart_fields.items():
        stamp, values = b.js('const cells=a(`[data-table="${arguments[0]}"] tbody tr`).cells;'
                             r'const stamp=cells[0].title.match(/Monotonic receipt: (\d+) ns/)[1];'
                             'return [stamp,[...cells].slice(1,1+arguments[1]).map(c=>c.textContent)]',
                             chart, len(fields))
        row = http_json(prefix + f'/samples?source={source}&start_ns={stamp}&end_ns={stamp}')['items'][0]
        expected = [(row['values'] or {}).get(field) for field in fields]
        assert [None if value == '—' else float(value) for value in values] == expected, (chart, row)
        checked[row['cursor']] = row
    b.js('window.realFetch=fetch; window.fetch=(url,opts)=>String(url).includes("/export.csv")'
         '?Promise.resolve(new Response(JSON.stringify({detail:"fixture export limit"}),{status:413})):realFetch(url,opts);')
    b.click('#page-analytics [data-action="csv"]')
    b.until('a("[data-role=notice]").textContent.includes("Zoom in to a shorter time range")')
    b.js('window.fetch=realFetch')
    b.click('#page-analytics [data-action="csv"]')
    csv_file = wait_for(lambda: [path for path in downloads.glob('*.csv') if path.stat().st_size > 0]
                       if not list(downloads.glob('*.part')) else [], 'CSV download')[0]
    with csv_file.open(newline='') as stream:
        exported = {payload['cursor']: payload for row in csv.DictReader(stream) if row['record_type'] == 'sample'
                    for payload in [json.loads(row['payload_json'])]}
    for cursor, row in checked.items():
        assert exported.get(cursor) == row, ('CSV payload mismatch', cursor, row['source'])
    if b.js('return !a("[data-action=xlsx]").disabled'):
        b.click('#page-analytics [data-action="xlsx"]')
        wait_for(lambda: list(downloads.glob('*.xlsx')), 'XLSX download')
    b.click('#page-analytics [data-action="png-all"]')
    wait_for(lambda: list(downloads.glob('*standard-2x.png')), 'Standard PNG download')
    b.js('a("[data-role=preset]").value="publication"; a("[data-role=resolution]").value="3";')
    b.click('#page-analytics [data-action="charts"]')
    b.until('canvasCount()===6')
    b.click('#page-analytics [data-action="png-one"][data-id="pallet-lateral"]')
    publication = wait_for(lambda: list(downloads.glob('*publication-3x.png')), 'Publication PNG download')[0]
    assert struct.unpack('>II', publication.read_bytes()[16:24]) == (2712, 1512)

    b.click('#page-analytics [data-action="live"]')
    b.until('transportMessages.at(-1).type==="analytics.subscribe"')
    b.js('window.beforeReconnect=transportMessages.length; window.oldSocket=testSocket; testSocket.close(1000)')
    b.until('transportMessages.length>beforeReconnect && testSocket!==oldSocket && transportMessages.at(-1).after>0',
            'reconnect resumes from the applied cursor on the shared transport')
    b.click('#page-analytics [data-action="start"]')
    b.until('a("[data-role=recordStatus]").textContent.startsWith("Recording ·")')
    recording_id = recorder.recording_status()['current']['id']
    b.click('[data-page="overview"]')
    b.until('transportMessages.at(-1).type==="analytics.unsubscribe" && canvasCount()===0')
    assert recorder.recording_status()['current']['id'] == recording_id
    replay(recorder.collector, ROS_ORIGIN + 900_000_000_000)
    b.click('[data-page="analytics"]')
    b.until('transportMessages.at(-1).type==="analytics.subscribe" && transportMessages.at(-1).after>0')
    b.click('#page-analytics [data-action="stop"]')
    b.until('a("[data-role=recordStatus]").textContent.includes("flushing")')
    b.until('a("[data-role=recordStatus]").textContent.includes("completed")')
    assert recorder.recording_status()['last']['sample_count'] > 0
    for page in ['slam', 'navigation', 'map', 'system', 'overview']:
        b.click(f'[data-page="{page}"]')
        b.until(f'document.querySelector("#page-{page}").classList.contains("active") && canvasCount()===0')
        b.click('[data-page="analytics"]')
        b.until('canvasCount()===6')
    b.click('[data-page="navigation"]')
    b.js('window.fixtureMessage=msg=>testSocket.dispatchEvent(new MessageEvent("message",{data:JSON.stringify(msg)}));'
         'fixtureMessage({type:"nav_state",state:"IDLE",nav2_running:true,process_owned:true,nav2_ready:true,op_mode:"AUTO"});'
         'fixtureMessage({type:"system_status",mission_supervisor:{state:"PICKING",run_id:"phase5",revision:1,elapsed_s:3}});')
    b.until('window.getMissionOwner().status.state==="PICKING" && /Picking/i.test(document.getElementById("missionStateBadge").textContent)')
    b.js('fixtureMessage({type:"system_status",mission_supervisor:{state:"RECOVERY",run_id:"phase5",revision:2,'
         'elapsed_s:4,stop_confirmed:true,resume_available:true}});')
    b.until('window.getMissionOwner().status.state==="RECOVERY" && !document.getElementById("btnRecoveryMission").disabled')
    b.js('fixtureMessage({type:"system_status",mission_supervisor:{state:"RECOVERY",run_id:"phase5",revision:3,'
         'elapsed_s:4,stop_confirmed:true,resume_available:false}});')
    b.until('document.getElementById("btnRecoveryMission").disabled')
    b.click('[data-page="analytics"]')
    b.until('canvasCount()===6')
    b.js('performance.clearMeasures("analytics.render")')
    collector = recorder.collector
    for i in range(25):
        stamp = ROS_ORIGIN + (1_010_000 + 200 * i) * 1_000_000
        received = ReceiveTime(stamp, time.monotonic_ns(), 'fixture')
        for source, value in [(Source.PALLET, PalletError(i / 10, -i / 5)),
                              (Source.COMPARISON, LocalizationDifference(i / 10, 1, math.hypot(i / 10, 1), -i / 5)),
                              (Source.MAP_ODOM, LocalizationDifference(i / 10, 1, math.hypot(i / 10, 1), -i / 5))]:
            collector._sample(source, '/fixture', received, Validity.UNVERIFIED, source_stamp_ns=stamp, values=value)
        time.sleep(.22)
    timings = b.js('const a=performance.getEntriesByName("analytics.render").map(x=>x.duration).sort((a,b)=>a-b);'
                   'return {count:a.length,p50:a[Math.floor(a.length*.50)],p95:a[Math.floor(a.length*.95)]}')
    assert timings['count'] >= 12, timings
    print('Firefox 6-chart replay render timings (ms):', timings)
    b.click('#page-analytics [data-action="clear"]')
    b.until('a(".ana-card-meta").textContent.includes("Waiting")')
    assert b.js('return analyticsErrors') == [], b.js('return analyticsErrors')
    b.command('/refresh', {})
    b.click('[data-page="analytics"]')
    b.until('document.querySelector("#page-analytics").dataset.theme==="dark" && document.querySelectorAll("#page-analytics canvas").length===6')
    print('Firefox offline Analytics end-to-end workflow passed.')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('screenshots', type=Path)
    parser.add_argument('--driver', default=shutil.which('geckodriver') or '/snap/bin/geckodriver')
    parser.add_argument('--installed', action='store_true', help='Serve the assets resolved by ament')
    parser.add_argument('--dpr', type=int, choices=(1, 2), default=1)
    options = parser.parse_args()
    options.screenshots.mkdir(parents=True, exist_ok=True)
    # A shared profile directory that snap Firefox and geckodriver can both reach.
    with TemporaryDirectory(prefix='amr-analytics-browser-', dir=Path.cwd()) as work:
        root = Path(work)
        downloads = root / 'downloads'
        downloads.mkdir()
        recorder = new_recorder(root / 'db', wait_s=.08, queue_capacity=8192)
        recorder.launch()
        assert recorder.wait_ready()
        record = recorder.start()
        seed(recorder)
        recorder.stop(record['id'])
        wait_for(lambda: recorder.recording_status()['last'], 'seed recording flushed')
        finish = recorder.store.finish

        def slow_finish(*args):
            time.sleep(.85)
            return finish(*args)

        recorder.store.finish = slow_finish
        share = nullcontext() if options.installed else patch(
            'amr_web.web_server.get_package_share_directory', return_value=str(WEB_ROOT))
        with share, \
                patch('amr_web.web_server._HISTORY_OK', False):
            app = create_app(StateBridge(), WebSocketManager(), analytics=recorder)
            port, driver_port = free_port(), free_port()
            server = uvicorn.Server(uvicorn.Config(app, host='127.0.0.1', port=port, log_level='error'))
            thread = Thread(target=server.run, daemon=True)
            thread.start()
            log = root / 'geckodriver.log'
            with log.open('w') as output:
                env = dict(os.environ, MOZ_HEADLESS_WIDTH=str(1700 * options.dpr),
                           MOZ_HEADLESS_HEIGHT=str(1440 * options.dpr))
                driver = subprocess.Popen([options.driver, '--port', str(driver_port), '--profile-root', work],
                                          stdout=output, stderr=subprocess.STDOUT, env=env)
            base = f'http://127.0.0.1:{driver_port}'
            browser = None
            try:
                wait_for(lambda: http_json(base + '/status'), 'geckodriver ready')
                browser = Firefox(base, work, downloads, options.dpr)
                exercise(browser, f'http://127.0.0.1:{port}/', options.screenshots, downloads, recorder)
                assert browser.js('return window.devicePixelRatio') == options.dpr
                assert browser.js('const c=document.querySelector("#page-analytics canvas"); '
                                  'return Math.abs(c.width / c.getBoundingClientRect().width - devicePixelRatio)') < .02
                for png in downloads.glob('*.png'):
                    shutil.copy(png, options.screenshots / png.name)
            except Exception:
                if browser:
                    browser.screenshot(options.screenshots / 'debug.png')
                    print('Browser errors:', browser.js('return window.analyticsErrors'))
                print(log.read_text()[-3500:])
                raise
            finally:
                if browser:
                    browser.command('', method='DELETE')
                driver.terminate()
                driver.wait(timeout=10)
                server.should_exit = True
                thread.join(timeout=10)


if __name__ == '__main__':
    main()
