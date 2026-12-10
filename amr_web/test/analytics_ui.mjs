/* Run with gjs -m src/amr_web/test/analytics_ui.mjs. Synthetic fixtures only. */
import GLib from 'gi://GLib';
import {CHARTS, DEFAULT_SELECTION, LiveWindow, chartSource, clockWindows, columnsFor,
    nearestPoint, plotModel, preferences, parseNs, rangeFor, secondsBetween} from '../resources/web/js/analytics/model.js';

let passed = 0;
const assert = (condition, detail) => { if (!condition) throw new Error(detail || 'Assertion failed'); };
const equal = (got, want) => assert(JSON.stringify(got) === JSON.stringify(want),
    `Expected ${JSON.stringify(want)}, got ${JSON.stringify(got)}`);
function test(name, run) {
    run();
    passed++;
    print('PASS ' + name);
}
const origin = 1796000000000000017n;
function sample(cursor, time, values, options = {}) {
    const {source = 'pallet_status', domain = 'system', stamp = time, validity = 'verified', ...extra} = options;
    const wire = t => (origin + BigInt(Math.round(t * 1e9))).toString();
    return {kind: 'sample', cursor, data: {source, validity,
        received: {ros_ns: wire(time), monotonic_ns: String(cursor), clock_domain: domain},
        source_stamp_ns: wire(stamp), values, segment: 0, ...extra}};
}
function modelFor(chart, items, range = [-1, 20], budget = 1400, breaks) {
    const {rows} = clockWindows(items, breaks)[0];
    return plotModel(CHARTS[chart], chartSource(CHARTS[chart], rows), range, budget);
}

test('precise integer nanoseconds and source/TF time basis', () => {
    equal(secondsBetween(parseNs(String(origin + 1n)), origin), 1e-9);
    equal(parseNs('1.0'), null);
    equal(parseNs(1796000000000000017), null);
    const rows = clockWindows([sample(1, 0, {}, {stamp: -.125}),
        sample(2, .25, {}, {source: 'map_odom_tf', stamp: 1.125})])[0].rows;
    equal(rows.map(row => row.x), [-.125, .25]);
    assert(rows[1].stamp !== parseNs(rows[1].d.source_stamp_ns));
});
test('clock domains and clock rollback separate the timeline', () => {
    const groups = clockWindows([sample(1, 0, {}), sample(2, 1, {}),
        sample(3, 2, {}, {domain: 'sim'}), sample(4, 1, {}, {domain: 'sim'}),
        sample(5, 3, {}), sample(6, 4, {})]);
    equal(groups.map(group => [group.domain, group.rows.map(row => row.x)]),
        [['system', [0, 1]], ['sim', [0]], ['sim', [0]], ['system', [0, 1]]]);
});
test('future-dated TF epoch markers align with the sample ROS receipt', () => {
    const tf = sample(2, 1, {yaw_deg: 0}, {source: 'map_odom_tf', stamp: 1.875});
    const event = {kind: 'event', cursor: 1, data: {kind: 'localization_epoch_started',
        received: tf.data.received, source_stamp_ns: tf.data.source_stamp_ns}};
    const chart = modelFor(5, [event, tf]);
    equal(chart.marks[0].x, chart.raw[0].x);
    equal(chart.marks[0].d.source_stamp_ns, String(origin + 1875000000n));
});
test('the live origin survives rolling eviction without shifting x', () => {
    const origins = new Map();
    const a = sample(1, 0, {}), b = sample(2, 1, {}), c = sample(3, 2, {});
    clockWindows([a, b], new Set(), origins);
    const [group] = clockWindows([b, c], new Set(), origins);
    equal(group.rows.map(row => row.x), [1, 2]);
});
test('live overlap, cursor gap, reconnect, clear and stream restart', () => {
    const window = new LiveWindow(4);
    function apply(stream_id, after, head_cursor, cursors, reason) {
        window.apply({stream_id, after, head_cursor, gap: reason ? {reason} : null,
            items: cursors.map(cursor => sample(cursor, cursor, {}))});
    }
    apply('a', 10, 19, [11, 12]);
    apply('a', 11, 19, [12, 13]);
    equal(window.items.map(item => item.cursor), [11, 12, 13]);
    apply('a', 17, 19, [18, 19], 'cursor_evicted');
    equal([...window.breaks], [18]);
    equal(window.items.map(item => item.cursor), [12, 13, 18, 19]);
    window.clear();
    apply('a', 17, 19, [18, 19], 'cursor_evicted');
    equal(window.items, []);
    apply('b', 30, 32, [31, 32], 'stream_reset');
    equal(window.gap, 'stream_reset');
    equal(window.items.map(item => item.cursor), [31, 32]);
    apply('b', 1, 2, [2], 'cursor_ahead');
    equal(window.head, 2);
    equal(window.items.map(item => item.cursor), [2]);
});
test('invalid samples and cursor gaps break lines without replacing null', () => {
    const items = [sample(1, 0, {lateral_cm: -2}), sample(2, 1, {lateral_cm: 99}, {validity: 'invalid'}),
        sample(3, 2, {lateral_cm: 3}), sample(8, 3, {lateral_cm: 8})];
    const chart = modelFor(0, items, [-1, 10], 1400, new Set([8]));
    equal(chart.data[1], [-2, null, 3, null, 8]);
    equal(nearestPoint(chart.raw, 2.9, .6), null);
    equal(nearestPoint(chart.raw, 4, .6), null);
    equal(nearestPoint(chart.raw, 1, .6).d.validity, 'invalid');
    equal(chart.invalidCount, 1);
});
test('an invalid source stamp cannot extend the ROS plotting window', () => {
    const items = [sample(1, 0, {yaw_deg: 1}),
        sample(2, 1, {yaw_deg: 2}, {validity: 'invalid', stamp: 100, reason: 'future_stamp'}),
        sample(3, 2, {yaw_deg: 3}, {validity: 'unverified'})];
    const chart = modelFor(1, items);
    equal(chart.data, [[0, 1, 2], [1, null, 3]]);
});
test('wrap boundary, target revision, segment and epoch are separate runs', () => {
    const items = [
        sample(1, 0, {yaw_deg: 178}, {target_revision: 1, localization_epoch_id: 'a'}),
        sample(2, 1, {yaw_deg: -179}, {target_revision: 1, localization_epoch_id: 'a'}),
        sample(3, 2, {yaw_deg: -179}, {target_revision: 2, localization_epoch_id: 'a'}),
        sample(4, 3, {yaw_deg: -177}, {target_revision: 2, localization_epoch_id: 'b'}),
        sample(5, 4, {yaw_deg: -176}, {target_revision: 2, localization_epoch_id: 'b', segment: 1}),
    ];
    equal(modelFor(1, items).data[1], [178, null, -179, null, -179, null, -177, null, -176]);
});
test('GATE acceptance and LOCK abort use phase-specific metadata', () => {
    const thresholds = {gate_acceptance: {lateral_cm: 2.12, yaw_deg: 3.8}, lock_abort: {lateral_cm: 5.41, yaw_deg: 8.2}};
    const items = [sample(1, 0, {lateral_cm: 1, yaw_deg: 1}, {phase: 'GATE', thresholds}),
        sample(2, 1, {lateral_cm: 0, yaw_deg: 0}, {phase: 'GATE', thresholds}),
        sample(3, 2, {lateral_cm: 4, yaw_deg: 7}, {phase: 'LOCK', thresholds}),
        sample(4, 3, {lateral_cm: 1, yaw_deg: 1}, {phase: 'LOCK'}),
        sample(5, 4, {lateral_cm: 2, yaw_deg: 2}, {phase: 'RECOVERY', thresholds})];
    const lateral = modelFor(0, items);
    equal(lateral.thresholds.map(t => [t.key, t.value, t.start, t.end]),
        [['gate_acceptance', 2.12, 0, 2], ['lock_abort', 5.41, 2, 3]]);
    assert(lateral.y[1] > 5.41);
    equal(modelFor(1, items).thresholds.map(t => t.value), [3.8, 8.2]);
});
test('map variation preserves backend baseline and unverified provenance', () => {
    const baseline = {x_m: .7, tf_stamp_ns: String(origin - 500n)};
    const chart = modelFor(4, [sample(901, 40, {delta_x_cm: 7, delta_y_cm: -2, xy_cm: 7.28},
        {source: 'map_odom_tf', validity: 'unverified', baseline})]);
    equal(chart.data.slice(1).map(data => data[0]), [7, -2, 7.28]);
    equal(chart.raw[0].d.baseline, baseline);
    equal([...chart.qualities], ['unverified']);
});
test('decimation preserves crossings between opposite signed thresholds', () => {
    const thresholds = {gate_acceptance: {lateral_cm: 3}};
    const values = [0, -15, -5, 5, -6, 6, 15, 0];
    const items = values.map((lateral_cm, i) => sample(i + 1, i, {lateral_cm}, {phase: 'GATE', thresholds}));
    equal(modelFor(0, items, [0, 7], 4).data[1], values);
});
test('request, ACK, timeout and marker loss remain distinct', () => {
    const first = sample(1, 0, {yaw_deg: 4}, {source: 'aruco_comparison'});
    const items = [first, ...['aruco_anchor_sent', 'aruco_amcl_ack', 'aruco_amcl_ack_timeout'].map((kind, index) => {
        const {data} = sample(index + 2, index + 1, {});
        return {cursor: index + 2, kind: 'event', data: {received: data.received, kind}};
    }), sample(5, 4, {}, {source: 'aruco_comparison', validity: 'invalid', reason: 'marker_lost'})];
    equal(modelFor(3, items).marks.map(m => m.label), ['Correction requested', 'Correction ACK', 'Correction timeout', 'Marker lost']);
});
test('min/max, first/last and null breaks survive display decimation', () => {
    const input = Array.from({length: 2100}, (_, i) => sample(i + 1, i / 200,
        {lateral_cm: i === 199 ? 95 : i === 500 ? -86 : 2}, {validity: i === 777 ? 'invalid' : 'verified'}));
    const model = modelFor(0, input, [0, 11], 100);
    assert(model.data[0].length < 120);
    assert(model.data[1].includes(95) && model.data[1].includes(-86) && model.data[1].includes(null));
    equal([model.data[1][0], model.data[1].at(-1)], [2, 2]);
    equal(model.raw.length, 2100);
});
test('empty chart and validated versioned preferences', () => {
    equal(rangeFor([]), [0, 10]);
    equal(modelFor(0, [sample(1, 0, null, {validity: 'invalid'})]).data[1], [null]);
    equal(preferences(null).selected, DEFAULT_SELECTION);
    equal(preferences({version: 1, order: ['map-yaw', 'bogus', 'map-yaw'], selected: ['map-yaw'], theme: 'dark'}).order[0], 'map-yaw');
    equal([columnsFor(1180, 6), columnsFor(1180, 4), columnsFor(800, 5), columnsFor(390, 2)], [3, 2, 2, 1]);
});

const replay = Array.from({length: 8192}, (_, i) => {
    const source = ['pallet_status', 'aruco_comparison', 'map_odom_tf'][i % 3];
    const v = Math.sin(i / 12);
    return sample(i + 1, i / 100, {lateral_cm: v, yaw_deg: v * 10, delta_x_cm: v, delta_y_cm: -v, xy_cm: Math.abs(v)}, {source});
});
const timings = [];
for (let i = 0; i < 30; i++) {
    const start = GLib.get_monotonic_time();
    const [group] = clockWindows(replay);
    const range = rangeFor(group.rows);
    for (const chart of CHARTS) plotModel(chart, chartSource(chart, group.rows), range, 1400);
    timings.push((GLib.get_monotonic_time() - start) / 1000);
}
timings.sort((a, b) => a - b);
print(`${passed} UI model tests passed. Synthetic 8,192-row, 6-chart preparation p50 ${timings[15].toFixed(1)} ms, p95 ${timings[28].toFixed(1)} ms.`);
