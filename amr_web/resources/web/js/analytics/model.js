const series = (field, label, color, dash = []) => ({field, label, color, dash});
const lateral = series('lateral_cm', 'Lateral error', 'x');
const yaw = label => series('yaw_deg', label, 'yaw');
const position = label => [series('delta_x_cm', 'Delta X', 'x'), series('delta_y_cm', 'Delta Y', 'y', [7, 4]),
    series('xy_cm', label, 'magnitude', [2, 3])];

export const CHARTS = [
    {id: 'pallet-lateral', title: 'Pallet Lateral Error', source: 'pallet_status', axis: 'Lateral error (cm)', unit: 'cm', series: [lateral], thresholds: true, tolerance: .65},
    {id: 'pallet-yaw', title: 'Pallet Yaw Error', source: 'pallet_status', axis: 'Yaw error (deg)', unit: 'deg', series: [yaw('Yaw error')], thresholds: true, wrap: true, tolerance: .65},
    {id: 'aruco-position', title: 'ArUco–AMCL Position Difference', source: 'aruco_comparison', axis: 'Position difference (cm)', unit: 'cm', series: position('XY discrepancy'), tolerance: .30},
    {id: 'aruco-yaw', title: 'ArUco–AMCL Yaw Difference', source: 'aruco_comparison', axis: 'Yaw difference (deg)', unit: 'deg', series: [yaw('Yaw difference')], wrap: true, tolerance: .30},
    {id: 'map-translation', title: 'Map–Odom Translation Variation', source: 'map_odom_tf', axis: 'Translation variation (cm)', unit: 'cm', series: position('XY variation magnitude'), tolerance: .30},
    {id: 'map-yaw', title: 'Map–Odom Yaw Variation', source: 'map_odom_tf', axis: 'Yaw variation (deg)', unit: 'deg', series: [yaw('Yaw variation')], wrap: true, tolerance: .30},
];
export const DEFAULT_ORDER = CHARTS.map(chart => chart.id);
export const DEFAULT_SELECTION = DEFAULT_ORDER.slice(0, 4);
export const PREF_KEY = 'amr.analytics.preferences.v1';
export const SOURCE_CONTEXT = {
    pallet_status: 'Signed controller error in its active target frame. Time uses the controller evaluation stamp when provided.',
    aruco_comparison: 'ArUco minus AMCL-attributed TF in map coordinates, using the image stamp. XY discrepancy is the separation between estimates.',
    map_odom_tf: 'Changes relative to the stored localization epoch baseline in map coordinates. Time uses ROS receipt; the original TF stamp is retained.',
};

export function preferences(value) {
    if (value?.version !== 1) value = null;
    const known = values => Array.isArray(values) ? [...new Set(values.filter(id => DEFAULT_ORDER.includes(id)))] : [];
    const order = known(value?.order);
    const selected = known(value?.selected);
    return {version: 1, order: [...order, ...DEFAULT_ORDER.filter(id => !order.includes(id))],
        selected: selected.length ? selected : [...DEFAULT_SELECTION], theme: value?.theme === 'dark' ? 'dark' : 'light'};
}

export function columnsFor(width, count) {
    const fit = Math.max(1, Math.floor((width + 12) / (360 + 12)));
    return Math.min(fit, count < 3 ? count : count === 4 ? 2 : 3);
}

export function parseNs(value) {
    return typeof value === 'string' && /^\d{1,19}$/.test(value) ? BigInt(value) : null;
}

export const secondsBetween = (stamp, origin) => Number(stamp - origin) / 1e9;
export const finite = value => typeof value === 'number' && Number.isFinite(value);

export class LiveWindow {
    constructor(capacity = 8192) {
        this.capacity = capacity;
        this.clearStream();
    }

    clearStream() {
        this.stream = null;
        this.cursor = null;
        this.head = 0;
        this.items = [];
        this.breaks = new Set();
        this.gap = null;
    }

    apply(batch) {
        if (typeof batch.stream_id !== 'string' || !Array.isArray(batch.items)) return false;
        const firstBatch = this.stream === null;
        const changedStream = !firstBatch && batch.stream_id !== this.stream;
        if (changedStream) this.clearStream();
        this.stream = batch.stream_id;
        const head = Number.isSafeInteger(batch.head_cursor) ? batch.head_cursor : 0;
        const cursorAhead = batch.gap?.reason === 'cursor_ahead' && batch.after < this.cursor && this.cursor > head;
        this.head = cursorAhead ? head : Math.max(this.head, head);
        let cursor = this.cursor ?? batch.after ?? 0;
        // A second transport can replay an already applied gap; its effects are idempotent.
        if (changedStream || cursorAhead) {
            this.items = [];
            this.breaks.clear();
            this.gap = batch.gap?.reason || 'stream_reset';
            cursor = batch.after ?? 0;
        }
        if (firstBatch && batch.gap) this.gap = batch.gap.reason;
        if (batch.after > cursor) {
            this.breaks.add(batch.after + 1);
            cursor = batch.after;
            this.gap = batch.gap?.reason || 'cursor_gap';
        }
        for (const item of batch.items) {
            if (!Number.isSafeInteger(item.cursor) || item.cursor <= cursor || !item.data) continue;
            if (item.cursor > cursor + 1) {
                this.breaks.add(item.cursor);
                this.gap = 'cursor_gap';
            }
            this.items.push(item);
            cursor = item.cursor;
        }
        if (this.items.length > this.capacity) this.items.splice(0, this.items.length - this.capacity);
        const first = this.items[0]?.cursor ?? cursor;
        for (const boundary of this.breaks) if (boundary < first) this.breaks.delete(boundary);
        this.cursor = cursor;
        return true;
    }

    clear() {
        this.items = [];
        this.breaks.clear();
        this.gap = null;
        if (this.stream !== null) this.cursor = Math.max(this.cursor ?? 0, this.head);
    }
}

export function clockWindows(items, breaks = new Set(), origins = new Map()) {
    const groups = [];
    let current, previous, gap = 0;
    for (const item of items) {
        const d = item.data;
        const received = parseNs(d.received?.ros_ns);
        const monotonic = parseNs(d.received?.monotonic_ns);
        if (breaks.has(item.cursor)) gap += 1;
        const domain = d.received?.clock_domain || 'unknown';
        if (!current || current.domain !== domain || (previous !== null && received !== null && received < previous)) {
            const key = `${domain}:${item.cursor}`;
            // Keep the session origin fixed as a live ring evicts its earliest rows.
            const earlier = [...origins.values()].reverse().find(entry => entry.domain === domain &&
                entry.start <= item.cursor && item.cursor <= entry.end + 1 && entry.origin !== null &&
                (received === null || received >= (item.cursor > entry.end ? entry.lastReceived ?? entry.origin : entry.origin)));
            current = {key: earlier?.key ?? key, start: item.cursor, end: item.cursor,
                domain, origin: earlier?.origin ?? received, rows: []};
            groups.push(current);
            previous = null;
        }
        if (current.origin === null && received !== null) current.origin = received;
        current.end = item.cursor;
        const sourceStamp = parseNs(d.source_stamp_ns);
        // The epoch-start event carries the same future-dated TF header as its first sample.
        const receiveTimed = d.source === 'map_odom_tf' || d.kind === 'localization_epoch_started' || d.validity === 'invalid';
        const stamp = receiveTimed ? received : sourceStamp ?? received;
        current.rows.push({cursor: item.cursor, kind: item.kind, d, gap, monotonic, stamp,
            x: stamp !== null && current.origin !== null ? secondsBetween(stamp, current.origin) : null});
        if (received !== null) current.lastReceived = previous = received;
    }
    origins.clear();
    for (const {rows, ...origin} of groups) origins.set(origin.key, origin);
    return groups;
}

const orderTime = (a, b) => a.x - b.x || a.cursor - b.cursor;
export function rangeFor(rows) {
    let lower = Infinity, upper = -Infinity;
    for (const row of rows) if (finite(row.x)) {
        lower = Math.min(lower, row.x);
        upper = Math.max(upper, row.x);
    }
    if (lower === Infinity) return [0, 10];
    if (upper - lower < 1) return [Math.min(0, lower), Math.max(1, upper + .25)];
    return [lower, upper + Math.min(.2, (upper - lower) * .03)];
}

export function lowerBound(rows, time) {
    let low = 0, high = rows.length;
    while (low < high) {
        const mid = (low + high) >>> 1;
        if (rows[mid].x < time) low = mid + 1;
        else high = mid;
    }
    return low;
}

const labels = {
    aruco_anchor_sent: 'Correction requested', aruco_amcl_ack: 'Correction ACK',
    aruco_amcl_ack_timeout: 'Correction timeout', aruco_correction_rejected: 'Correction rejected',
    pallet_target_changed: 'Target revision', localization_epoch_started: 'Localization epoch',
};

export function eventLabel(d) {
    if (d.kind === 'pallet_target_changed' && d.detail) return `Target revision ${d.detail}`;
    return labels[d.kind] || d.detail || String(d.kind || '').replaceAll('_', ' ');
}

function annotations(def, raw, events) {
    const marks = [];
    for (const event of events) {
        const d = event.d;
        const correction = d.kind?.startsWith('aruco_');
        let label;
        if (def.source === 'pallet_status') {
            if (d.kind === 'pallet_phase_transition' || d.kind === 'pallet_target_changed') label = eventLabel(d);
            else if (d.kind === 'pallet_status_changed' && /RECOVERY|RECOVERING|STOPPED/.test(d.detail ?? '')) label = 'Recovery';
            else if (d.kind === 'pallet_status_changed' && d.detail?.includes('GATE')) label = 'GATE';
            else if (d.kind === 'pallet_status_changed' && d.detail?.includes('LOCK')) label = 'LOCK';
        } else {
            if (correction && labels[d.kind]) label = eventLabel(d);
            if (def.source === 'map_odom_tf') {
                if (d.kind === 'localization_epoch_started') label = eventLabel(d);
                if (d.kind === 'localization_epoch_ended' && /discontinuity|reset|endpoint_changed/.test(d.detail ?? '')) label = 'Localization discontinuity';
                if (d.kind === 'navigation_context_changed' && d.navigation?.navigation_session_id) label = 'Nav2 session';
            }
        }
        if (label && finite(event.x)) marks.push({...event, label,
            mark: d.kind === 'aruco_amcl_ack' ? 'ack' : d.kind === 'aruco_anchor_sent' ? 'request' : 'event'});
    }
    if (def.source === 'aruco_comparison') for (const point of raw) {
        if (point.d.validity === 'invalid' && /no_marker|marker_lost/.test(`${point.d.state} ${point.d.reason}`))
            marks.push({...point, label: 'Marker lost', mark: 'event'});
    }
    return marks.sort(orderTime);
}

function contiguousKey(row) {
    const {d, gap} = row;
    return [gap, d.segment, d.localization_epoch_id, d.pallet_session_id, d.operation_id,
        d.producer_session_id, d.producer_segment_id, d.target_revision].join('/');
}

export function chartSource(def, rows) {
    const raw = [];
    let previous, run = 0;
    const all = rows.filter(row => row.kind === 'sample' && row.d.source === def.source);
    for (const row of all) {
        const usable = row.d.validity === 'verified' || row.d.validity === 'unverified';
        const values = def.series.map(({field}) => usable && finite(row.d.values?.[field]) ? row.d.values[field] : null);
        const valid = finite(row.x) && values.some(value => value !== null);
        const key = contiguousKey(row);
        if (previous && (!valid || !previous.valid || previous.key !== key || row.x < previous.x ||
            (def.wrap && Math.abs(previous.values[0] - values[0]) > 180))) run += 1;
        previous = {...row, values, valid, run, key};
        if (finite(row.x)) raw.push(previous);
    }
    raw.sort(orderTime);
    const events = annotations(def, raw, rows.filter(row => row.kind === 'event'));
    return {all, raw, events};
}

function limitAt(def, point) {
    if (!def.thresholds || !point?.valid || !['GATE', 'LOCK'].includes(point.d.phase)) return null;
    const key = point.d.phase === 'GATE' ? 'gate_acceptance' : 'lock_abort';
    const value = point.d.thresholds?.[key]?.[def.series[0].field];
    return finite(value) && value >= 0 ? {key, value} : null;
}

export function plotModel(def, source, range, budget = 1600, visible = def.series.map(() => true)) {
    const [min, max] = range;
    const raw = source.raw;
    const start = Math.max(0, lowerBound(raw, min) - 1);
    const end = Math.min(raw.length, lowerBound(raw, max) + 2);
    const windowRows = raw.slice(start, end);
    const marks = source.events.filter(event => event.x >= min && event.x <= max);
    const thresholds = [];
    let count = 0, invalidCount = 0, extent = 0;
    const keep = new Set();
    if (windowRows.length) { keep.add(0); keep.add(windowRows.length - 1); }
    const buckets = new Map();
    const bucketCount = Math.max(1, Math.floor(budget / (2 + def.series.length * 2)));
    let previous, previousLimit;
    const qualities = new Set();
    for (let i = 0; i < windowRows.length; i++) {
        const point = windowRows[i];
        const limit = limitAt(def, point);
        if (point.x >= min && point.x <= max) {
            if (point.valid) {
                count += 1;
                qualities.add(point.d.validity);
                point.values.forEach((value, index) => { if (visible[index] && value !== null) extent = Math.max(extent, Math.abs(value)); });
                if (limit) extent = Math.max(extent, limit.value);
            } else if (point.d.validity === 'invalid') invalidCount += 1;
        }
        if (previous) {
            if (point.run !== previous.run || limit?.key !== previousLimit?.key || limit?.value !== previousLimit?.value) {
                keep.add(i - 1); keep.add(i);
            }
            if (previousLimit && previous.run === point.run && point.valid) {
                const key = previousLimit.key, value = previousLimit.value;
                const a = previous.values[0], b = point.values[0];
                if ((a > value) !== (b > value) || (a < -value) !== (b < -value)) {
                    keep.add(i - 1); keep.add(i);
                }
                const tail = thresholds.at(-1);
                if (tail && tail.end === previous.x && tail.key === key && tail.value === value && tail.run === previous.run)
                    tail.end = point.x;
                else thresholds.push({start: previous.x, end: point.x, key, value, run: previous.run});
            }
        }
        if (limit) {
            const tail = thresholds.at(-1);
            if (tail?.end !== point.x || tail.key !== limit.key || tail.value !== limit.value || tail.run !== point.run)
                thresholds.push({start: point.x, end: point.x, ...limit, run: point.run});
        }
        previous = point;
        previousLimit = limit;
        const bin = Math.min(bucketCount - 1, Math.max(0, Math.floor((point.x - min) * bucketCount / (max - min))));
        if (!buckets.has(bin)) buckets.set(bin, {first: i, last: i, low: [], high: []});
        const bucket = buckets.get(bin);
        bucket.last = i;
        point.values.forEach((value, seriesIndex) => {
            if (value === null) return;
            const {low, high} = bucket;
            if (low[seriesIndex] === undefined || value < windowRows[low[seriesIndex]].values[seriesIndex]) low[seriesIndex] = i;
            if (high[seriesIndex] === undefined || value > windowRows[high[seriesIndex]].values[seriesIndex]) high[seriesIndex] = i;
        });
    }
    for (const bucket of buckets.values()) for (const i of [bucket.first, bucket.last, ...bucket.low, ...bucket.high])
        if (i !== undefined) keep.add(i);
    for (const mark of marks) {
        const i = lowerBound(windowRows, mark.x);
        if (i > 0) keep.add(i - 1);
        if (i < windowRows.length) keep.add(i);
    }
    const selected = windowRows.length <= budget ? windowRows : [...keep].sort((a, b) => a - b).map(i => windowRows[i]);
    const data = Array.from({length: def.series.length + 1}, () => []);
    let last;
    const add = (x, values) => { data[0].push(x); values.forEach((value, i) => data[i + 1].push(value)); };
    for (const point of selected) {
        if (last && point.x === last.x) {
            point.values.forEach((value, i) => { data[i + 1][data[0].length - 1] = last.run === point.run ? value : null; });
        } else {
            if (last && point.run !== last.run && last.valid && point.valid) {
                const middle = last.x + (point.x - last.x) / 2;
                if (middle > last.x && middle < point.x) add(middle, point.values.map(() => null));
            }
            add(point.x, point.values);
        }
        last = point;
    }
    extent = extent > 0 ? Math.max(extent * 1.12, .1) : 1;
    return {data, marks, thresholds, raw, count, invalidCount, qualities, y: [-extent, extent], range};
}

export function nearestPoint(rows, time, tolerance) {
    const i = lowerBound(rows, time);
    const right = rows[i], left = rows[i - 1];
    if (right?.x === time) return right;
    if (left && right && (!left.valid || !right.valid || left.run !== right.run)) return null;
    const nearest = right && (!left || right.x - time < time - left.x) ? right : left;
    return nearest && Math.abs(nearest.x - time) <= tolerance ? nearest : null;
}

export function sourceMessage(def, source, connected) {
    if (!connected) return 'Connection lost';
    const last = source.all.at(-1)?.d;
    if (source.raw.some(point => point.valid) && last?.validity !== 'invalid') return 'No valid samples in this window';
    if (def.source === 'pallet_status') return last ? 'No active pallet alignment' : 'Waiting for pallet alignment';
    if (def.source === 'aruco_comparison') {
        if (/marker_lost|marker_not_detected|no_marker/.test(`${last?.state} ${last?.reason}`)) return 'ArUco marker not visible';
        if (/disabled|mission_gate/.test(`${last?.state} ${last?.reason}`)) return 'ArUco detection disabled';
        if (/tf_unavailable|tf_context/.test(`${last?.state} ${last?.reason}`)) return 'No valid localization';
    }
    if (def.source === 'map_odom_tf' && last) return 'No valid localization';
    return last ? 'No valid samples in this window' : 'Source unavailable in this window';
}
