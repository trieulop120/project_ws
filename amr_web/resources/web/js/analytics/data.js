const root = '/api/analytics';
const windowSize = 1000;

export class ApiError extends Error {
    constructor(status, payload) {
        super(typeof payload?.detail === 'string' ? payload.detail : payload?.reason || `Analytics request failed (HTTP ${status})`);
        this.status = status;
    }
}

async function request(path, {params, signal, method = 'GET', headers, file = false} = {}) {
    const query = new URLSearchParams(Object.entries(params ?? {}).filter(([, value]) => value != null)).toString();
    const response = await fetch(root + path + (query ? '?' + query : ''), {method, headers, signal, cache: 'no-store'});
    if (!response.ok) throw new ApiError(response.status, await response.json().catch(() => null));
    return file ? response.blob() : response.json();
}

export const api = {
    status: signal => request('/status', {signal}),
    recordingStatus: signal => request('/recordings/status', {signal}),
    start: key => request('/recordings/start', {method: 'POST', headers: {'Idempotency-Key': key}}),
    stop: id => request(`/recordings/${encodeURIComponent(id)}/stop`, {method: 'POST'}),
    recordings: (before, signal) => request('/recordings', {params: {before, limit: 50}, signal}),
    detail: (id, signal) => request(`/recordings/${encodeURIComponent(id)}`, {signal}),
    live: (stream_id, after, signal) => request('/live', {params: {after, stream_id, limit: 768}, signal}),
    file: (id, format, bounds, signal) => request(`/recordings/${encodeURIComponent(id)}/export.${format}`, {
        params: {...bounds, max_rows: 20000}, file: true, signal,
    }),
};

export async function recordingWindow(id, after, signal) {
    const prefix = `/recordings/${encodeURIComponent(id)}`;
    const options = {params: {after, limit: windowSize}, signal};
    const [samples, events] = await Promise.all([request(prefix + '/samples', options), request(prefix + '/events', options)]);
    const merged = [...samples.items.map(data => ({kind: 'sample', cursor: data.cursor, data})),
        ...events.items.map(data => ({kind: 'event', cursor: data.cursor, data}))].sort((a, b) => a.cursor - b.cursor);
    const items = merged.slice(0, windowSize);
    const next = merged.length > items.length || samples.next_after !== null || events.next_after !== null
        ? items.at(-1)?.cursor ?? null : null;
    const breaks = new Set();
    let previous = after || items[0]?.cursor - 1;
    for (const item of items) {
        if (item.cursor > previous + 1) breaks.add(item.cursor);
        previous = item.cursor;
    }
    return {items, next, breaks};
}

export function idempotencyKey() {
    const bytes = crypto.getRandomValues(new Uint8Array(16));
    bytes[6] = (bytes[6] & 15) | 64;
    bytes[8] = (bytes[8] & 63) | 128;
    const hex = Array.from(bytes, b => b.toString(16).padStart(2, '0')).join('');
    return [hex.slice(0, 8), hex.slice(8, 12), hex.slice(12, 16), hex.slice(16, 20), hex.slice(20)].join('-');
}

export function element(tag, className, text) {
    const node = document.createElement(tag);
    if (className) node.className = className;
    if (text !== undefined) node.textContent = text;
    return node;
}

export function download(blob, name) {
    const url = URL.createObjectURL(blob);
    const link = element('a');
    link.href = url;
    link.download = name;
    document.body.append(link);
    link.click();
    link.remove();
    setTimeout(() => URL.revokeObjectURL(url), 3000);
}
