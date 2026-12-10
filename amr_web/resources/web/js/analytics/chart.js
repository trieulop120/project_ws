import {download, element} from './data.js';
import {nearestPoint, SOURCE_CONTEXT} from './model.js?v=1.0.1';

let library;
export function loadChartLibrary() {
    if (!library) {
        const url = new URL('../../vendor/uplot/uPlot.scoped.css', import.meta.url);
        const link = element('link');
        link.href = url;
        link.rel = 'stylesheet';
        const style = new Promise((resolve, reject) => {
            link.onload = resolve;
            link.onerror = () => reject(new Error('Chart styles unavailable'));
            document.head.append(link);
        });
        library = Promise.all([style, import('../../vendor/uplot/uPlot.esm.js')]).then(([, module]) => module.default)
            .catch(error => { link.remove(); library = null; throw error; });
    }
    return library;
}

const thresholdStyle = {
    gate_acceptance: {color: 'gate', dash: [6, 4], label: 'GATE acceptance'},
    lock_abort: {color: 'lock', dash: [9, 3, 2, 3], label: 'LOCK abort'},
};
const font = (size, factor, weight = '') => `${weight} ${size * factor}px system-ui, sans-serif`.trim();
const formatTick = v => String(Number(v.toPrecision(8)));

function segmentPaths(u, index, start, end) {
    const [times] = u.data;
    const values = u.data[index];
    const stroke = new Path2D();
    let drawing = false;
    for (let i = start; i <= end; i++) {
        if (values[i] == null) { drawing = false; continue; }
        const x = u.valToPos(times[i], 'x', true);
        const y = u.valToPos(values[i], 'y', true);
        if (drawing) stroke.lineTo(x, y);
        else stroke.moveTo(x, y);
        drawing = true;
    }
    // Independent subpaths avoid interpolating and then clipping across a gap.
    return {stroke, flags: 0};
}

function isolatedPoints(u, index, showAll) {
    if (showAll) return null;
    const values = u.data[index];
    const isolated = [];
    for (let i = 0; i < values.length; i++)
        if (values[i] != null && values[i - 1] == null && values[i + 1] == null) isolated.push(i);
    return isolated.length ? isolated : null;
}

function drawDecorations(u, ratio, state, publication) {
    const {model, theme} = state;
    const ctx = u.ctx;
    const left = u.bbox.left / ratio, top = u.bbox.top / ratio;
    const right = left + u.bbox.width / ratio, bottom = top + u.bbox.height / ratio;
    const x = v => u.valToPos(v, 'x', true) / ratio;
    const y = v => u.valToPos(v, 'y', true) / ratio;
    const line = (x1, y1, x2, y2, color, width, dash = []) => {
        ctx.lineWidth = width;
        ctx.strokeStyle = color;
        ctx.setLineDash(dash);
        ctx.beginPath();
        ctx.moveTo(x1, y1);
        ctx.lineTo(x2, y2);
        ctx.stroke();
    };
    ctx.save();
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.beginPath();
    ctx.rect(left, top, right - left, bottom - top);
    ctx.clip();
    if (model.count) line(left, y(0), right, y(0), theme.axis, 1, [4, 4]);
    for (const limit of model.thresholds) {
        const style = thresholdStyle[limit.key];
        if (limit.end < model.range[0] || limit.start > model.range[1]) continue;
        const a = x(Math.max(limit.start, model.range[0])), b = x(Math.min(limit.end, model.range[1]));
        for (const value of [-limit.value, limit.value]) {
            line(a, y(value), b === a ? b + 5 : b, y(value), theme[style.color], 1.25, style.dash);
        }
    }
    ctx.globalAlpha = publication ? .62 : .55;
    for (const mark of model.marks) {
        const markerX = x(mark.x);
        line(markerX, top, markerX, bottom, theme.mark, 1,
            mark.mark === 'ack' ? [] : mark.mark === 'request' ? [5, 3] : [2, 4]);
    }
    ctx.restore();

    if (!model.marks.length) return;
    ctx.save();
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.font = '11px system-ui, sans-serif';
    ctx.textBaseline = 'bottom';
    ctx.textAlign = 'left';
    ctx.fillStyle = theme.text;
    const groups = [];
    for (const mark of model.marks) {
        const px = x(mark.x);
        const tail = groups.at(-1);
        if (tail && px < tail.pixel + 108) tail.count++;
        else groups.push({pixel: px, label: mark.label, count: 1});
    }
    let position = left;
    for (const group of groups) {
        const start = Math.max(group.pixel + 3, position);
        const suffix = group.count > 1 ? ` +${group.count - 1}` : '';
        let label = group.label;
        const room = Math.min(135, right - start);
        if (room < 26) break;
        while (label.length > 1 && ctx.measureText(label + suffix).width > room) label = label.slice(0, -2) + '…';
        ctx.fillText(label + suffix, start, top - 3, room);
        position = start + ctx.measureText(label + suffix).width + 8;
    }
    ctx.restore();
}

function createPlot(U, host, def, width, height, state, factor = 1, publication = false) {
    const axis = {
        stroke: () => state.theme.axis,
        grid: {show: !publication, stroke: () => state.theme.grid, width: factor},
        ticks: {stroke: () => state.theme.axis, width: factor, size: 5 * factor},
        font: font(12, factor), labelFont: font(13, factor, '500'), labelSize: 19 * factor,
        gap: 4 * factor, values: (_, values) => values.map(formatTick),
    };
    const opts = {
        width: width * factor, height: height * factor,
        padding: [23, 18, 5, 5].map(value => value * factor),
        cursor: {show: false}, select: {show: false}, legend: {show: false},
        scales: {x: {time: false}, y: {auto: false}},
        axes: [{...axis, label: 'Time (s)', size: 28 * factor, space: 68 * factor},
            {...axis, label: def.axis, size: 53 * factor, space: 34 * factor}],
        series: [{}, ...def.series.map((s, i) => ({
            label: s.label, show: state.visible[i] !== false, spanGaps: false,
            width: 2 * factor, stroke: () => state.theme[s.color], dash: s.dash.map(d => d * factor),
            paths: segmentPaths,
            points: {size: 5 * factor, width: factor, fill: () => state.theme.canvas,
                show: (_, __, start, end) => end - start <= 45, filter: isolatedPoints},
        }))],
        hooks: {draw: [u => drawDecorations(u, U.pxRatio * factor, state, publication)]},
    };
    const plot = new U(opts, state.model.data, host);
    updatePlot(plot, state.model);
    return plot;
}

function updatePlot(plot, model) {
    plot.batch(() => {
        plot.setData(model.data, false);
        plot.setScale('x', {min: model.range[0], max: model.range[1]});
        plot.setScale('y', {min: model.y[0], max: model.y[1]});
        plot.redraw(false, true);
    });
}

const button = (text, action, id) => {
    const el = element('button', 'btn btn-secondary', text);
    el.type = 'button';
    el.dataset.action = action;
    el.dataset.id = id;
    return el;
};
function legendItems(def, model, visible) {
    const items = def.series.map((series, index) => ({...series, index, visible: visible[index] !== false}));
    for (const [key, style] of Object.entries(thresholdStyle)) if (model?.thresholds.some(item => item.key === key &&
        item.end >= model.range[0] && item.start <= model.range[1])) items.push({...style, visible: true});
    return items;
}

export class ChartCard {
    constructor(U, def, visible, handlers) {
        this.U = U;
        this.def = def;
        this.visible = visible;
        this.handlers = handlers;
        this.node = element('section', 'ana-card');
        this.node.dataset.chart = def.id;
        const header = element('div', 'ana-card-head');
        const actions = element('div', 'ana-card-actions');
        this.expand = button('Expand', 'expand', def.id);
        this.expand.setAttribute('aria-label', `Expand ${def.title}`);
        const exportButton = button('PNG', 'png-one', def.id);
        exportButton.setAttribute('aria-label', `Export ${def.title} as PNG`);
        actions.append(this.expand, exportButton);
        header.append(element('h3', null, def.title), actions);
        this.meta = element('div', 'ana-card-meta');
        this.meta.title = SOURCE_CONTEXT[def.source];
        this.host = element('div', 'ana-plot');
        this.legend = element('div', 'ana-legend');
        this.legend.setAttribute('aria-label', 'Series and thresholds');
        this.empty = element('div', 'ana-empty');
        this.emptyText = element('span');
        this.empty.append(this.emptyText);
        this.tooltip = element('div', 'ana-tooltip');
        this.tooltip.hidden = true;
        this.node.append(header, this.meta, this.host, this.legend);
        this.abort = new AbortController();
    }

    update(model, theme, emptyMessage, expanded) {
        this.state ??= {visible: this.visible};
        this.state.model = model;
        this.state.theme = theme;
        this.expand.hidden = expanded;
        const summary = model.count ? `${model.count} samples · ${[...model.qualities].join(' / ')}` : emptyMessage;
        this.meta.textContent = model.invalidCount ? `${summary} · ${model.invalidCount} invalid` : summary;
        if (!this.plot) {
            const width = Math.max(160, Math.floor(this.host.getBoundingClientRect().width));
            this.plot = createPlot(this.U, this.host, this.def, width, this.height(width, expanded), this.state);
            this.host.append(this.empty, this.tooltip);
            this.bind();
        } else updatePlot(this.plot, model);

        this.empty.hidden = !!model.count;
        this.emptyText.textContent = emptyMessage;
        const items = legendItems(this.def, model, this.visible);
        const key = items.map(item => item.label + item.visible).join();
        if (key !== this.legendKey) {
            const focused = this.legend.contains(document.activeElement) ? document.activeElement.dataset.series : undefined;
            this.legendKey = key;
            this.legend.replaceChildren(...items.map(item => {
                const entry = item.index === undefined ? element('span', 'ana-threshold-key')
                    : button('', 'series', this.def.id);
                const swatch = element('i', 'ana-legend-swatch');
                swatch.style.color = `var(--ana-${item.color})`;
                swatch.dataset.dash = item.dash[0] === 2 ? 'dot' : item.dash.length ? 'dash' : '';
                if (item.index !== undefined) {
                    entry.dataset.series = item.index;
                    entry.setAttribute('aria-pressed', item.visible);
                }
                entry.append(swatch, document.createTextNode(item.label));
                return entry;
            }));
            if (focused !== undefined) this.legend.querySelector(`[data-series="${focused}"]`)?.focus({preventScroll: true});
        }
        this.resize(expanded);
    }

    height(width, large) {
        return large ? Math.round(Math.max(330, Math.min(530, width * .52))) : Math.round(Math.max(245, Math.min(415, width * .52)));
    }

    resize(expanded) {
        const width = Math.floor(this.host.getBoundingClientRect().width);
        if (!this.plot || width < 160) return;
        const height = this.height(width, expanded);
        if (width !== this.plot.width || height !== this.plot.height) this.plot.setSize({width, height});
    }

    toggle(index) {
        this.visible[index] = this.visible[index] === false;
        this.plot?.setSeries(index + 1, {show: this.visible[index]});
    }

    bind() {
        const over = this.plot.over;
        over.tabIndex = 0;
        over.setAttribute('aria-label', `${this.def.title}. Drag to zoom, Shift and drag to pan. Plus, minus and arrows adjust the time range.`);
        this.cross = element('div', 'ana-cursor');
        this.cross.hidden = true;
        over.append(this.cross);
        const on = (event, fn, options) => over.addEventListener(event, fn, {...options, signal: this.abort.signal});
        const pos = e => e.clientX - over.getBoundingClientRect().left;
        const time = e => this.plot.posToVal(pos(e), 'x');
        let drag;
        on('pointerdown', e => {
            const pan = e.shiftKey || this.handlers.isPan();
            if (e.button !== 0 || (e.pointerType === 'touch' && !pan)) return;
            drag = {pos: pos(e), time: time(e), pan};
            over.setPointerCapture(e.pointerId);
        });
        on('pointermove', e => this.handlers.cursor(time(e), this, e.clientY));
        on('pointerleave', () => this.handlers.cursor(null));
        on('pointercancel', () => { drag = null; this.handlers.cursor(null); });
        on('pointerup', e => {
            if (!drag) return;
            const end = time(e);
            if (Math.abs(pos(e) - drag.pos) >= 5) {
                if (drag.pan) this.handlers.pan(drag.time - end);
                else this.handlers.range([Math.min(drag.time, end), Math.max(drag.time, end)]);
            }
            drag = null;
            this.handlers.cursor(null);
        });
        on('wheel', e => {
            if (!e.ctrlKey) return;
            e.preventDefault();
            this.handlers.zoom(e.deltaY > 0 ? 1.25 : .8, time(e));
        }, {passive: false});
        on('keydown', e => {
            const span = this.state.model.range[1] - this.state.model.range[0];
            if (['+', '=', '-'].includes(e.key)) this.handlers.zoom(e.key === '-' ? 1.25 : .8);
            else if (['ArrowLeft', 'ArrowRight'].includes(e.key)) this.handlers.pan(span * (e.key === 'ArrowLeft' ? -.15 : .15));
            else if (e.key === 'Home') this.handlers.reset();
            else return;
            e.preventDefault();
        });
    }

    cursor(time, y) {
        if (!this.plot || this.node.hidden) return;
        const visible = time !== null && time >= this.state.model.range[0] && time <= this.state.model.range[1];
        this.cross.hidden = !visible;
        this.tooltip.hidden = y == null || !visible;
        if (!visible) return;
        const x = this.plot.valToPos(time, 'x');
        this.cross.style.left = `${x}px`;
        if (y == null) return;
        const point = nearestPoint(this.state.model.raw, time, this.def.tolerance);
        if (point?.valid) {
            const {d} = point;
            const fields = this.def.series.map((s, i) => point.values[i] === null ? null :
                `${s.label}: ${point.values[i]} ${this.def.unit}`).filter(Boolean);
            const limitKey = d.phase === 'GATE' ? 'gate_acceptance' : d.phase === 'LOCK' ? 'lock_abort' : null;
            const limit = d.thresholds?.[limitKey]?.[this.def.series[0].field];
            this.tooltip.textContent = [`Time: ${point.x.toFixed(6)} s · ${d.validity}`, ...fields,
                d.phase, d.target_revision != null ? `Target revision ${d.target_revision}` : null,
                limit != null ? `${thresholdStyle[limitKey].label}: ±${limit} ${this.def.unit}` : null,
                d.validity === 'unverified' && d.reason,
                this.def.source === 'map_odom_tf' && d.baseline?.tf_stamp_ns
                    ? `Baseline TF: ${d.baseline.tf_stamp_ns} ns` : null].filter(Boolean).join('\n');
        } else {
            this.tooltip.textContent = point ? `Invalid · ${point.d.reason || 'No value'}` : 'No sample near cursor';
        }
        const box = this.host.getBoundingClientRect();
        const over = this.plot.over.getBoundingClientRect();
        this.tooltip.style.left = `${Math.max(5, Math.min(box.width - this.tooltip.offsetWidth - 5, over.left - box.left + x + 9))}px`;
        this.tooltip.style.top = `${Math.max(5, Math.min(box.height - this.tooltip.offsetHeight - 5, y - box.top + 8))}px`;
    }

    destroy() {
        this.abort.abort();
        this.plot?.destroy();
        this.node.remove();
    }
}

function composeLegend(ctx, items, theme, x, y, width) {
    const left = x;
    ctx.font = '12px system-ui, sans-serif';
    ctx.textBaseline = 'middle';
    for (const item of items.filter(item => item.visible)) {
        const length = ctx.measureText(item.label).width + 42;
        if (x > left && x + length > left + width) { x = left; y += 16; }
        ctx.strokeStyle = theme[item.color];
        ctx.lineWidth = 1.8;
        ctx.setLineDash(item.dash);
        ctx.beginPath();
        ctx.moveTo(x, y);
        ctx.lineTo(x + 18, y);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = theme.text;
        ctx.fillText(item.label, x + 24, y);
        x += length;
    }
}

export async function exportPNG(root, charts, theme, publication, scale) {
    const U = await loadChartLibrary();
    const columns = charts.length === 1 ? 1 : charts.length === 4 || charts.length === 2 ? 2 : 3;
    const width = charts.length === 1 ? 880 : 520;
    const height = charts.length === 1 ? 425 : 300;
    const rowHeight = height + 65;
    const canvas = element('canvas');
    canvas.width = (width * columns + 24) * scale;
    canvas.height = (rowHeight * Math.ceil(charts.length / columns) + 14) * scale;
    const ctx = canvas.getContext('2d');
    ctx.scale(scale, scale);
    const host = element('div', 'ana-offscreen');
    root.append(host);
    try {
        ctx.fillStyle = theme.canvas;
        ctx.fillRect(0, 0, canvas.width / scale, canvas.height / scale);
        for (const [index, {def, visible, model}] of charts.entries()) {
            const x = 12 + index % columns * width;
            const y = 10 + Math.floor(index / columns) * rowHeight;
            const plot = createPlot(U, host, def, width, height, {model, theme, visible}, scale, publication);
            try {
                // Let uPlot commit its real high-resolution canvas before compositing.
                await Promise.resolve();
                ctx.drawImage(plot.ctx.canvas, x, y + 23, width, height);
                ctx.font = '600 16px system-ui, sans-serif';
                ctx.textBaseline = 'top';
                ctx.fillStyle = theme.text;
                ctx.fillText(def.title, x + 10, y);
                composeLegend(ctx, legendItems(def, model, visible), theme, x + 10, y + height + 32, width - 20);
            } finally { plot.destroy(); }
        }
        const blob = await new Promise(resolve => canvas.toBlob(resolve, 'image/png'));
        if (!blob) throw new Error('PNG rendering unavailable');
        const label = charts.length === 1 ? charts[0].def.id : 'selected-charts';
        download(blob, `analytics-${label}-${publication ? 'publication' : 'standard'}-${scale}x.png`);
    } finally { host.remove(); }
}
