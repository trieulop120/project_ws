import {api, download, element, idempotencyKey, recordingWindow} from './data.js';
import {renderTables} from './table.js?v=1.0.1';
import {CHARTS, DEFAULT_SELECTION, DEFAULT_ORDER, PREF_KEY, LiveWindow, chartSource, clockWindows,
    columnsFor, parseNs, plotModel, preferences, rangeFor, sourceMessage} from './model.js?v=1.0.1';

const cadenceMs = 200;
const liveSpan = 60;
const definitions = new Map(CHARTS.map(chart => [chart.id, chart]));
const active = new Set(['starting', 'recording', 'stopping']);
const clockNames = {system: 'ROS system clock', sim: 'ROS simulation clock', unknown: 'Unknown time basis'};
const statusLabels = {starting: 'Starting recording…', recording: 'Recording', stopping: 'Stopping · flushing samples…',
    complete: 'Recording completed', partial: 'Recording partial', interrupted: 'Recording interrupted', failed: 'Recording failed'};
const recordOrder = {starting: 0, recording: 1, stopping: 2, complete: 3, partial: 3, interrupted: 3, failed: 3};
const ignored = error => error?.name === 'AbortError';

function getPreferences() {
    try { return preferences(JSON.parse(localStorage.getItem(PREF_KEY))); }
    catch { return preferences(null); }
}

function readTheme(node) {
    const css = getComputedStyle(node);
    const tokens = {canvas: '--bg-panel', text: '--text-primary', axis: '--ana-axis', grid: '--ana-grid-line',
        x: '--ana-x', y: '--ana-y', magnitude: '--ana-magnitude', yaw: '--ana-yaw', gate: '--ana-gate',
        lock: '--ana-lock', mark: '--text-secondary'};
    // Resolve color-mix() and other CSS tokens to colors accepted by Canvas.
    const probe = element('span');
    probe.hidden = true;
    node.append(probe);
    const palette = {};
    for (const [key, token] of Object.entries(tokens)) {
        probe.style.color = css.getPropertyValue(token);
        palette[key] = getComputedStyle(probe).color;
    }
    probe.remove();
    return palette;
}

function formatElapsed(ns) {
    const seconds = Math.max(0, Math.floor(Number(BigInt(Date.now()) * 1000000n - ns) / 1e9));
    return [Math.floor(seconds / 3600), Math.floor(seconds / 60) % 60, seconds % 60]
        .map(part => String(part).padStart(2, '0')).join(':');
}

function recordingLabel(recording) {
    const stamp = parseNs(recording.started_wall_ns);
    const started = stamp === null ? recording.id.slice(0, 8) : new Date(Number(stamp / 1000000n)).toLocaleString();
    return `${started} · ${recording.status}`;
}

class AnalyticsPage {
    constructor(root) {
        this.root = root;
        this.roles = Object.fromEntries([...root.querySelectorAll('[data-role]')].map(node => [node.dataset.role, node]));
        this.actions = Object.fromEntries([...root.querySelectorAll('[data-action]')].map(node => [node.dataset.action, node]));
        this.prefs = getPreferences();
        this.live = new LiveWindow();
        this.origins = {live: new Map(), recorded: new Map()};
        this.mode = 'live';
        this.display = 'charts';
        this.follow = true;
        this.cards = new Map();
        this.series = new Map(CHARTS.map(def => [def.id, def.series.map(() => true)]));
        this.tablePages = new Map();
        this.recordings = new Map();
        this.recording = {current: null, last: null};
        this.recordPages = [0];
        this.recordIndex = 0;
        this.recorded = {items: [], breaks: new Set(), next: null};
        this.dataChanged = true;
        this.cursorPosition = null;
        this.visible = false;
        this.enabled = false;
        this.recordVersion = 0;
        this.applyTheme();
    }

    show() {
        if (this.visible) return;
        this.visible = true;
        this.chartFailed = false;
        this.pageAbort = new AbortController();
        const options = {signal: this.pageAbort.signal};
        this.root.addEventListener('click', event => this.click(event), options);
        this.root.addEventListener('change', event => this.change(event), options);
        for (const name of ['dragstart', 'dragover', 'dragleave', 'drop', 'dragend'])
            this.root.addEventListener(name, event => this.drag(event), options);
        window.addEventListener('amr:analytics-connection', () => {
            this.subscribed = false;
            if (this.enabled && this.mode === 'live') this.subscribe();
            this.queueRender();
        }, options);
        window.addEventListener('amr:analytics-message', ({detail}) => {
            if (!this.enabled || !this.subscribed || this.mode !== 'live') return;
            if (detail.type === 'analytics.error') this.notice(`Analytics live unavailable · ${detail.reason}`);
            else this.acceptLive(detail);
        }, options);
        document.addEventListener('visibilitychange', () => this.visibility(), options);
        this.renderSelector();
        this.visibility();
    }

    hide() {
        if (!this.visible) return;
        this.visible = false;
        this.visibility();
        this.pageAbort.abort();
        this.requestAbort?.abort();
        this.listAbort?.abort();
    }

    visibility() {
        const enabled = this.visible && !document.hidden;
        if (enabled === this.enabled) return;
        this.enabled = enabled;
        if (enabled) {
            this.activeAbort = new AbortController();
            this.resizeObserver = new ResizeObserver(([entry]) => {
                const width = entry.contentRect.width;
                if (width !== this.observedWidth) {
                    this.observedWidth = width;
                    this.queueRender();
                }
            });
            this.resizeObserver.observe(this.roles.grid);
            this.interval = setInterval(() => {
                this.paintStatus();
                if (this.mode === 'recorded' || !this.subscribed || this.recording.current?.status === 'stopping')
                    this.refreshStatus();
            }, 1600);
            this.refreshStatus(true);
            if (this.mode === 'live') this.beginLive();
            else if (!this.recordings.size) this.loadList();
            if (this.mode === 'recorded' && this.recordId && this.recordLoading) this.loadWindow();
            this.queueRender();
        } else {
            this.activeAbort?.abort();
            clearInterval(this.interval);
            clearTimeout(this.timer);
            this.timer = null;
            this.resizeObserver?.disconnect();
            this.resizeObserver = null;
            this.observedWidth = null;
            this.endLive();
            this.destroyCards();
            this.roles.tables.replaceChildren();
            this.cursorPosition = null;
        }
    }

    notice(text) {
        this.roles.notice.textContent = text ?? '';
        this.roles.notice.hidden = !text;
    }

    acceptLive(batch) {
        const previousStream = this.live.stream;
        const previousCursor = this.live.cursor;
        if (!this.live.apply(batch)) return;
        if (previousStream && previousStream !== this.live.stream) {
            this.origins.live.clear();
            this.clockKey = null;
            this.pinned = null;
            this.cursor(null);
        }
        if (batch.recording) this.setRecording(batch.recording);
        if (previousCursor !== this.live.cursor || previousStream !== this.live.stream || batch.gap) this.invalidate();
        if (batch.has_more && this.live.cursor < this.live.head) this.backfill();
    }

    beginLive() {
        if (!this.enabled || this.mode !== 'live') return;
        // Bootstrap offline from the REST ring. A reconnect uses the last cursor on the shared socket.
        if (!this.live.stream) this.backfill(true);
        else this.subscribe();
    }

    subscribe() {
        if (this.subscribed || !this.enabled || this.mode !== 'live' || this.bootstrap) return;
        const resume = this.live.stream ? {stream_id: this.live.stream, after: this.live.cursor ?? 0} : {};
        this.subscribed = window.analyticsTransport?.send({type: 'analytics.subscribe', ...resume}) === true;
    }

    endLive() {
        if (this.subscribed) window.analyticsTransport?.send({type: 'analytics.unsubscribe'});
        this.subscribed = false;
        this.liveAbort?.abort();
        this.liveAbort = null;
        this.bootstrap = false;
    }

    async backfill(initial = false) {
        if (this.liveAbort || !this.enabled || this.mode !== 'live') return;
        const controller = this.liveAbort = new AbortController();
        this.bootstrap = initial;
        try {
            // One finite backfill per invocation; if the socket is also advancing it can win the race.
            for (let i = 0; i < 8; i++) {
                const stream = this.live.stream;
                const batch = await api.live(stream, this.live.cursor, controller.signal);
                if (controller.signal.aborted || (stream !== this.live.stream && batch.stream_id !== this.live.stream)) return;
                this.acceptLive(batch);
                if (!batch.has_more || this.live.cursor >= this.live.head) break;
            }
        } catch (error) {
            if (!ignored(error) && initial) this.notice('Analytics backend unavailable');
        } finally {
            if (this.liveAbort === controller) {
                this.liveAbort = null;
                this.bootstrap = false;
                this.subscribe();
            }
        }
    }

    async refreshStatus(full = false) {
        const signal = this.activeAbort?.signal;
        if (!signal || signal.aborted || this.statusRequest === signal) return;
        this.statusRequest = signal;
        const version = this.recordVersion;
        try {
            const status = await (full ? api.status(signal) : api.recordingStatus(signal));
            if (signal.aborted) return;
            if (full) {
                this.xlsxAvailable = status.xlsx_available === true;
                this.storage = status.storage;
            }
            this.backendReady = true;
            if (version === this.recordVersion) this.setRecording(status);
            else this.paintStatus();
        } catch (error) {
            if (!ignored(error)) {
                this.backendReady = false;
                this.paintStatus();
            }
        } finally { if (this.statusRequest === signal) this.statusRequest = null; }
    }

    setRecording({current, last}) {
        const known = this.recording.current ?? this.recording.last;
        const incoming = current ?? last;
        if (known && incoming?.id === known.id && recordOrder[incoming.status] < recordOrder[known.status]) return;
        const changed = current?.id !== this.recording.current?.id || current?.status !== this.recording.current?.status ||
            last?.id !== this.recording.last?.id || last?.status !== this.recording.last?.status;
        if (changed) this.recordVersion++;
        this.recording = {current, last};
        this.backendReady = true;
        this.paintStatus();
        if (changed && this.mode === 'recorded') this.loadList(false, true);
    }

    paintStatus() {
        const {current, last} = this.recording;
        const record = current ?? last;
        const stamp = parseNs(current?.started_wall_ns);
        const label = !this.backendReady ? (this.backendReady === false ? 'Analytics backend unavailable' : 'Connecting to Analytics…')
            : record ? statusLabels[record.status] ?? record.status : 'Not recording';
        const elapsed = stamp !== null ? ` · ${formatElapsed(stamp)}` : '';
        this.roles.recordStatus.textContent = label + elapsed + (record?.reason ? ` · ${record.reason}` : '');
        this.roles.recordStatus.dataset.active = Boolean(current);
        this.actions.start.disabled = !this.backendReady || Boolean(current) || Boolean(this.recordBusy);
        this.actions.stop.disabled = !this.backendReady || current?.status !== 'recording' || Boolean(this.recordBusy);
        this.actions.csv.disabled = !this.exportId();
        this.actions.xlsx.disabled = !this.exportId() || !this.xlsxAvailable;
    }

    async record(start) {
        if (this.recordBusy) return;
        const id = this.recording.current?.id;
        if (!start && !id) return;
        this.recordBusy = true;
        this.paintStatus();
        const version = this.recordVersion;
        try {
            const result = await (start ? api.start(this.startKey ??= idempotencyKey()) : api.stop(id));
            if (start) this.startKey = null;
            if (version === this.recordVersion) this.setRecording(active.has(result.status)
                ? {...this.recording, current: result} : {current: null, last: result});
            this.notice(null);
        } catch (error) {
            if (start && error.status != null && error.status < 500) this.startKey = null;
            this.notice(error.message);
        } finally {
            this.recordBusy = false;
            this.paintStatus();
            this.refreshStatus();
        }
    }

    async loadList(older = false, silent = false) {
        if (!this.enabled || this.mode !== 'recorded') return;
        if (older && this.nextRecording == null) return;
        this.listAbort?.abort();
        const controller = this.listAbort = new AbortController();
        try {
            const page = await api.recordings(older ? this.nextRecording : null, controller.signal);
            if (controller.signal.aborted) return;
            for (const item of page.items) this.recordings.set(item.id, item);
            if (older || this.nextRecording === undefined || this.recordings.size <= page.items.length) this.nextRecording = page.next_before;
            const options = [element('option', null, 'Select a recording')];
            options[0].value = '';
            const ordered = [...this.recordings.values()].sort((a, b) => b.ordinal - a.ordinal);
            for (const item of ordered) {
                const option = element('option', null, recordingLabel(item));
                option.value = item.id;
                options.push(option);
            }
            this.roles.recordings.replaceChildren(...options);
            this.roles.recordings.value = this.recordId ?? '';
            this.actions['more-recordings'].hidden = this.nextRecording == null;
            if (!silent && !this.recordId && ordered.length) this.selectRecording(ordered[0].id);
            this.queueRender();
        } catch (error) { if (!ignored(error) && !silent) this.notice(error.message); }
    }

    selectRecording(id) {
        this.requestAbort?.abort();
        this.recordLoading = false;
        this.recordId = id;
        this.recordMeta = null;
        this.recordPages = [0];
        this.recordIndex = 0;
        this.recorded = {items: [], breaks: new Set(), next: null};
        this.origins.recorded.clear();
        this.clockKey = null;
        this.pinned = null;
        this.tablePages.clear();
        this.roles.recordings.value = id;
        this.loadWindow();
        this.paintStatus();
        this.invalidate();
    }

    async loadWindow() {
        if (!this.recordId || !this.enabled) return;
        this.requestAbort?.abort();
        const controller = this.requestAbort = new AbortController();
        const id = this.recordId;
        const after = this.recordPages[this.recordIndex];
        this.recordLoading = true;
        this.paintStatus();
        this.notice(null);
        this.queueRender();
        try {
            const [windowRows, metadata] = await Promise.all([recordingWindow(id, after, controller.signal), api.detail(id, controller.signal)]);
            if (controller.signal.aborted) return;
            this.recorded = windowRows;
            this.recordMeta = metadata;
            this.clockKey = null;
            this.pinned = null;
            this.tablePages.clear();
            this.cursor(null);
            if (['interrupted', 'partial', 'failed'].includes(metadata.status))
                this.notice(`${statusLabels[metadata.status]}${metadata.reason ? ' · ' + metadata.reason : ''}`);
        } catch (error) {
            if (!ignored(error)) {
                this.recorded = {items: [], breaks: new Set(), next: null};
                this.recordMeta = null;
                this.notice(error.message);
            }
        } finally {
            if (!controller.signal.aborted) {
                this.recordLoading = false;
                this.invalidate();
            }
        }
    }

    setMode(mode) {
        if (mode === this.mode) return;
        this.mode = mode;
        this.clockKey = null;
        this.pinned = null;
        this.tablePages.clear();
        this.cursor(null);
        this.notice(null);
        if (mode === 'live') {
            this.requestAbort?.abort();
            this.listAbort?.abort();
            this.follow = true;
            this.beginLive();
        } else {
            this.endLive();
            this.loadList();
            if (this.recordId) this.loadWindow();
        }
        this.invalidate();
    }

    invalidate() {
        this.dataChanged = true;
        this.queueRender();
    }

    queueRender() {
        if (!this.enabled || this.timer) return;
        this.timer = setTimeout(() => { this.timer = null; this.render(); }, cadenceMs);
    }

    selected() {
        return this.prefs.order.filter(id => this.prefs.selected.includes(id)).map(id => definitions.get(id));
    }

    updateModel() {
        if (!this.dataChanged) return;
        this.dataChanged = false;
        const source = this.mode === 'live' ? this.live : this.recorded;
        this.groups = clockWindows(source.items, source.breaks, this.origins[this.mode]);
        this.group = this.groups.find(group => group.key === this.clockKey) ?? this.groups.at(-1);
        this.rows = this.group?.rows ?? [];
        this.fullRange = rangeFor(this.rows);
        this.sources = new Map(CHARTS.map(def => [def.id, chartSource(def, this.rows)]));
    }

    currentRange() {
        if (this.pinned) return this.pinned;
        const full = this.fullRange ?? [0, 10];
        if (this.mode === 'live' && this.follow && full[1] - full[0] > liveSpan)
            return [full[1] - liveSpan, full[1]];
        return full;
    }

    render() {
        if (!this.enabled) return;
        const start = performance.now();
        this.updateModel();
        const isLive = this.mode === 'live';
        const chartView = this.display === 'charts';
        const defs = this.selected();
        this.roles.grid.hidden = !chartView;
        this.roles.tables.hidden = chartView;
        this.roles.recordBrowser.hidden = isLive;
        this.roles.viewTitle.textContent = isLive ? 'Live telemetry' : 'Recorded telemetry';
        this.roles.clockControl.hidden = (this.groups?.length ?? 0) < 2;
        const revision = this.groups?.map(group => group.key).join();
        if (this.clockRevision !== revision) {
            this.clockRevision = revision;
            this.roles.clocks.replaceChildren(...this.groups.map((group, i) => {
                const option = element('option', null, `${clockNames[group.domain] ?? group.domain} · segment ${i + 1}`);
                option.value = group.key;
                return option;
            }));
        }
        this.roles.clocks.value = this.group?.key ?? '';
        const context = [];
        if (isLive && !window.analyticsTransport?.isOpen()) context.push('Connection lost');
        if (isLive && this.live.gap) context.push(this.live.gap === 'stream_reset' ? 'Live stream restarted' : 'Data gap');
        if (!isLive && this.recorded.breaks.size) context.push('Recording contains a data gap');
        if (this.recordLoading && !isLive) context.push('Loading recording…');
        if (this.group) context.push(clockNames[this.group.domain] ?? this.group.domain);
        if (!context.length) context.push(isLive ? 'Waiting for data' : 'Select a recording to inspect');
        this.roles.context.textContent = context.join(' · ');
        this.roles.context.title = this.group?.origin == null ? '' : `Timeline origin: ${this.group.origin} ns (ROS receipt)`;
        const pressed = name => this.actions[name];
        for (const [name, yes] of [['live', isLive], ['recorded', !isLive], ['charts', chartView], ['table', !chartView],
            ['follow', isLive && this.follow], ['pan', !!this.panMode]]) pressed(name).setAttribute('aria-pressed', yes);
        pressed('follow').disabled = !isLive || Boolean(this.clockKey);
        pressed('pan').disabled = !chartView;
        pressed('grid').hidden = !this.expanded || !chartView;
        pressed('previous-window').disabled = this.recordLoading || this.recordIndex === 0;
        pressed('next-window').disabled = this.recordLoading || this.recorded.next === null;
        this.roles.windowInfo.textContent = this.recordId
            ? `Window ${this.recordIndex + 1} · ${this.recorded.items.length} rows` : '';
        this.paintStatus();
        if (chartView) this.drawCharts(defs);
        else {
            this.destroyCards();
            renderTables(this.roles.tables, this.sources, defs, this.rows, this.currentRange(), this.tablePages);
        }
        performance.measure('analytics.render', {start, end: performance.now()});
        if (performance.getEntriesByName('analytics.render').length > 100) performance.clearMeasures('analytics.render');
    }

    drawCharts(defs) {
        if (!this.U) {
            if (!this.loadingCharts && !this.chartFailed) {
                this.loadingCharts = import('./chart.js?v=1.0.1').then(async module => {
                    this.U = await module.loadChartLibrary();
                    this.ChartCard = module.ChartCard;
                    this.queueRender();
                })
                    .catch(error => { this.chartFailed = true; this.notice(error.message); })
                    .finally(() => { this.loadingCharts = null; });
            }
            return;
        }
        for (const [id, card] of this.cards) if (!defs.some(def => def.id === id)) {
            card.destroy();
            this.cards.delete(id);
        }
        if (this.expanded && !defs.some(def => def.id === this.expanded)) this.expanded = null;
        const shown = defs.filter(def => !this.expanded || def.id === this.expanded);
        this.columns(shown.length);
        const ordered = [];
        for (const def of defs) {
            if (this.expanded && def.id !== this.expanded && !this.cards.has(def.id)) continue;
            if (!this.cards.has(def.id)) this.cards.set(def.id, new this.ChartCard(this.U, def, this.series.get(def.id), {
                cursor: (x, card, y) => this.cursor(x, card, y), zoom: (factor, x) => this.zoom(factor, x),
                pan: delta => this.pan(delta), range: range => this.setRange(range), reset: () => this.reset(),
                isPan: () => this.panMode,
            }));
            const card = this.cards.get(def.id);
            card.node.hidden = !shown.includes(def);
            ordered.push(card.node);
        }
        for (let i = 0; i < ordered.length; i++) {
            if (this.roles.grid.children[i] !== ordered[i]) this.roles.grid.insertBefore(ordered[i], this.roles.grid.children[i] ?? null);
        }
        for (const def of shown) {
            const card = this.cards.get(def.id);
            const source = this.sources.get(def.id);
            const model = plotModel(def, source, this.currentRange(), 1400, this.series.get(def.id));
            let empty = sourceMessage(def, source, this.mode === 'recorded' || window.analyticsTransport?.isOpen());
            if (this.mode === 'live' && def.source === 'map_odom_tf' && window.latestNavState?.nav2_ready === false)
                empty = 'Nav2 not initialized';
            if (this.backendReady === false && !source.all.length) empty = 'Analytics backend unavailable';
            card.update(model, this.theme, empty, Boolean(this.expanded) || shown.length === 1);
            card.expand.hidden = Boolean(this.expanded);
        }
        if (this.scrollAfterRender) {
            const {top, chart} = this.scrollAfterRender;
            this.scrollAfterRender = null;
            this.root.scrollTop = top;
            this.cards.get(chart)?.expand.focus({preventScroll: true});
        }
        if (this.cursorPosition) this.cursor(...this.cursorPosition);
    }

    columns(count) {
        const width = this.roles.grid.clientWidth;
        this.roles.grid.style.setProperty('--ana-columns', Math.max(1, columnsFor(width, count)));
    }

    destroyCards() {
        for (const card of this.cards.values()) card.destroy();
        this.cards.clear();
    }

    cursor(x, owner, y) {
        this.cursorPosition = x === null ? null : [x, owner, y];
        for (const card of this.cards.values()) card.cursor(x, card === owner ? y : null);
    }

    setRange([min, max]) {
        const full = this.fullRange;
        if (!full || max - min < .000001) return;
        const width = Math.min(max - min, full[1] - full[0]);
        const low = Math.max(full[0], Math.min(min, full[1] - width));
        this.pinned = [low, low + width];
        this.follow = false;
        this.tablePages.clear();
        this.queueRender();
    }

    reset() {
        this.pinned = this.mode === 'live' && !this.follow ? this.fullRange : null;
        this.tablePages.clear();
        this.queueRender();
    }

    zoom(factor, at) {
        const [start, end] = this.currentRange();
        const anchor = at ?? (start + end) / 2;
        this.setRange([anchor + (start - anchor) * factor, anchor + (end - anchor) * factor]);
    }

    pan(delta) {
        const [start, end] = this.currentRange();
        this.setRange([start + delta, end + delta]);
    }

    clear() {
        if (this.mode === 'live') {
            this.live.clear();
            this.origins.live.clear();
        } else {
            this.requestAbort?.abort();
            this.recordLoading = false;
            this.recorded = {...this.recorded, items: [], breaks: new Set()};
        }
        this.clockKey = null;
        this.pinned = null;
        this.cursor(null);
        this.tablePages.clear();
        this.invalidate();
    }

    applyTheme() {
        this.root.dataset.theme = this.prefs.theme;
        const label = this.prefs.theme === 'dark' ? 'Switch to light mode' : 'Switch to dark mode';
        this.actions.theme.title = label;
        this.actions.theme.setAttribute('aria-label', label);
        this.theme = readTheme(this.root);
    }

    savePreferences() {
        try { localStorage.setItem(PREF_KEY, JSON.stringify(this.prefs)); }
        catch { /* Browsers may disable storage. The current tab still retains preferences. */ }
    }

    renderSelector(focusId, focusAction) {
        this.roles.count.textContent = this.prefs.selected.length;
        const choices = this.prefs.order.map((id, index) => {
            const row = element('li');
            row.dataset.id = id;
            const grip = element('span', 'ana-grip', '⠿');
            grip.draggable = true;
            grip.title = 'Drag to reorder';
            const input = element('input');
            input.type = 'checkbox';
            input.dataset.choice = id;
            input.checked = this.prefs.selected.includes(id);
            input.disabled = input.checked && this.prefs.selected.length === 1;
            const label = element('label');
            label.append(input, document.createTextNode(definitions.get(id).title));
            row.append(grip, label);
            for (const [delta, title] of [[-1, 'Move Up'], [1, 'Move Down']]) {
                const button = element('button', 'btn btn-secondary ana-order', delta < 0 ? '↑' : '↓');
                button.type = 'button';
                button.dataset.action = delta < 0 ? 'up' : 'down';
                button.dataset.id = id;
                button.title = title;
                button.setAttribute('aria-label', `${title}: ${definitions.get(id).title}`);
                button.disabled = index + delta < 0 || index + delta >= this.prefs.order.length;
                row.append(button);
            }
            return row;
        });
        this.roles.choices.replaceChildren(...choices);
        if (focusId) {
            const row = this.roles.choices.querySelector(`li[data-id="${focusId}"]`);
            const preferred = row?.querySelector(`[data-action="${focusAction}"]`);
            (preferred && !preferred.disabled ? preferred : row?.querySelector('button:not([disabled])'))?.focus();
        }
    }

    reorder(id, index, focus) {
        const old = this.prefs.order.indexOf(id);
        if (old < 0 || index === old || index < 0 || index >= this.prefs.order.length) return;
        this.prefs.order.splice(old, 1);
        this.prefs.order.splice(index, 0, id);
        this.savePreferences();
        this.renderSelector(focus ? id : null, focus);
        this.queueRender();
    }

    drag(event) {
        const row = event.target.closest('[data-role="choices"] li');
        if (event.type === 'dragstart') {
            if (!row || !event.target.closest('.ana-grip')) return;
            this.dragId = row.dataset.id;
            event.dataTransfer.setData('text/plain', this.dragId);
            event.dataTransfer.effectAllowed = 'move';
        } else if (event.type === 'dragend') {
            this.dragId = null;
            this.roles.choices.querySelector('.ana-drag-over')?.classList.remove('ana-drag-over');
        } else if (row && this.dragId) {
            if (event.type === 'dragover') {
                event.preventDefault();
                this.roles.choices.querySelector('.ana-drag-over')?.classList.remove('ana-drag-over');
                row.classList.add('ana-drag-over');
            } else if (event.type === 'dragleave') row.classList.remove('ana-drag-over');
            else if (event.type === 'drop') {
                event.preventDefault();
                this.reorder(this.dragId, this.prefs.order.indexOf(row.dataset.id));
                this.dragId = null;
            }
        }
    }

    change(event) {
        const field = event.target;
        if (field.dataset.choice) {
            const id = field.dataset.choice;
            this.prefs.selected = field.checked ? [...this.prefs.selected, id] : this.prefs.selected.filter(item => item !== id);
            this.savePreferences();
            this.renderSelector();
            this.roles.choices.querySelector(`[data-choice="${id}"]`)?.focus();
            this.queueRender();
        } else if (field === this.roles.recordings) this.selectRecording(field.value);
        else if (field === this.roles.clocks) {
            const last = this.groups.at(-1)?.key;
            this.clockKey = field.value === last ? null : field.value;
            this.pinned = null;
            this.follow = !this.clockKey;
            this.tablePages.clear();
            this.invalidate();
        }
    }

    exportId() {
        return this.mode === 'recorded' ? (this.recordLoading ? null : this.recordId)
            : this.recording.current?.id ?? this.recording.last?.id;
    }

    exportBounds(id) {
        const range = this.currentRange();
        const record = this.mode === 'recorded' ? this.recordMeta : this.recording.current ?? this.recording.last;
        const restrict = Boolean(this.pinned || this.clockKey || (this.mode === 'recorded' && (this.recordIndex > 0 || this.recorded.next !== null)));
        if (!restrict) return {};
        const started = record?.id === id ? parseNs(record.started_monotonic_ns) : null;
        const stopped = record?.id === id ? parseNs(record.ended_monotonic_ns) : null;
        let min = null, max = null;
        for (const row of this.rows ?? []) {
            const time = row.monotonic;
            if (row.x === null || row.x < range[0] || row.x > range[1] || time === null
                || (started !== null && time < started) || (stopped !== null && time > stopped)) continue;
            if (min === null || time < min) min = time;
            if (max === null || time > max) max = time;
        }
        if (min === null) throw new Error('No recorded data in this time range');
        return {start_ns: String(min), end_ns: String(max)};
    }

    async export(format, chartId) {
        if (this.exporting) return;
        this.exporting = true;
        this.notice(null);
        try {
            if (format === 'png') {
                this.updateModel();
                const publication = this.roles.preset.value === 'publication';
                const scale = Number(this.roles.resolution.value);
                const probe = element('div', 'ana-publication-colors');
                let theme = this.theme;
                if (publication) {
                    this.root.append(probe);
                    try { theme = readTheme(probe); } finally { probe.remove(); }
                }
                const defs = chartId ? [definitions.get(chartId)] : this.selected();
                const {exportPNG} = await import('./chart.js?v=1.0.1');
                await exportPNG(this.root, defs.map(def => {
                    const visible = [...this.series.get(def.id)];
                    return {def, visible, model: plotModel(def, this.sources.get(def.id), this.currentRange(), 2000, visible)};
                }), theme, publication, scale);
            } else {
                const id = this.exportId();
                if (!id) return;
                const blob = await api.file(id, format, this.exportBounds(id), this.activeAbort.signal);
                download(blob, `analytics-${id}.${format}`);
            }
        } catch (error) {
            if (!ignored(error)) this.notice(error.status === 413
                ? 'Export limit exceeded. Zoom in to a shorter time range and try again.' : error.message);
        } finally { this.exporting = false; }
    }

    click(event) {
        const button = event.target.closest('button[data-action]');
        if (!button || button.disabled) return;
        const {action, id, series, step} = button.dataset;
        switch (action) {
            case 'live': case 'recorded': this.setMode(action); break;
            case 'start': case 'stop': this.record(action === 'start'); break;
            case 'more-recordings': this.loadList(true); break;
            case 'previous-window': case 'next-window':
                if (this.recordLoading) break;
                if (action === 'next-window') this.recordPages[++this.recordIndex] = this.recorded.next;
                else this.recordIndex--;
                this.loadWindow();
                break;
            case 'theme':
                this.prefs.theme = this.prefs.theme === 'dark' ? 'light' : 'dark';
                this.applyTheme();
                this.savePreferences();
                break;
            case 'select-all': case 'restore':
                this.prefs.selected = [...(action === 'select-all' ? DEFAULT_ORDER : DEFAULT_SELECTION)];
                if (action === 'restore') this.prefs.order = [...DEFAULT_ORDER];
                this.savePreferences();
                this.renderSelector();
                break;
            case 'up': case 'down':
                this.reorder(id, this.prefs.order.indexOf(id) + (action === 'up' ? -1 : 1), action);
                return;
            case 'charts': case 'table':
                this.display = action;
                this.cursor(null);
                break;
            case 'follow':
                this.pinned = this.follow ? this.currentRange() : null;
                this.follow = !this.follow;
                break;
            case 'zoom-in': case 'zoom-out': this.zoom(action === 'zoom-in' ? .8 : 1.25); break;
            case 'reset': this.reset(); break;
            case 'pan': this.panMode = !this.panMode; this.root.dataset.pan = this.panMode; break;
            case 'clear': this.clear(); break;
            case 'expand':
                this.expanded = id;
                this.scrollBeforeExpand = this.root.scrollTop;
                this.scrollAfterRender = {top: 0};
                break;
            case 'grid': {
                const previous = this.expanded;
                this.expanded = null;
                this.scrollAfterRender = {top: this.scrollBeforeExpand ?? 0, chart: previous};
                break;
            }
            case 'series': this.cards.get(id)?.toggle(Number(series)); break;
            case 'table-page':
                this.tablePages.set(id, (this.tablePages.get(id) ?? 0) + Number(step));
                break;
            case 'csv': case 'xlsx': this.export(action); break;
            case 'png-one': case 'png-all': this.export('png', id); break;
        }
        this.queueRender();
    }
}

let page;
export function show() {
    page ??= new AnalyticsPage(document.getElementById('page-analytics'));
    page.show();
}

export function hide() {
    page?.hide();
}
