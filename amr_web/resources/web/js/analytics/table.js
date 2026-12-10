import {element} from './data.js';
import {eventLabel, finite} from './model.js?v=1.0.1';

const pageSize = 30;
const missing = '—';

function timeCell(row) {
    const node = element('td', 'ana-number', finite(row.x) ? row.x.toFixed(6) : missing);
    const {d} = row;
    node.title = [
        row.stamp !== null ? `Plotted: ${row.stamp} ns · ${d.received?.clock_domain}` : null,
        d.source_stamp_ns ? `Source: ${d.source_stamp_ns} ns` : null,
        d.received?.ros_ns ? `ROS receipt: ${d.received.ros_ns} ns` : null,
        d.received?.monotonic_ns ? `Monotonic receipt: ${d.received.monotonic_ns} ns` : null,
    ].filter(Boolean).join('\n');
    return node;
}

function cell(value, className) {
    return element('td', className, value == null || value === '' ? missing : String(value));
}

function renderTable(root, title, columns, rows, rowCells, id, pages) {
    const card = element('section', 'ana-card');
    card.dataset.table = id;
    const heading = element('div', 'ana-card-head');
    heading.append(element('h3', null, title));
    card.append(heading);
    if (!rows.length) {
        card.append(element('div', 'ana-card-meta', 'No rows in this time window'));
        root.append(card);
        return;
    }
    const scroller = element('div', 'ana-table-scroll');
    const table = element('table');
    table.setAttribute('aria-label', title);
    const header = table.createTHead().insertRow();
    for (const [label, numeric] of columns) {
        const th = element('th', numeric ? 'ana-number' : null, label);
        th.scope = 'col';
        header.append(th);
    }
    const numberOfPages = Math.ceil(rows.length / pageSize);
    const page = Math.min(pages.get(id) ?? 0, numberOfPages - 1);
    pages.set(id, page);
    const body = table.createTBody();
    for (const row of rows.slice(page * pageSize, (page + 1) * pageSize)) body.insertRow().append(...rowCells(row));
    scroller.append(table);
    card.append(scroller);
    if (numberOfPages > 1) {
        const footer = element('div', 'ana-table-nav');
        for (const [label, step] of [['Previous', -1], ['Next', 1]]) {
            const button = element('button', 'btn btn-secondary', label);
            button.type = 'button';
            button.dataset.action = 'table-page';
            button.dataset.id = id;
            button.dataset.step = step;
            button.disabled = page + step < 0 || page + step >= numberOfPages;
            footer.append(button);
            if (step === -1) footer.append(element('span', 'ana-muted', `${page + 1} / ${numberOfPages} · ${rows.length} rows`));
        }
        card.append(footer);
    }
    root.append(card);
}

export function renderTables(root, model, defs, rows, range, pages) {
    const scroll = new Map([...root.querySelectorAll('[data-table] .ana-table-scroll')].map(node =>
        [node.closest('[data-table]').dataset.table, [node.scrollLeft, node.scrollTop]]));
    const focus = root.contains(document.activeElement) ? {...document.activeElement.dataset} : null;
    const fragment = document.createDocumentFragment();
    const inRange = row => row.x === null || (row.x >= range[0] && row.x <= range[1]);
    for (const def of defs) {
        const samples = model.get(def.id).all.filter(inRange).reverse();
        const metadata = [['Phase'], ['Operation'], ['Segment'], ['Target revision'], ['Provenance'], ['Localization epoch'], ['Invalid reason']];
        const cols = [['Time (s)', true], ...def.series.map(s => [`${s.label} (${def.unit})`, true]), ...metadata];
        renderTable(fragment, def.title, cols, samples, row => {
            const {d} = row;
            return [timeCell(row), ...def.series.map(s => cell(d.validity === 'invalid' ? null : d.values?.[s.field], 'ana-number')),
                cell(d.phase), cell(d.operation_id), cell(d.producer_segment_id ?? d.segment), cell(d.target_revision),
                cell(d.validity), cell(d.localization_epoch_id, 'ana-epoch'), cell(d.reason)];
        }, def.id, pages);
    }

    const events = rows.filter(row => row.kind === 'event' && inRange(row)).reverse();
    renderTable(fragment, 'Events', [['Time (s)', true], ['Event'], ['Detail'], ['Operation'], ['Correction attempt'], ['Outcome stamp (ns)', true], ['Localization epoch']],
        events, row => [timeCell(row), cell(eventLabel(row.d)), cell(row.d.detail), cell(row.d.operation_id),
            cell(row.d.correction_attempt_id), cell(row.d.outcome_stamp_ns, 'ana-number'), cell(row.d.localization_epoch_id, 'ana-epoch')], 'events', pages);
    root.replaceChildren(fragment);
    for (const [id, [left, top]] of scroll) root.querySelector(`[data-table="${id}"] .ana-table-scroll`)?.scrollTo(left, top);
    if (focus?.action === 'table-page') {
        const table = root.querySelector(`[data-table="${focus.id}"]`);
        const previous = table?.querySelector(`[data-step="${focus.step}"]:not([disabled])`);
        (previous ?? table?.querySelector('[data-step]:not([disabled])'))?.focus({preventScroll: true});
    }
}
