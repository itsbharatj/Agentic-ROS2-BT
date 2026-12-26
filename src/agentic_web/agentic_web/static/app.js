'use strict';
// Logged text is untrusted: everything reaches the page through text nodes, never through innerHTML.

const box = document.getElementById('export-data');
const EXPORT = box ? JSON.parse(box.textContent) : null;
const main = document.getElementById('main');
const tip = document.getElementById('tip');
const POLICIES = ['vlm_bt', 'vlm_only'];
const PHASES = {A: 'A, first run', B: 'B, same box, new cubes', C: 'C, box moved', D: 'D, box stays, new cubes'};
const PARTS = [['motion_sim_s', 'motion', 'Motion (simulated s)'], ['vlm_wall_s', 'vlm', 'VLM (wall s)'], ['plan_wall_s', 'plan', 'Motion planning (wall s)']];
const STATUS = {success: 'All boxed', incomplete: 'Not all boxed', infra: 'Infrastructure error', in_progress: 'Running', unfinished: 'Broke off', unreadable: 'Unreadable'};
const KEY_NODES = ['LocateObjects', 'MarkDone', 'RecordFailure'];
const isKey = i => KEY_NODES.includes(i.node) && !['reset', 'started'].includes(i.status);
const BAD = ['failed', 'error', 'rejected', 'halted'];

// ---- small helpers
function fill(e, attrs, kids) {
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v == null || v === false) continue;
    if (k.startsWith('on')) e.addEventListener(k.slice(2), v);
    else e.setAttribute(k, v === true ? '' : v);
  }
  e.append(...kids.flat(9).filter(x => x != null && x !== false));
  return e;
}
const h = (tag, attrs, ...kids) => fill(document.createElement(tag), attrs, kids);
const s = (tag, attrs, ...kids) => fill(document.createElementNS('http://www.w3.org/2000/svg', tag), attrs, kids);
const num = (x, d = 1) => x == null ? 'unknown' : x.toFixed(d);
const sec = (x, d = 1) => x == null ? 'not measured' : `${x.toFixed(d)} s`;
const when = t => t ? new Date(t * 1000).toLocaleString() : 'unknown';
const plural = (n, word) => `${n} ${word}${n === 1 ? '' : 's'}`;
const enc = id => encodeURIComponent(id).replace(/%3A/g, ':');

const unpack = x => Array.isArray(x) ? x.map(unpack) : x && typeof x === 'object'
  ? ('$s' in x ? EXPORT.strings[x.$s] : Object.fromEntries(Object.entries(x).map(([k, v]) => [k, unpack(v)]))) : x;

async function api(path) {
  if (EXPORT) {
    if (!(path in EXPORT.data)) throw new Error('This part was left out of the export.');
    return unpack(EXPORT.data[path]);
  }
  const r = await fetch(path);
  const d = await r.json();
  if (!r.ok) throw new Error(d.error ? d.error.message : `HTTP ${r.status}`);
  return d;
}
async function text(path) {
  if (EXPORT) return EXPORT.texts[path] ?? 'Left out of the export.';
  return (await fetch(path)).text();
}
async function allItems(path) {
  if (EXPORT) return (await api(path)).items;
  const out = [];
  for (let next = `${path}${path.includes('?') ? '&' : '?'}limit=500`; next;) {
    const d = await api(next);
    out.push(...d.items);
    next = d.next;
  }
  return out;
}

function hint(el, lines) {
  const show = (x, y) => {
    tip.replaceChildren(h('b', {}, lines[0]), ...lines.slice(1).filter(Boolean).map(t => h('div', {}, t)));
    tip.hidden = false;
    tip.style.left = `${Math.max(4, Math.min(x + 12, innerWidth - tip.offsetWidth - 4))}px`;
    tip.style.top = `${y + 16 + tip.offsetHeight > innerHeight ? Math.max(4, y - tip.offsetHeight - 10) : y + 16}px`;
  };
  el.addEventListener('pointermove', e => show(e.clientX, e.clientY));
  el.addEventListener('focus', () => { const r = el.getBoundingClientRect(); show(r.left, r.bottom - 10); });
  for (const n of ['pointerleave', 'blur']) el.addEventListener(n, () => { tip.hidden = true; });
  return el;
}

const link = (href, ...t) => h('a', {href}, ...t);
const epLink = (id, label) => h('a', {href: `#/episode/${enc(id)}`, class: 'mono'}, label ?? id);
const apiLinks = pairs => EXPORT ? null : h('p', {class: 'muted'}, 'For agents: ', pairs.filter(p => p[1]).map(([t, u], i) => [i ? ', ' : '', link(u, t)]));
const fakeTag = x => x.fake ? h('span', {class: 'tag fake'}, 'FAKE') : null;
const fakeBanner = x => x.fake ? h('div', {class: 'banner', role: 'note'}, h('b', {}, 'Fake data. '),
  'Made with the test VLM and a toy world, not with a robot or a real model. Nothing here is a measurement.') : null;
const partialBanner = r => r.partial ? h('div', {class: 'banner', role: 'note'}, h('b', {}, 'Partial run. '), `${r.finished} of ${r.planned} planned episodes finished.`)
  : r.partial == null ? h('div', {class: 'banner', role: 'note'}, 'No readable manifest: the number of planned episodes is unknown.') : null;
const problems = list => list && list.length ? h('div', {class: 'banner bad'}, h('b', {}, 'Problems in the logs'), list.map(p => h('div', {}, p))) : null;

function result(e) {
  if (e.status === 'success' || e.status === 'incomplete') {
    return h('span', {class: e.status === 'success' ? 'ok' : 'fail'}, `${e.cubes_in_box ?? '?'}/${e.cubes_total ?? '?'} boxed`);
  }
  return h('span', {class: 'tag'}, STATUS[e.status]);
}
function split(e) {
  const known = PARTS.filter(([k]) => e[k] != null);
  const bar = h('div', {class: 'seg', role: 'img', 'aria-label': PARTS.map(([k, , n]) => `${n} ${num(e[k])}`).join(', ')},
    known.map(([k, c]) => { const i = h('i', {class: c}); i.style.flex = `${e[k]} 1 0`; return i; }));
  return hint(bar, [`Total ${sec(e.total_s)}`, ...PARTS.map(([k, , n]) => `${n}: ${num(e[k])}`)]);
}
const partLegend = () => h('div', {class: 'legend'}, PARTS.map(([, c, n]) => h('span', {}, h('i', {class: c}), n)));

function grid(head, rows, opts = {}) {
  const numeric = i => rows.length && rows.every(r => /^(-|\d[\d.]*( s)?)$/.test(r[i] instanceof Node ? r[i].textContent : String(r[i] ?? '-')));
  const n = head.map((_, i) => numeric(i));
  return h('div', {class: 'scroll'}, h('table', {class: opts.tight ? 'tight' : null},
    h('thead', {}, h('tr', {}, head.map((t, i) => h('th', {class: n[i] ? 'n' : null, scope: 'col'}, t)))),
    h('tbody', {}, rows.map(r => h('tr', {}, r.map((c, i) => h(i === 0 && opts.rowHead ? 'th' : 'td', {class: n[i] ? 'n' : i === r.length - 1 && !opts.tight ? 'text' : null}, c instanceof Node ? c : String(c ?? '-'))))))));
}

// ---- routing and polling
let timers = [], cleanups = [], generation = 0;
function every(ms, f) {  // one call at a time, stops when the view changes
  if (EXPORT) return;
  const mine = generation;
  const tick = async () => {
    if (mine !== generation) return;
    if (!document.hidden) try { await f(); } catch { /* server gone for a moment: try again */ }
    if (mine === generation) timers.push(setTimeout(tick, ms));
  };
  timers.push(setTimeout(tick, ms));
}
function onResize(f) {
  let w = innerWidth;
  const g = () => { if (innerWidth !== w) { w = innerWidth; f(); } };
  addEventListener('resize', g);
  cleanups.push(() => removeEventListener('resize', g));
}
async function route() {
  timers.forEach(clearTimeout);
  cleanups.forEach(f => f());
  timers = []; cleanups = []; tip.hidden = true;
  const mine = ++generation;
  const parts = location.hash.replace(/^#\/?/, '').split('/').map(decodeURIComponent);
  const [view, id] = [parts[0] || (EXPORT ? 'run' : 'runs'), parts[1] || (EXPORT ? EXPORT.info.run : '')];
  const f = {runs: runsView, run: runView, episode: episodeView, compare: compareView, live: liveView}[view];
  const tabs = EXPORT ? [['run', 'Episodes'], ['compare', 'Compare']] : [['runs', 'Runs'], ['compare', 'Compare'], ['live', 'Live']];
  const here = {run: EXPORT ? 'run' : 'runs', episode: EXPORT ? 'run' : 'runs'}[view] || view;
  document.getElementById('nav').replaceChildren(...tabs.map(([k, t]) => h('a', {href: `#/${k}`, 'aria-current': here === k ? 'page' : null}, t)));
  try {
    if (!f) throw new Error('No such page.');
    const nodes = await f(id, () => mine === generation);
    if (mine !== generation) return;
    main.replaceChildren(...[nodes].flat().filter(Boolean));
    main.dispatchEvent(new Event('shown'));
  } catch (e) {
    if (mine === generation) main.replaceChildren(h('div', {class: 'banner bad'}, e.message), h('p', {}, link('#/', 'Back to the start')));
  }
  if (mine === generation) scrollTo(0, 0);
}
const whenShown = f => main.addEventListener('shown', f, {once: true});

// ---- runs
async function runsView() {
  const body = h('div');
  const draw = async () => {
    const d = await api('/api/runs');
    body.replaceChildren(d.items.length ? h('div', {class: 'scroll'}, h('table', {},
      h('thead', {}, h('tr', {}, ['Run', 'Finished', 'All boxed', 'Infrastructure errors', 'Last activity'].map((t, i) => h('th', {class: i > 2 ? 'wide' : null}, t)))),
      h('tbody', {}, d.items.map(r => h('tr', {},
        h('td', {}, link(`#/run/${enc(r.id)}`, r.id), ' ', fakeTag(r), r.partial ? [' ', h('span', {class: 'tag'}, 'partial')] : null,
          r.counts.in_progress ? [' ', h('span', {class: 'tag'}, 'running')] : null),
        h('td', {}, `${r.finished} of ${r.planned ?? 'unknown'}`),
        h('td', {}, `${r.counts.success} of ${r.finished}`), h('td', {class: 'wide'}, String(r.counts.infra)), h('td', {class: 'wide'}, when(r.last_activity)))))))
      : h('p', {}, `No runs in ${d.root} yet. A run appears here as soon as the experiment runner writes its manifest.`));
  };
  await draw();
  every(4000, draw);
  return [h('div', {class: 'head'}, h('h1', {}, 'Runs')), h('section', {}, body), apiLinks([['/llms.txt', '/llms.txt'], ['/api', '/api']])];
}

const kept = {};  // filters per run, kept while moving between pages
async function runView(id) {
  const q = kept[id] ??= {policy: '', phase: '', status: '', code: ''};
  const head = h('div'), filters = h('div', {class: 'row filters'}), list = h('div'), others = h('div');
  let run, eps;
  const load = async () => {
    [run, eps] = await Promise.all([api(`/api/runs/${encodeURIComponent(id)}`), allItems(EXPORT ? '/api/episodes' : `/api/episodes?run=${encodeURIComponent(id)}`)]);
  };
  const pick = (key, label, options) => {
    const el = h('select', {onchange: () => { q[key] = el.value; draw(); }}, h('option', {value: ''}, 'All'),
      options.map(([v, t]) => h('option', {value: v, selected: q[key] === v}, t)));
    return h('label', {}, label, el);
  };
  const row = e => h('tr', {},
    h('td', {}, epLink(e.id, e.episode)), h('td', {class: 'wide'}, e.policy ?? '-'), h('td', {class: 'wide'}, e.phase ?? '-'), h('td', {}, result(e)),
    h('td', {}, e.total_s == null ? h('span', {class: 'muted'}, sec(null)) : [h('span', {class: 'nowrap'}, sec(e.total_s)), split(e)]),
    h('td', {class: 'n'}, String(e.vlm_calls ?? '-')),
    h('td', {class: 'wide'}, e.failure_code ? h('code', {}, e.failure_code) : h('span', {class: 'muted'}, 'none')),
    h('td', {class: 'wide'}, Object.entries(e.skill_failures).map(([k, v]) => `${k} x${v}`).join(', ') || h('span', {class: 'muted'}, 'none')));
  function draw() {
    const match = e => (!q.policy || e.policy === q.policy) && (!q.phase || e.phase === q.phase) && (!q.status || e.status === q.status) && (!q.code || e.failure_codes.includes(q.code));
    const shown = eps.filter(match), res = shown.filter(e => e.is_result), rest = shown.filter(e => !e.is_result);
    head.replaceChildren(...[fakeBanner(run), partialBanner(run), problems(run.problems), h('div', {class: 'head'}, h('h1', {}, run.id, ' ', fakeTag(run)),
      h('p', {class: 'muted'}, `${plural(run.finished, 'result')}: ${run.counts.success} with all cubes boxed, ${run.counts.incomplete} without. Started ${when(run.created)}.`),
      h('div', {class: 'row'}, link(`#/compare/${enc(run.id)}`, 'Compare the two policies')),
      apiLinks([['digest.md', run.links.digest], ['compare.md', run.links.compare_md], ['episodes JSON', run.links.episodes]]))].filter(Boolean));
    const codes = [...new Set(eps.flatMap(e => e.failure_codes))].sort();
    if (!filters.contains(document.activeElement)) filters.replaceChildren(
      pick('policy', 'Policy', POLICIES.map(p => [p, p])), pick('phase', 'Phase', Object.entries(PHASES)),
      pick('status', 'Result', Object.entries(STATUS)), pick('code', 'Failure code', codes.map(c => [c, c])));
    list.replaceChildren(h('h2', {}, `Results (${res.length} of ${eps.filter(e => e.is_result).length})`), partLegend(), res.length ? h('div', {class: 'scroll'}, h('table', {},
      h('thead', {}, h('tr', {}, h('th', {}, 'Episode'), h('th', {class: 'wide'}, 'Policy'), h('th', {class: 'wide'}, 'Phase'), h('th', {}, 'Cubes'), h('th', {}, 'Total time'),
        h('th', {class: 'n'}, 'VLM calls'), h('th', {class: 'wide'}, 'Episode failure'), h('th', {class: 'wide'}, 'Skill failures'))),
      h('tbody', {}, res.map(row)))) : h('p', {class: 'muted'}, 'No results match these filters.'));
    others.replaceChildren(h('h2', {}, `Not results (${rest.length})`), h('p', {class: 'muted'}, 'Infrastructure errors and attempts without a result file. They are not counted for or against a policy.'),
      rest.length ? grid(['Attempt', 'State', 'VLM calls', 'What happened'], rest.map(e => [epLink(e.id, e.episode), h('span', {class: 'tag'}, STATUS[e.status]), e.vlm_calls ?? '-',
        e.error || e.problems[0] || e.status_text])) : h('p', {class: 'muted'}, 'None with these filters.'),
      run.pending.length ? h('p', {class: 'muted'}, `Still to run: ${run.pending.join(', ')}`) : null);
  }
  await load();
  draw();
  if (run.partial !== false) every(4000, async () => {
    const old = JSON.stringify([run, eps]);
    await load();
    if (JSON.stringify([run, eps]) !== old) draw();
  });
  return [head, h('section', {}, filters, list), h('section', {}, others)];
}

// ---- episode
function foldTree(tree, upto) {  // node states after the steps accepted by upto(step)
  const st = tree.nodes.map(() => ({state: 'IDLE', result: '', ok: 0, bad: 0, code: ''}));
  let last = null;
  for (const x of tree.steps) {
    if (!upto(x)) break;
    const n = st[x.node];
    last = x.node;
    n.state = x.to;
    if (x.to === 'SUCCESS' || x.to === 'FAILURE') {
      n.result = x.to;
      n[x.to === 'SUCCESS' ? 'ok' : 'bad']++;
      if (x.to === 'FAILURE' && x.failure_code) n.code = x.failure_code;
    } else if (x.to === 'IDLE' && x.from === 'RUNNING') n.result = 'HALTED';
  }
  const auto = {};  // automatic steps under the node that needed them, latest state of each
  for (const x of tree.auto_steps || []) if (upto(x)) (auto[x.owner] ??= {})[x.name] = x;
  return {st, last, auto};
}
function treeEl(tree, upto, here) {
  const {st, last, auto} = foldTree(tree, upto || (() => true));
  const icon = {SUCCESS: '\u2713', FAILURE: '\u2715', RUNNING: '\u25B6', HALTED: '\u25A0', '': '\u00B7'};
  const word = {SUCCESS: 'succeeded', FAILURE: 'failed', RUNNING: 'running', HALTED: 'halted', '': 'never ran'};
  const draw = n => {
    const x = st[n.id], state = x.state === 'RUNNING' ? 'RUNNING' : x.result;
    const attrs = Object.entries(n.attrs).map(([k, v]) => `${k}=${v}`).join(' ');
    const added = Object.values(auto[n.id] || {}).map(a => { const v = a.to === 'IDLE' ? 'HALTED' : a.to;
      return h('li', {}, h('div', {class: `node ${v}`}, h('span', {class: 'icon', role: 'img', 'aria-label': word[v]}, icon[v]), h('span', {class: 'label'}, a.node), h('small', {}, 'automatic, added by the executor'), a.failure_code ? h('small', {class: 'err'}, a.failure_code) : null)); });
    const counts = x.ok + x.bad > 1 ? `${x.ok} ok, ${x.bad} failed` : '';
    return h('li', {}, h('div', {class: `node ${state || 'never'}${here && last === n.id ? ' here' : ''}`},
      h('span', {class: 'icon', role: 'img', 'aria-label': word[state]}, icon[state]), h('span', {class: 'label'}, h('b', {}, n.name), n.name !== n.node ? ` ${n.node}` : ''),
      counts ? h('small', {}, counts) : null, x.code ? h('small', {class: 'err'}, x.code) : null, attrs ? h('small', {class: 'mono'}, attrs) : null),
    n.children.length || added.length ? h('ul', {}, added, n.children.map(c => draw(tree.nodes[c]))) : null);
  };
  return h('ul', {class: 'tree'}, tree.nodes.filter(n => n.parent == null).map(draw));
}

function shot(call, overlay) {
  if (!call.links.image) return h('p', {class: 'muted'}, call.image_missing ? 'The logged image file is missing.' : 'No image was sent.');
  const m = EXPORT ? EXPORT.media[call.links.image] : {src: call.links.image};
  if (!m) return h('p', {class: 'muted'}, 'This image was left out of the export (size limit).');
  const fig = h('div', {class: 'shot'}), img = h('img', {src: m.src, alt: `Overhead camera image sent to the VLM${overlay ? ', with the pixel targets it returned' : ''}`});
  img.addEventListener('load', () => {
    if (!overlay) return;
    const W = m.w || img.naturalWidth, H = m.h || img.naturalHeight, k = W / (img.clientWidth || W), svg = s('svg', {viewBox: `0 0 ${W} ${H}`, 'aria-hidden': 'true'});
    for (const t of call.targets) {
      const p = t.points, c = ['halo', 'line'];
      if (t.shape === 'point') svg.append(...c.map(q => s('path', {class: q, d: `M${p[0][0] - 9 * k} ${p[0][1]}h${18 * k}M${p[0][0]} ${p[0][1] - 9 * k}v${18 * k}`})));
      else svg.append(...c.map(q => s(t.shape === 'line' ? 'polyline' : 'polygon', {class: q, points: p.map(a => a.join(',')).join(' ')})));
      if (t.shape !== 'polygon') svg.append(s('text', {x: p[0][0] + 12 * k, y: p[0][1] - 8 * k, 'font-size': 12 * k}, t.label));
    }
    fig.append(svg);
  });
  img.addEventListener('error', () => fig.replaceChildren(h('p', {class: 'muted'}, 'The image cannot be shown.')));
  fig.append(img);
  return fig;
}
let overlayOn = true;
function callEl(c) {
  const pic = h('div', {}, shot(c, overlayOn));
  const tick = h('input', {type: 'checkbox', checked: overlayOn, onchange: () => { overlayOn = tick.checked; pic.replaceChildren(shot(c, overlayOn)); }});
  const out = c.output == null ? null : JSON.stringify(c.output, null, 1).replace(/\[\s+(-?[\d.e+-]+),\s+(-?[\d.e+-]+)\s+\]/g, '[$1, $2]');  // pixel pairs on one line
  return h('div', {}, h('p', {}, h('b', {}, c.purpose || 'call'), ' ', fakeTag(c), ' ', h('span', {class: 'mono muted'}, c.id)),
    c.error ? h('div', {class: 'banner bad'}, h('b', {}, 'Error: '), c.error) : null, pic,
    c.targets.length && c.links.image ? h('label', {}, tick, ` Show the ${plural(c.targets.length, 'pixel target')} the VLM returned`) : null,
    grid(['Latency', 'API time', 'Tokens in', 'Tokens out', 'Try', 'Model'], [[sec(c.wall_s, 2), c.api_ms == null ? '-' : sec(c.api_ms / 1000, 2), c.tokens_in, c.tokens_out, c.attempt, c.model]]),
    h('details', {open: true}, h('summary', {}, 'Answer'), h('pre', {}, out ?? 'No answer.'), c.output && c.output.tree_xml ? [h('p', {}, 'Tree XML in the answer'), h('pre', {}, String(c.output.tree_xml))] : null),
    h('details', {}, h('summary', {}, 'Prompt'), h('pre', {}, String(c.prompt ?? 'not logged'))),
    h('details', {}, h('summary', {}, 'System prompt'), h('pre', {}, String(c.system ?? 'not logged'))));
}
function itemTitle(i) {
  const extra = i.kind === 'skill' ? [i.cube, i.auto ? '(automatic)' : ''].filter(Boolean).join(' ') : i.data && i.data.cube ? i.data.cube : '';
  return `${i.label}${extra ? ' ' + extra : ''}`;
}
const itemTime = i => i.start_s == null ? 'time not logged' : i.time_source === 'bounded' ? `between ${num(i.start_s)} and ${num(i.end_s)} s` : i.end_s - i.start_s < 0.05 ? `at ${num(i.end_s)} s` : `${num(i.start_s)} to ${num(i.end_s)} s`;
const itemState = i => h('span', {class: BAD.includes(i.status) ? 'fail' : i.status === 'ok' ? 'ok' : 'muted'},
  i.status !== 'ok' && i.failure_code || (i.status === 'rejected' && i.kind === 'vlm' ? 'tree rejected' : i.status));

function lanes(items, sel, choose, width) {
  const timed = items.filter(i => i.start_s != null);
  if (!timed.length) return h('p', {class: 'muted'}, 'No times were logged, so there is no time axis. The list below is in log order.');
  const left = 64, end = Math.max(...timed.map(i => i.end_s), 1), W = Math.max(width, 280), x = t => left + (W - left - 10) * t / end;
  const rows = [['VLM', i => i.kind === 'vlm', 'vlm'], ['Skills', i => i.kind === 'skill', 'motion'], ['Tree', i => i.kind === 'node' && isKey(i), 'other']]
    .filter(([, f]) => timed.some(f));
  const H = rows.length * 34 + 26, step = [1, 2, 5, 10, 20, 30, 60, 120, 300, 600, 1200, 3600].find(v => end / v <= Math.max(3, (W - left) / 90)) || 7200;
  const svg = s('svg', {class: 'chart', viewBox: `0 0 ${W} ${H}`, height: H, role: 'group', 'aria-label': 'Timeline. The table below lists the same entries.'});
  for (let t = 0; t <= end; t += step) svg.append(s('line', {class: 'grid', x1: x(t), x2: x(t), y1: 0, y2: H - 22}), s('text', {x: x(t), y: H - 6, 'text-anchor': 'middle'}, `${t} s`));
  rows.forEach(([name, f, cls], r) => {
    const y = r * 34 + 6;
    svg.append(s('text', {class: 'strong', x: 0, y: y + 15}, name));
    for (const i of timed.filter(f)) {
      const a = x(i.start_s), w = Math.max(2.5, x(i.end_s) - a - 1), bad = BAD.includes(i.status), dot = cls === 'other';
      const g = s('g', {class: `mark${sel === i ? ' on' : ''}`, tabindex: '-1', onclick: () => choose(i)},
        dot ? s('circle', {class: `focus ring ${cls}`, cx: x(i.end_s), cy: y + 11, r: 4}) : s('rect', {class: `focus ${cls}`, x: a, y: y + 2, width: w, height: 18, rx: Math.min(3, w / 2), opacity: i.time_source === 'bounded' ? 0.7 : null}),
        bad ? s('path', {class: 'cross', d: `M${x(i.end_s) - 4} ${y - 5}l7 7m0 -7l-7 7`}) : null,
        s('rect', {class: 'hit', x: Math.min(a, a + w / 2 - 6), y: y - 4, width: Math.max(12, w), height: 32}));
      svg.append(hint(g, [itemTitle(i), itemTime(i), `${i.status}${i.failure_code ? ' ' + i.failure_code : ''}`, i.sim_duration != null ? `moved ${sec(i.sim_duration)} simulated, planned ${sec(i.plan_wall_s, 2)}` : '']));
    }
  });
  if (sel && sel.end_s != null) svg.append(s('line', {class: 'now', x1: x(sel.end_s), x2: x(sel.end_s), y1: 0, y2: H - 22}));
  return svg;
}

async function episodeView(id, alive) {
  let d = await api(`/api/episodes/${enc(id)}`), all = false, sel = null, detailFor;
  const root = h('div');
  const callCache = {};
  const getCall = async cid => {
    if (EXPORT) return (await api(d.summary.links.vlm_calls)).items.find(c => c.id === cid);
    return callCache[cid] ??= await api(`/api/vlm-calls/${enc(cid)}`);
  };
  function draw() {
    const e = d.summary, tl = d.timeline, tree = tl.tree;
    const visible = () => tl.items.filter(i => i.kind !== 'node' || i.status !== 'reset' && (all || isKey(i)));
    const lane = h('div'), treeBox = h('div', {class: 'scroll'}), treeWhen = h('span', {class: 'muted'}), detail = h('div'), table = h('div', {class: 'list'});
    const range = h('input', {type: 'range', min: 0, 'aria-label': 'Move through the timeline', oninput: () => choose(visible()[+range.value - 1] || null, true)});
    const label = h('span', {class: 'muted nowrap'});
    const move = n => { const v = visible(), at = sel ? v.indexOf(sel) + 1 : v.length + 1; choose(v[Math.max(0, Math.min(v.length, at + n) - 1)] || null); };
    const prev = h('button', {type: 'button', onclick: () => move(-1)}, 'Back'), next = h('button', {type: 'button', onclick: () => move(1)}, 'Next');
    const choose = (i, quiet) => {
      sel = i;
      sync();
      if (i) showDetail(i);
      if (i && !quiet) table.querySelector('[aria-selected="true"]')?.scrollIntoView({block: 'nearest'});
    };
    async function showDetail(i) {
      detailFor = i;
      const head = h('p', {}, h('b', {}, itemTitle(i)), ' ', itemState(i), ' ', h('span', {class: 'muted'}, itemTime(i)));
      const nodes = [];
      if (i.kind === 'vlm') {
        try { nodes.push(callEl(await getCall(i.call_id))); } catch (x) { nodes.push(h('p', {class: 'err'}, x.message)); }
        if (i.tree_errors && i.tree_errors.length) nodes.unshift(h('div', {class: 'banner bad'}, h('b', {}, 'The tree in this answer was rejected'), i.tree_errors.map(t => h('div', {}, t))));
        if (i.look) nodes.push(h('details', {}, h('summary', {}, 'World positions computed from the pixels'), h('pre', {}, JSON.stringify(i.look, null, 1))));
      } else {
        if (i.infrastructure) nodes.push(h('p', {class: 'err'}, 'This code is an infrastructure problem, not a policy failure.'));
        if (i.failure_code === 'no_recording') nodes.push(h('p', {class: 'muted'}, 'Expected on the first drop in a new environment: nothing has been recorded yet.'));
        if (i.message) nodes.push(h('p', {class: BAD.includes(i.status) ? 'err' : ''}, i.message));
        const show = Object.fromEntries(Object.entries(i).filter(([k, v]) => v != null && v !== '' && !['seq', 'kind', 'label', 'status', 'message', 'start_s', 'end_s', 'infrastructure', 'auto', 'video_s'].includes(k)));
        nodes.push(h('pre', {}, JSON.stringify(show, null, 1)));
      }
      const film = root.querySelector('video');
      if (film && i.video_s != null) nodes.unshift(h('p', {}, h('button', {type: 'button', onclick: () => { film.currentTime = i.video_s; film.scrollIntoView({block: 'nearest'}); }}, `Show its end in the video (${num(i.video_s)} s)`)));
      if (alive() && detailFor === i) detail.replaceChildren(head, ...nodes);
    }
    function sync() {
      const v = visible();
      range.max = v.length + 1;
      range.value = sel ? v.indexOf(sel) + 1 : v.length + 1;
      prev.disabled = !v.length || v.indexOf(sel) === 0; next.disabled = !sel;
      label.textContent = sel ? (sel.end_s == null ? `entry ${v.indexOf(sel) + 1} of ${v.length}` : `${num(sel.end_s)} s`) : 'end';
      lane.replaceChildren(lanes(tl.items, sel, choose, lane.clientWidth || 800));
      if (tree.nodes.length) {
        const upto = !sel ? null : sel.event != null ? x => x.event <= sel.event : x => x.t_s != null && sel.end_s != null && x.t_s <= sel.end_s;
        treeWhen.textContent = !tree.steps.length ? 'No execution events were logged for this tree' : sel ? `States at ${sel.end_s == null ? 'the selected entry' : num(sel.end_s) + ' s'}` : 'Last result of every node';
        treeBox.replaceChildren(treeEl(tree, upto, !!sel));
      }
      for (const tr of table.querySelectorAll('tr[data-seq]')) tr.setAttribute('aria-selected', sel && +tr.dataset.seq === sel.seq ? 'true' : 'false');
    }
    function drawTable() {
      table.replaceChildren(h('table', {}, h('thead', {}, h('tr', {}, h('th', {class: 'n'}, 'Time, s'), h('th', {}, 'Kind'), h('th', {}, 'What'), h('th', {}, 'Outcome'), h('th', {class: 'wide'}, 'Details'))),
        h('tbody', {}, visible().map(i => h('tr', {class: 'pick', 'data-seq': i.seq, tabindex: 0, onclick: () => choose(i), onkeydown: x => { if (x.key === 'Enter') choose(i); }},
          h('td', {class: 'n'}, i.end_s == null ? '-' : num(i.end_s)), h('td', {}, {vlm: 'VLM', skill: 'Skill', node: 'Tree'}[i.kind]), h('td', {}, itemTitle(i)), h('td', {}, itemState(i)),
          h('td', {class: 'wide'}, i.message || (i.status === 'ok' && i.failure_code) || (i.kind === 'vlm' ? `${sec(i.wall_s)}, ${i.tokens_in ?? '?'} tokens in, ${i.tokens_out ?? '?'} out` : i.kind === 'skill' && i.sim_duration != null ? `moved ${sec(i.sim_duration)}, planned ${sec(i.plan_wall_s, 2)}` : '')))))));
    }
    const allBox = h('input', {type: 'checkbox', checked: all, onchange: () => { all = allBox.checked; if (sel && !visible().includes(sel)) sel = null; drawTable(); sync(); }});
    const fact = (t, v) => [h('div', {}, h('dt', {}, t), h('dd', {}, v))];
    const r = tl.run_summary, truth = d.truth_end && Array.isArray(d.truth_end.in_box) ? d.truth_end.in_box : null;
    const cubes = d.scene && d.scene.cubes ? Object.keys(d.scene.cubes) : [];
    const clash = e.is_result && e.claimed_success != null && e.claimed_success !== (e.status === 'success');
    const media = EXPORT && e.links.video ? EXPORT.media[e.links.video] : e.links.video ? {src: e.links.video} : null;
    const lazy = (title, load) => { const pre = h('pre', {}, 'Loading'); let done = false;
      return h('details', {ontoggle: async ev => { if (ev.target.open && !done) { done = true; try { pre.textContent = await load(); } catch (x) { pre.textContent = x.message; } } }}, h('summary', {}, title), pre); };
    root.replaceChildren(...[
      fakeBanner(e), problems(e.problems),
      e.status === 'infra' ? h('div', {class: 'banner bad'}, h('b', {}, 'Infrastructure error, not a result. '), e.error) : null,
      h('div', {class: 'head'}, h('p', {}, link(`#/run/${enc(e.run)}`, e.run)), h('h1', {}, e.episode, ' ', result(e)),
        h('p', {class: 'muted'}, `${e.policy ?? 'unknown policy'}, phase ${PHASES[e.phase] ?? e.phase ?? 'unknown'}, model ${e.model ?? 'unknown'}, started ${when(e.started)}.`,
          e.status === 'in_progress' && !EXPORT ? ' This page updates while the episode runs.' : ''),
        e.failure ? h('p', {}, h('b', {}, 'Failure: '), h('span', {class: 'err'}, e.failure)) : null,
        clash ? h('p', {class: 'err'}, `The policy ${e.claimed_success ? 'reported success, but the scorer disagrees' : 'did not report success, but all cubes are in the box'}.`) : null,
        apiLinks([['digest.md', e.links.digest], ['timeline', e.links.timeline], ['tree', e.links.tree], ['raw file', e.is_result || e.status === 'infra' ? e.links.raw : null], ['VLM calls', e.links.vlm_calls]])),
      h('section', {}, h('dl', {class: 'facts'}, fact('Total time', sec(e.total_s)), fact('Motion', sec(e.motion_sim_s)), fact('VLM', sec(e.vlm_wall_s)), fact('Planning', sec(e.plan_wall_s)),
        fact('VLM calls', e.vlm_calls ?? '-'), fact('Retries', e.retries ?? '-'), fact('Tokens in / out', `${e.tokens_in ?? '-'} / ${e.tokens_out ?? '-'}`), fact('Listed cost', e.listed_cost_usd == null ? '-' : `$${e.listed_cost_usd.toFixed(3)}`)),
        e.total_s != null ? h('div', {}, h('p'), split(e), h('p'), partLegend()) : null,
        truth ? h('p', {class: 'muted'}, `In the box at the end (ground truth): ${truth.join(', ') || 'none'}.${cubes.some(c => !truth.includes(c)) ? ` Not boxed: ${cubes.filter(c => !truth.includes(c)).join(', ')}.` : ''}`) : null,
        r ? h('p', {class: 'muted'}, `Executor: ${r.success ? 'tree succeeded' : 'tree failed with ' + (r.failure_code || 'no code')}${r.infrastructure ? ' (infrastructure)' : ''}; ${r.looks ?? '?'} looks, ${r.skill_calls ?? '?'} skill calls; done ${r.done.join(', ') || 'none'}; failed at least once ${r.failed.join(', ') || 'none'}.${r.message ? ' ' + r.message : ''}${r.errors.length ? ' Errors: ' + r.errors.join('; ') : ''}`) : null),
      h('section', {}, h('h2', {}, 'Timeline'), lane, h('div', {class: 'scrub'}, prev, range, next, label),
        h('p', {class: 'muted'}, `${tl.axis[0].toUpperCase()}${tl.axis.slice(1)}. The simulation can run slower or faster than the clock, so bars here are not the simulated motion times above.`), tl.notes.map(n => h('p', {class: 'muted'}, n))),
      h('div', {class: tree.nodes.length || tree.error ? 'cols' : ''},
        tree.nodes.length || tree.error ? h('section', {}, h('h2', {}, 'Behavior tree'), h('p', {class: 'muted'}, `This is ${tree.source}. `, tree.new_environment == null ? '' : tree.new_environment ? `Written in this episode (${tree.why || 'no reason logged'}). ` : 'Reused from an earlier run. ', treeWhen, '. A failed node is not always a fault: a fallback tries its next child, and a loop ends when its condition fails.'),
          tree.error ? h('p', {class: 'err'}, `Tree XML ${tree.error}`) : null, treeBox,
          tree.segments.length ? h('details', {}, h('summary', {}, 'Segments the VLM called fixed or variable'), grid(['Segment', 'Kind', 'Recording', 'Reason'], tree.segments.map(x => [x.name, x.kind, x.recording ?? '-', x.reason]))) : null,
          h('details', {}, h('summary', {}, 'Tree XML'), h('pre', {}, String(tree.xml ?? '')))) : null,
        h('section', {}, h('h2', {}, 'Selected entry'), detail)),
      h('section', {}, h('div', {class: 'row spread filters'}, h('h2', {}, 'All entries'), tree.steps.length ? h('label', {}, allBox, 'Every tree node event') : null), table),
      media ? h('section', {}, h('h2', {}, 'Video'), h('video', {controls: true, preload: 'metadata', src: media.src}), h('p', {class: 'muted'}, tl.items.some(i => i.video_s != null) ? 'Plays in simulated time and starts before the episode. Select a skill or tree entry above to jump to it.' : 'Plays in simulated time and starts before the first entry, so it is not aligned with the timeline.'))
        : e.has_video ? h('section', {}, h('h2', {}, 'Video'), h('p', {class: 'muted'}, 'Left out of this export.')) : null,
      h('section', {}, h('h2', {}, 'Raw data'), d.trace ? lazy('Python traceback', async () => String(d.trace)) : null, lazy('Digest for language models', () => text(e.links.digest)),
        lazy('Scene, ground truth and policy details', async () => JSON.stringify({scene: d.scene, truth_start: d.truth_start, truth_end: d.truth_end, details: d.details}, null, 1)),
        e.status === 'unreadable' ? lazy('Broken result file, as it is', () => text(e.links.raw)) : e.is_result || e.status === 'infra' ? lazy('Result file', async () => JSON.stringify(await api(e.links.raw), null, 1)) : null),
    ].filter(Boolean));
    drawTable();
    sync();
    const first = sel || tl.items.find(i => BAD.includes(i.status) && i.failure_code !== 'no_recording' && i.kind !== 'node') || [...tl.items].reverse().find(i => i.kind === 'vlm') || tl.items[0];
    if (first) showDetail(first); else detail.replaceChildren(h('p', {class: 'muted'}, 'Nothing logged yet.'));
    return sync;
  }
  let sync = draw();
  whenShown(() => sync());
  onResize(() => sync());
  if (d.summary.status === 'in_progress') every(3000, async () => {
    const was = [d.timeline.items.length, d.summary.status], fresh = await api(`/api/episodes/${enc(id)}`);
    if (!alive() || fresh.timeline.items.length === was[0] && fresh.summary.status === was[1]) return;
    const key = sel && [sel.kind, sel.call, sel.event, sel.step].join(), y = scrollY;
    d = fresh;
    sel = key ? d.timeline.items.find(i => [i.kind, i.call, i.event, i.step].join() === key) || null : null;
    sync = draw();
    scrollTo(0, y);
  });
  return root;
}

// ---- compare
function barChart(rows, parts, width, unit) {
  const left = Math.min(190, width * 0.42), W = Math.max(280, width), max = Math.max(...rows.map(r => r.total ?? 0), 1), right = 48;
  const x = v => left + (W - left - right) * v / max, step = [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000].find(v => max / v <= Math.max(2, (W - left) / 80)) || 10000;
  let y = 4;
  const marks = [];
  rows.forEach((r, k) => {
    if (k && r.group !== rows[k - 1].group) y += 10;
    marks.push(s('text', {class: 'strong', x: 0, y: y + 13}, r.label));
    if (r.total == null) marks.push(s('text', {x: left + 6, y: y + 13}, 'not measured'));
    else {
      let a = left;
      const shown = parts.filter(p => r[p[0]] > 0), g = s('g', {class: 'mark', tabindex: 0, role: 'link', 'aria-label': `${r.label}: ${num(r.total)} ${unit}`, onclick: () => { location.hash = `#/episode/${enc(r.id)}`; },
        onkeydown: e => { if (e.key === 'Enter') location.hash = `#/episode/${enc(r.id)}`; }}, s('rect', {class: 'hit', x: 0, y: y - 2, width: W, height: 22}));
      shown.forEach((p, i) => {
        const w = x(r[p[0]]) - left, end = i === shown.length - 1, u = Math.max(0.5, w - (end ? 0 : 2)), c = end ? Math.min(4, u) : 0;
        g.append(s('path', {class: p[1], d: `M${a} ${y + 2}h${u - c}q${c} 0 ${c} ${c}v${14 - 2 * c}q0 ${c} ${-c} ${c}h${-(u - c)}z`}));
        a += w;
      });
      g.append(s('text', {class: 'strong', x: a + 5, y: y + 13}, unit === 's' ? num(r.total, 0) : String(r.total)));
      marks.push(hint(g, [`${num(r.total, unit === 's' ? 1 : 0)} ${unit}`, r.title, ...(parts.length > 1 ? parts.map(p => `${p[2]}: ${num(r[p[0]])}`) : [])]));
    }
    y += 21;
  });
  const H = y + 20, svg = s('svg', {class: 'chart', viewBox: `0 0 ${W} ${H}`, height: H, role: 'group', 'aria-label': `${unit} per episode. The table "Every episode" has the same values.`});
  for (let t = 0; t <= max; t += step) svg.append(s('line', {class: t ? 'grid' : 'axis', x1: x(t), x2: x(t), y1: 0, y2: y}), s('text', {x: x(t), y: H - 4, 'text-anchor': 'middle'}, String(t)));
  svg.append(...marks);
  return svg;
}
function dropChart(eps, width) {
  const drops = eps.flatMap(e => e.drops.map((d, i) => ({...d, e, i}))).filter(d => d.success && d.motion_sim_s != null && d.plan_wall_s != null).map(d => ({...d, t: d.motion_sim_s + d.plan_wall_s}));
  if (!drops.length) return h('p', {class: 'muted'}, 'No successful drop with measured times yet.');
  const W = Math.max(280, width), left = 76, max = Math.max(...drops.map(d => d.t)) * 1.05, x = v => left + (W - left - 14) * v / max, H = 104;
  const svg = s('svg', {class: 'chart', viewBox: `0 0 ${W} ${H}`, height: H, role: 'group', 'aria-label': 'Seconds per successful drop, planned and replayed'});
  const step = [0.5, 1, 2, 5, 10, 20, 50].find(v => max / v <= Math.max(3, W / 90)) || 100;
  for (let t = 0; t <= max; t += step) svg.append(s('line', {class: t ? 'grid' : 'axis', x1: x(t), x2: x(t), y1: 0, y2: 82}), s('text', {x: x(t), y: H - 6, 'text-anchor': 'middle'}, `${t} s`));
  ['planned', 'replayed'].forEach((m, r) => {
    const y = 22 + r * 40;
    svg.append(s('text', {class: 'strong', x: 0, y: y + 4}, m));
    for (const d of drops.filter(q => q.mode === m)) {
      svg.append(hint(s('g', {class: 'mark', tabindex: 0, 'aria-label': `${m} ${num(d.t, 2)} s`}, s('circle', {class: 'focus ring motion', cx: x(d.t), cy: y, r: 5}), s('circle', {class: 'hit', cx: x(d.t), cy: y, r: 12})),
        [sec(d.t, 2), `${m} drop in ${d.e.id.split(':').pop()}`, `motion ${sec(d.motion_sim_s, 2)} simulated, planning ${sec(d.plan_wall_s, 2)}`]));
    }
  });
  return svg;
}
async function compareView(id) {
  const runs = (await api('/api/runs')).items;
  if (!runs.length) return h('p', {}, 'No runs yet.');
  const run = runs.find(r => r.id === id) || (id ? null : [...runs].sort((a, b) => (b.created || 0) - (a.created || 0))[0]);
  if (!run) throw new Error(`No run ${id}`);
  const body = h('div');
  let c, redraw = () => {};
  const flip = t => {  // the two policies side by side
    const cols = t.rows.map(r => r[0]);
    return grid(['', ...cols], t.head.slice(1).map((m, i) => [m, ...t.rows.map(r => r[i + 1])]), {rowHead: true});
  };
  async function draw() {
    c = await api(run.links.compare);
    const t = c.tables, sec_ = (key, extra) => t[key] ? h('section', {}, h('h2', {}, t[key].title), t[key].note ? h('p', {class: 'muted'}, t[key].note) : null, extra, key === 'policy' ? flip(t[key]) : grid(t[key].head, t[key].rows, {tight: true})) : null;
    const eps = [...c.episodes].sort((a, b) => (a.scene ?? 0) - (b.scene ?? 0) || POLICIES.indexOf(a.policy) - POLICIES.indexOf(b.policy));
    const rows = eps.map(e => ({...e, group: e.scene, label: `${e.scene} ${e.phase} ${e.policy}${e.success ? '' : ` (${e.cubes_in_box}/${e.cubes_total})`}`, title: `${e.id.split(':').pop()}, ${e.cubes_in_box}/${e.cubes_total} cubes boxed`}));
    const time = h('div'), calls = h('div'), drops = h('div');
    body.replaceChildren(...[fakeBanner(c), partialBanner(c), h('div', {class: 'head'}, h('h1', {}, 'vlm_bt and vlm_only', ' ', fakeTag(c)), h('p', {class: 'muted'}, link(`#/run/${enc(run.id)}`, run.id)),
      c.notes.map(n => h('p', {class: 'muted'}, n)), apiLinks([['compare.md', run.links.compare_md], ['compare JSON', run.links.compare]])),
    c.left_out.length ? h('section', {}, h('h2', {}, 'Left out of the figures'), c.left_out.map(o => h('p', {}, epLink(o.episode), `: ${o.reason}`))) : null,
    sec_('policy'),
    rows.length ? h('div', {class: 'cols even'},
      h('section', {}, h('h2', {}, 'Time per episode, seconds'), h('p', {class: 'muted'}, 'One bar per episode: scene, phase, policy. (1/4) marks episodes with cubes left on the table; a short bar is then no advantage.'), partLegend(), time),
      h('section', {}, h('h2', {}, 'VLM calls per episode'), h('p', {class: 'muted'}, 'Same episodes, same order.'), calls)) : h('section', {}, h('p', {}, 'No finished episodes to compare yet.')),
    sec_('first_later'), sec_('drops', drops), sec_('phase'),
    rows.length ? h('section', {}, h('h2', {}, 'Every episode'), grid(['Episode', 'Cubes', 'Total s', 'Motion s', 'VLM s', 'Planning s', 'VLM calls'],
      eps.map(e => [epLink(e.id, e.id.split(':').pop()), h('span', {class: e.success ? 'ok' : 'fail'}, `${e.cubes_in_box}/${e.cubes_total}`), ...['total_s', 'motion_sim_s', 'vlm_wall_s', 'plan_wall_s'].map(k => e[k] == null ? 'not measured' : num(e[k])), e.vlm_calls ?? '-']))) : null,
    h('p', {class: 'muted'}, `Infrastructure attempts, not counted: ${c.infra_attempts}.`)].filter(Boolean));
    redraw = () => {
      if (!rows.length) return;
      time.replaceChildren(barChart(rows.map(r => ({...r, total: r.total_s})), PARTS, time.clientWidth || 500, 's'));
      calls.replaceChildren(barChart(rows.map(r => ({...r, total: r.vlm_calls})), [['vlm_calls', 'vlm', 'VLM calls']], calls.clientWidth || 500, 'calls'));
      if (t.drops) drops.replaceChildren(h('p', {class: 'muted'}, 'Each dot is one successful drop: motion (simulated) plus planning (wall).'), dropChart(eps, drops.clientWidth || 500), h('p'));
    };
    redraw();
  }
  await draw();
  whenShown(() => redraw());
  onResize(() => redraw());
  if (c.partial !== false) every(6000, async () => { const f = await api(run.links.compare); if (JSON.stringify(f) !== JSON.stringify(c)) { const y = scrollY; await draw(); scrollTo(0, y); } });
  const pick = runs.length > 1 ? h('p', {}, h('label', {}, 'Run ', h('select', {onchange: e => { location.hash = `#/compare/${enc(e.target.value)}`; }}, runs.map(r => h('option', {value: r.id, selected: r.id === run.id}, r.id))))) : null;
  return [pick, body];
}

// ---- live
async function liveView(_, alive) {
  const now = h('section'), ros = h('section'), log = h('div', {class: 'list'}), events = [];
  const cams = ['overhead', 'scene'].map(n => ({n, img: h('img', {class: 'cam', alt: `Live ${n} camera`, hidden: true}), note: h('p', {class: 'muted'})}));
  let after = 0, shownCall = '', treeKey = '';
  const status = h('div'), call = h('div'), tree = h('div', {class: 'scroll'});
  now.append(h('h2', {}, 'Episode in progress'), status, h('div', {class: 'cols even'}, call, tree));
  async function tick() {
    const d = await api(`/api/live?after=${after}`);
    if (!alive()) return;
    if (!d.running.length) {
      status.replaceChildren(h('p', {}, 'No episode is running. This page watches the runs directory and updates by itself.'));
      call.replaceChildren(); tree.replaceChildren(); shownCall = treeKey = '';
    } else {
      const {summary: e, last_call: c, progress: p} = d.running[0];
      status.replaceChildren(...[fakeBanner(e), h('p', {}, epLink(e.id), ' ', fakeTag(e), ` ${e.policy}, phase ${e.phase}. ${plural(e.vlm_calls, 'VLM call')}, ${sec(e.vlm_wall_s)} of VLM time so far. ${p.finished} of ${p.planned ?? 'unknown'} episodes finished.`),
        d.running.length > 1 ? h('p', {}, 'Also running: ', d.running.slice(1).map(r => [epLink(r.summary.id), ' '])) : null].filter(Boolean));
      if (!c) { shownCall = ''; call.replaceChildren(h('p', {class: 'muted'}, 'No VLM call logged yet.')); }
      if (c && c.id !== shownCall) { shownCall = c.id; const full = await api(c.links.self); if (alive()) call.replaceChildren(h('h2', {}, 'Latest VLM call'), callEl(full)); }
      const key = `${e.id} ${d.last_event} ${e.vlm_calls}`;
      if (key !== treeKey) { treeKey = key; const t = await api(e.links.tree); if (alive()) tree.replaceChildren(...(t.nodes.length ? [h('h2', {}, 'Behavior tree'), h('p', {class: 'muted'}, `This is ${t.source}. ${t.steps.length ? '' : 'No live events received for it yet.'}`), treeEl(t, null, true)] : [])); }
    }
    ros.replaceChildren(...[h('h2', {}, 'ROS'), h('p', {}, d.ros.available ? `Listening on /bt/events and /agent/status. ${plural(d.ros.events_received, 'event')} received${d.ros.last_event_age_s == null ? '' : `, the last one ${num(d.ros.last_event_age_s, 0)} s ago`}.`
      : `${d.ros.reason}. The rest of the console works from the files.`), d.ros.agent_status ? h('p', {}, h('b', {}, 'Agent status: '), d.ros.agent_status, h('span', {class: 'muted'}, ` (${num(d.ros.agent_status_age_s, 0)} s ago)`)) : null].filter(Boolean));
    if (d.last_event < after) events.length = 0;  // the server was restarted
    after = d.last_event;
    if (d.events.length || !log.firstChild) {
      events.unshift(...d.events.reverse());
      events.length = Math.min(events.length, 200);
      log.replaceChildren(events.length ? grid(['Event', 'Node', 'Change', 'Details'], events.map(e => [e.n, e.name === e.node ? e.node : `${e.name} (${e.node})`, `${e.from} to ${e.to}`, [e.auto ? 'automatic' : '', e.cube, e.failure_code, e.message].filter(Boolean).join(', ') || '-']))
        : h('p', {class: 'muted'}, 'No events received since this server started.'));
    }
    for (const c of cams) {
      if (!d.ros.available) { c.note.textContent = 'Not available without ROS.'; continue; }
      const probe = new Image();
      probe.onload = () => { c.img.src = probe.src; c.img.hidden = false; c.note.textContent = ''; };
      probe.onerror = () => { c.img.hidden = true; c.note.textContent = 'No image received yet.'; };
      probe.src = `/api/live/camera/${c.n}?t=${Date.now()}`;
    }
  }
  await tick();
  every(2000, tick);
  return [h('div', {class: 'head'}, h('h1', {}, 'Live')), now, h('div', {class: 'cols even'}, cams.map(c => h('section', {}, h('h2', {}, `${c.n === 'scene' ? 'Scene' : 'Overhead'} camera`), c.img, c.note))), ros, h('section', {}, h('h2', {}, 'Tree events, newest first'), log)];
}

// ---- start
const root = document.documentElement;
try { const t = localStorage.getItem('theme'); if (t) root.dataset.theme = t; } catch { /* storage blocked */ }
document.getElementById('theme').addEventListener('click', () => {
  const dark = root.dataset.theme ? root.dataset.theme === 'dark' : matchMedia('(prefers-color-scheme: dark)').matches;
  root.dataset.theme = dark ? 'light' : 'dark';
  try { localStorage.setItem('theme', root.dataset.theme); } catch { /* storage blocked */ }
});
if (EXPORT) {
  const i = EXPORT.info;
  document.getElementById('notice').append(h('div', {class: 'banner'}, `Static copy of ${i.run}, made ${when(i.made)}. It does not update. Images are reduced.`,
    i.left_out.length ? h('details', {}, h('summary', {}, `${plural(i.left_out.length, 'item')} left out`), i.left_out.map(x => h('div', {}, x))) : null));
}
addEventListener('hashchange', route);
route();
