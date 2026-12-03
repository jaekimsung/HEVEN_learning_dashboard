import {colors, drawMap, number, position, Replay} from "./render.js";
import {element, fields, metricPanel, statusLabels, stepPanel} from "./education.js";

const $ = id => document.getElementById(id);
let catalog;
try {
  const response = await fetch("/api/catalog");
  if (!response.ok) throw new Error();
  catalog = await response.json();
} catch {
  $("message").hidden = false;
  $("message").textContent = "설정을 불러오지 못했습니다. 로컬 서버를 확인한 뒤 새로고침하세요.";
  throw new Error("Catalog unavailable");
}
const {parameters, presets, lessons} = catalog;
const state = {
  algorithm: "astar", mode: "single", preset: "avoid", environment: structuredClone(presets.avoid.environment),
  tool: null, revision: 0, environmentRevision: 0, run: null, result: null, index: 0, playing: false, error: "",
  layers: {search: true, path: true, obstacles: true, heat: false}, focus: [null, null], history: [],
};
const canvases = [$("map-primary"), $("map-secondary")];
const inputs = {};
const grid = () => ["dijkstra", "astar"].includes(state.algorithm);
const lesson = () => lessons[state.algorithm];
const maxIndex = () => Math.max(0, ...(state.result?.traces.map(t => t.steps.length) ?? []));
const dirty = () => state.result && state.result.revision !== state.revision;
const editsAfterRun = () => state.result && state.result.environmentRevision !== state.environmentRevision;
const names = names => names.map(key => lessons[key].title).join(", ");
const editMessages = {
  start: "맵을 클릭해 시작점을 놓으세요.", goal: "맵을 클릭해 목표점을 놓으세요.",
  add: "클릭하거나 드래그해 반경 0.65 m 장애물을 놓으세요.",
  erase: "지울 장애물을 클릭하거나 드래그하세요.",
};

for (const [key, info] of Object.entries(lessons)) {
  const button = element("button", info.title);
  button.type = "button"; button.dataset.algorithm = key;
  button.addEventListener("click", () => {
    if (key === state.algorithm) return;
    cancel();
    state.algorithm = key; state.result = null; state.index = 0; state.mode = "single"; state.playing = false;
    state.error = ""; state.focus = [null, null]; showResults(); drawLegend();
    updateStatic(); draw();
  });
  $("algorithms").append(button);
}
for (const [key, preset] of Object.entries(presets)) $("preset").add(new Option(preset.title, key));
$("preset").add(new Option("사용자 환경", "custom"));

function parameterHelp(spec) {
  const heading = element("h3", `${spec.label} · ${spec.symbol}`);
  const options = spec.options;
  const initial = options ? options[String(spec.default)] : `${spec.default} ${spec.unit}`.trim();
  const rows = [element("p", spec.meaning), element("p", `기본값 ${initial}`, "muted")];
  if (!options) {
    rows.push(element("p", `범위 ${spec.min}–${spec.max} ${spec.unit} · 간격 ${spec.step}`, "muted"),
      element("p", "값을 높이면 · " + spec.increase), element("p", "값을 낮추면 · " + spec.decrease));
  } else {
    rows.push(element("p", `선택지 · ${Object.values(options).join(" / ")}`));
  }
  rows.push(element("p", "실험 · " + spec.experiment));
  $("parameter-help").replaceChildren(heading, ...rows);
}

function createParameters() {
  for (const key of Object.keys(inputs)) delete inputs[key];
  const holder = $("parameters");
  holder.replaceChildren();
  const schema = parameters[state.algorithm];
  for (const [key, spec] of Object.entries(schema)) {
    const row = element("div", null, "param-row");
    const label = element("label", spec.label);
    label.htmlFor = `param-${key}`;
    const field = element(spec.options ? "select" : "input");
    field.id = label.htmlFor;
    if (spec.options) {
      for (const [value, title] of Object.entries(spec.options)) field.add(new Option(title, value));
    } else {
      field.type = "number"; field.min = spec.min; field.max = spec.max; field.step = spec.step;
      field.setAttribute("aria-label", `${spec.label} ${spec.unit}`.trim());
    }
    field.value = spec.default;
    field.addEventListener("focus", () => parameterHelp(spec));
    field.addEventListener("input", () => changed());
    const help = element("button", "?");
    help.type = "button"; help.title = `${spec.label} 설명`;
    help.setAttribute("aria-label", help.title);
    help.addEventListener("click", () => parameterHelp(spec));
    inputs[key] = field;
    row.append(label, field, help); holder.append(row);
  }
  parameterHelp(schema.weight ?? Object.values(schema)[0]);
}

function updateStatic() {
  for (const b of $("algorithms").children) b.setAttribute("aria-pressed", String(b.dataset.algorithm === state.algorithm));
  $("family").textContent = lesson().family;
  $("lesson-name").textContent = lesson().title;
  $("intro").textContent = lesson().intro;
  $("mode").options[1].disabled = !grid();
  $("mode").options[2].disabled = grid();
  $("mode").value = state.mode;
  $("yaw-control").hidden = !["hybrid", "dwa"].includes(state.algorithm);
  $("goal-yaw-label").hidden = state.algorithm !== "hybrid";
  $("heat-layer").hidden = !grid();
  createParameters();
  const {intro, state: form, formula, limit, use, experiment, change, fixed, observe, trend, question} = lesson();
  $("theory").replaceChildren(element("p", intro), fields([["상태", form]]),
    element("pre", formula, "formula"), element("p", limit), element("p", "적용 사례 · " + use));
  $("experiment").replaceChildren(element("h3", experiment),
    element("p", "변경 · " + change), element("p", "고정 · " + fixed),
    element("p", "관찰 · " + observe), element("p", trend), element("p", question, "callout"));
  mapFields();
}

function mapFields() {
  $("preset").value = state.preset;
  for (const key of ["width", "height", "start_yaw", "goal_yaw"]) $(key).value = state.environment[key];
  const {start, goal, obstacles} = state.environment;
  $("map-points").textContent = `시작 ${position(start)} · 목표 ${position(goal)} · 장애물 ${obstacles.length}개`;
  const preset = presets[state.preset];
  $("preset-notes").replaceChildren(...(preset ? [
    element("p", preset.purpose),
    element("p", preset.observation),
    element("p", "추천 · " + names(preset.recommended)),
    element("p", preset.trial),
  ] : [element("p", "직접 편집한 환경입니다.")]));
}

let frame;
function changed(environment = false) {
  cancel();
  state.playing = false;
  state.revision++;
  if (environment) state.environmentRevision++;
  state.error = "";
  if (!frame) frame = requestAnimationFrame(() => { frame = 0; draw(); });
}

function cancel() {
  if (!state.run) return;
  const token = state.run;
  state.run = null;
  fetch(`/api/cancel/${token}`, {method: "POST"}).catch(() => {});
}

function setTool(tool) {
  state.tool = state.tool === tool ? null : tool;
  for (const button of $("edit-tools").children) button.setAttribute("aria-pressed", String(button.dataset.tool === state.tool));
  if (state.tool) $("maps").dataset.tool = state.tool;
  else delete $("maps").dataset.tool;
  if (state.tool) state.playing = false;
  draw();
}

function drawLegend() {
  const shared = [["start", "시작"], ["goal", "목표"], ["obstacle", "장애물"]];
  const types = grid() ? [["open", "Open"], ["visited", "Closed"], ["current", "현재"], ["candidate", "이웃"], ["rejected", "충돌"]]
    : state.algorithm === "rrt" ? [["tree", "트리"], ["current", "최근접"], ["candidate", "샘플·후보"], ["rejected", "충돌"]]
    : [["visited", state.algorithm === "dwa" ? "예측 후보" : "확장 자세"], ["current", "현재 차체"],
      ["candidate", "후보"], ["rejected", "탈락"], ["analytic", state.algorithm === "dwa" ? "선택 궤적" : "Reeds–Shepp"]];
  if (state.algorithm === "dwa") types.shift();
  if (state.mode === "reference") types.push(["open", "A* Open"], ["visited", "A* Closed"]);
  types.push(["path", state.algorithm === "dwa" ? "실제 이동" : "최종 경로"]);
  if (state.algorithm === "hybrid") types.push(["reverse", "후진 경로"]);
  $("legend").replaceChildren(...[...shared, ...types].map(([color, caption]) => {
    const item = element("span");
    const dot = element("i", null, "dot");
    dot.style.setProperty("--dot", colors[color]);
    item.append(dot, caption);
    return item;
  }));
}

function drawMaps() {
  const start = performance.now();
  const side = state.mode !== "single";
  $("reference-map").hidden = !side;
  $("maps").classList.toggle("compare", side);
  const shown = editsAfterRun() ? [] : state.result?.views ?? [];
  const algorithms = state.mode === "grid" ? ["dijkstra", "astar"] : [state.algorithm, "astar"];
  $("map-primary-title").textContent = side ? lessons[algorithms[0]].title : "";
  $("map-secondary-title").textContent = state.mode === "reference" ? "A* · 격자 참고 경로" : "A*";
  const env = state.environment;
  for (let i = 0; i < (side ? 2 : 1); i++) {
    drawMap(canvases[i], env, algorithms[i], shown[i], state.index, state.layers, state.focus[i],
      +inputs.resolution?.value || 1);
  }
  if (state.result) $("render-time").textContent = `맵 렌더 ${number(performance.now() - start)} ms`;
  else $("render-time").textContent = "";
}

function draw() {
  const maximum = maxIndex();
  const msg = state.error || (dirty()
    ? "설정이 바뀌었습니다. 표시된 지표는 이전 실행의 결과입니다. 실행을 눌러 새 설정을 적용하세요."
    : state.mode === "reference"
      ? "A* 참고 맵은 기본 격자·원형 충돌 모델을 사용합니다. 차량 조향, 동역학, 무작위 탐색을 포함한 문제의 지표는 서로 직접 순위를 매길 수 없습니다."
      : state.mode === "grid" ? "두 격자 탐색은 같은 해상도, 이동 모델, 충돌 반경과 간선 비용을 사용합니다." : "");
  $("message").hidden = !msg; $("message").textContent = msg;
  const status = $("status");
  const traces = state.result?.traces;
  const primary = traces?.[0];
  const atEnd = state.index === maximum;
  let label = "실행 대기", tone = "idle";
  if (state.error) {label = "입력·실행 오류"; tone = "bad";}
  else if (state.run) {label = "계산 중"; tone = "busy";}
  else if (dirty()) {label = "설정 변경"; tone = "busy";}
  else if (state.playing) {label = "재생 중"; tone = "good";}
  else if (primary && atEnd) {
    const good = traces.every(t => t.status === "success");
    label = traces.length > 1 ? good ? "비교 완료" : "비교 완료 · 결과 확인" : statusLabels[primary.status];
    tone = good ? "good" : "bad";
  } else if (primary) label = "일시정지";
  status.dataset.tone = tone; status.textContent = label;
  $("map-caption").textContent = editMessages[state.tool] ?? `${state.environment.width} × ${state.environment.height} m · 지점과 궤적 위에서 데이터를 확인하세요.`;
  $("run").disabled = !!state.run;
  $("play").disabled = !maximum || editsAfterRun();
  $("play").textContent = state.playing ? "일시정지" : atEnd && maximum ? "다시 재생" : state.index ? "이어서 재생" : "재생";
  $("timeline").disabled = !maximum || editsAfterRun(); $("timeline").max = maximum; $("timeline").value = state.index;
  $("step-count").textContent = `${state.index.toLocaleString()} / ${maximum.toLocaleString()}`;
  for (const id of ["first", "prev"]) $(id).disabled = $("timeline").disabled || state.index === 0;
  for (const id of ["next", "last"]) $(id).disabled = $("timeline").disabled || atEnd;
  $("step-tag").textContent = primary && !editsAfterRun() ? `STEP ${state.index}` : "대기";
  const explanation = [];
  if (traces && !editsAfterRun()) {
    traces.forEach((trace, i) => {
      const panel = stepPanel(trace, state.index, state.focus[i], (candidate, restoreFocus) => {
        state.playing = false; state.focus[i] = candidate; draw();
        if (restoreFocus) $("explanation").querySelectorAll(".compare-copy")[i]
          ?.querySelector('.candidates button[aria-pressed="true"]')?.focus({preventScroll: true});
      });
      if (traces.length > 1) panel.prepend(element("h4", `${lessons[trace.algorithm].title} · ${Math.min(state.index, trace.steps.length)} / ${trace.steps.length}`, "muted"));
      explanation.push(panel);
    });
  } else {
    explanation.push(element("h3", "탐색 단계 대기"), element("p",
      "실행 후 다음 단계 버튼이나 타임라인으로 실제 계산 과정을 확인하세요.", "muted"));
  }
  $("explanation").replaceChildren(...explanation);
  drawMaps();
}

function showResults() {
  const result = state.result;
  $("metrics").replaceChildren(...(result
    ? result.traces.map(trace => metricPanel(trace, lessons[trace.algorithm].title))
    : [element("p", "실행을 마치면 탐색과 경로 지표를 확인할 수 있습니다.", "muted")]));
  $("history-panel").hidden = !state.history.length;
  $("history").replaceChildren(...state.history.map(({time, trace}) => {
    const item = element("details");
    item.append(element("summary", `${time} · ${lessons[trace.algorithm].title} · ${statusLabels[trace.status]}`),
      metricPanel(trace, lessons[trace.algorithm].title),
      fields(Object.entries(trace.configuration).map(([key, value]) => {
        const spec = parameters[trace.algorithm][key];
        return [spec.label, spec.options ? spec.options[String(value)] : `${value} ${spec.unit}`.trim()];
      })));
    return item;
  }));
}

async function execute() {
  if (state.run) return;
  if (state.tool) setTool(state.tool);
  const token = crypto.randomUUID();
  const revision = state.revision, environmentRevision = state.environmentRevision;
  state.run = token; state.playing = false; state.error = "";
  const request = {algorithm: state.algorithm, mode: state.mode, environment: state.environment,
    parameters: Object.fromEntries(Object.entries(inputs).map(([key, input]) => [key,
      input.type === "number" ? input.valueAsNumber : input.value]))};
  draw();
  try {
    const response = await fetch(`/api/run/${token}`, {method: "POST",
      headers: {"Content-Type": "application/json"}, body: JSON.stringify(request)});
    const data = await response.json();
    if (state.run !== token) return;
    if (!response.ok) throw new Error(data.error ?? "계산을 완료하지 못했습니다.");
    state.result = {traces: data.traces, views: data.traces.map(t => new Replay(t)), revision, environmentRevision};
    state.focus = [null, null]; state.index = 0;
    state.history = [
      ...data.traces.map(({algorithm, status, reason, configuration, metrics}) => ({
        time: new Date().toLocaleTimeString("ko-KR"),
        trace: {algorithm, status, reason, configuration, metrics},
      })),
      ...state.history,
    ].slice(0, 6);
    showResults();
    if (maxIndex()) startPlayback();
  } catch (error) {
    if (state.run === token) state.error = error.message;
  } finally {
    if (state.run === token) {state.run = null; draw();}
  }
}

function seek(index) {
  state.playing = false;
  state.index = Math.min(maxIndex(), Math.max(0, index));
  state.focus = [null, null]; draw();
}

let playFrame, lastTime, fractional;
function startPlayback() {
  if (state.index >= maxIndex()) state.index = 0;
  state.playing = true; lastTime = 0; fractional = 0;
  state.focus = [null, null];
  cancelAnimationFrame(playFrame);
  playFrame = requestAnimationFrame(animate);
}
function animate(now) {
  if (!state.playing) return;
  if (!lastTime) lastTime = now;
  const elapsed = now - lastTime;
  if (elapsed >= 48) {
    lastTime = now;
    const rate = Math.max(8, maxIndex() / 14) * +$("speed").value;
    fractional += Math.min(elapsed, 150) * rate / 1000;
    if (fractional >= 1) {
      const jump = Math.floor(fractional);
      fractional -= jump;
      state.index = Math.min(maxIndex(), state.index + jump);
      state.playing = state.index < maxIndex();
      draw();
    }
  }
  if (state.playing) playFrame = requestAnimationFrame(animate);
}

function loadPreset(key) {
  if (!presets[key]) return;
  state.environment = structuredClone(presets[key].environment);
  state.preset = key; mapFields(); changed(true);
}
$("preset").addEventListener("change", () => loadPreset($("preset").value));
$("defaults").addEventListener("click", () => {createParameters(); changed();});
$("load-experiment").addEventListener("click", () => {
  createParameters(); loadPreset(lesson().scenario);
  if (state.algorithm === "dijkstra") inputs.connectivity.value = "4";
});
$("mode").addEventListener("change", () => {
  cancel(); state.mode = $("mode").value; state.playing = false; state.result = null;
  state.index = 0; state.focus = [null, null]; state.error = ""; showResults(); drawLegend(); draw();
});
$("run").addEventListener("click", execute);
$("play").addEventListener("click", () => {
  if (state.playing) state.playing = false;
  else startPlayback();
  draw();
});
$("reset").addEventListener("click", () => {
  cancel(); state.playing = false; state.result = null; state.error = "";
  state.index = 0; state.focus = [null, null]; showResults(); draw();
});
$("first").addEventListener("click", () => seek(0));
$("prev").addEventListener("click", () => seek(state.index - 1));
$("next").addEventListener("click", () => seek(state.index + 1));
$("last").addEventListener("click", () => seek(maxIndex()));
$("timeline").addEventListener("input", e => seek(+e.target.value));
for (const box of document.querySelectorAll("[data-layer]")) box.addEventListener("change", () => {
  state.layers[box.dataset.layer] = box.checked; drawMaps();
});
for (const tool of $("edit-tools").children) tool.addEventListener("click", () => setTool(tool.dataset.tool));
for (const id of ["width", "height", "start_yaw", "goal_yaw"]) $(id).addEventListener("change", event => {
  const value = event.target.valueAsNumber;
  if (!Number.isFinite(value) || !event.target.checkValidity()) {mapFields(); return;}
  const e = state.environment;
  e[id] = value;
  if (id === "width" || id === "height") {
    const axis = id === "width" ? 0 : 1;
    for (const point of [e.start, e.goal]) point[axis] = Math.min(point[axis], value - 2);
    e.obstacles = e.obstacles.filter(o => o[axis] <= value);
  }
  state.preset = "custom"; mapFields(); changed(true);
});

$("clear").addEventListener("click", () => {
  state.environment = structuredClone(presets.open.environment);
  state.preset = "open"; mapFields(); changed(true);
});
$("random").addEventListener("click", () => {
  const e = state.environment, obstacles = [];
  for (let i = 0; i < 120 && obstacles.length < 17; i++) {
    const x = 1 + (e.width - 2) * Math.random(), y = 1 + (e.height - 2) * Math.random();
    const radius = .5 + .75 * Math.random();
    if ([e.start, e.goal].some(p => Math.hypot(x - p[0], y - p[1]) < radius + 4)) continue;
    if (obstacles.some(([ox, oy, r]) => Math.hypot(x - ox, y - oy) < radius + r)) continue;
    obstacles.push([x, y, radius]);
  }
  e.obstacles = obstacles; state.preset = "custom"; mapFields(); changed(true);
});

let dragging = null;
const tooltip = $("tooltip");
function edit(canvas, e) {
  const rect = canvas.getBoundingClientRect();
  const point = canvas.map?.world(e.clientX - rect.left, e.clientY - rect.top);
  if (!point) return;
  const env = state.environment;
  if (point.some((p, i) => p < 0 || p > [env.width, env.height][i])) return;
  const xy = point.map(p => Math.round(p * 10) / 10);
  if (state.tool === "start" || state.tool === "goal") env[state.tool] = xy;
  if (state.tool === "add") {
    if (env.obstacles.length >= 300 || env.obstacles.some(([x,y]) => Math.hypot(x - xy[0], y - xy[1]) < .6)) return;
    env.obstacles.push([...xy, .65]);
  }
  if (state.tool === "erase") {
    const i = env.obstacles.findLastIndex(([x,y,r]) => Math.hypot(x - xy[0], y - xy[1]) <= r + .15);
    if (i < 0) return;
    env.obstacles.splice(i, 1);
  }
  state.preset = "custom"; mapFields(); changed(true);
}
for (const canvas of canvases) {
  canvas.addEventListener("pointerdown", e => {
    if (!state.tool || e.button !== 0) return;
    edit(canvas, e);
    if (["add", "erase"].includes(state.tool)) {
      dragging = e.pointerId; canvas.setPointerCapture(e.pointerId);
    }
  });
  canvas.addEventListener("lostpointercapture", () => {dragging = null;});
  canvas.addEventListener("pointerleave", () => {tooltip.hidden = true;});
  canvas.addEventListener("pointermove", e => {
    if (dragging === e.pointerId && state.tool) {edit(canvas, e); return;}
    if (!canvas.map || e.pointerType === "touch") return;
    const rect = canvas.getBoundingClientRect();
    const x = e.clientX - rect.left, y = e.clientY - rect.top;
    const hit = canvas.map.hits.reduce((best, item) => {
      const distance = Math.hypot(item.p[0] - x, item.p[1] - y);
      return distance <= best.distance ? {distance, item} : best;
    }, {distance: 10});
    tooltip.hidden = !hit.item || !!state.tool;
    if (tooltip.hidden) return;
    const maps = $("maps").getBoundingClientRect();
    tooltip.textContent = hit.item.description;
    tooltip.style.left = Math.max(2, Math.min(maps.width - tooltip.offsetWidth - 5, e.clientX - maps.left + 12)) + "px";
    tooltip.style.top = Math.max(2, Math.min(maps.height - tooltip.offsetHeight - 5, e.clientY - maps.top + 10)) + "px";
  });
}

const resize = new ResizeObserver(drawMaps);
canvases.forEach(canvas => resize.observe(canvas));
updateStatic(); drawLegend(); showResults(); draw();
