/* DOM integration exercising real Flask responses with an in-process Canvas stub.
 * Run node tests/ui.test.mjs with jsdom installed (e.g. Ubuntu node-jsdom).
 */
import assert from "node:assert/strict";
import {randomUUID} from "node:crypto";
import {spawnSync} from "node:child_process";
import {readFileSync} from "node:fs";
import {createRequire} from "node:module";
import {fileURLToPath} from "node:url";

const {JSDOM, VirtualConsole} = createRequire(import.meta.url)("jsdom");
const root = fileURLToPath(new URL("../", import.meta.url));
const code = `
import sys
from app import app
with app.test_client() as client:
    method, path, body = sys.argv[1:]
    response = client.open(path, method=method, data=body, content_type="application/json")
    print(response.status_code)
    sys.stdout.write(response.get_data(as_text=True))
`;
function flask(path, options = {}) {
  const result = spawnSync(process.env.TEST_PYTHON || "python3",
    ["-c", code, options.method ?? "GET", path, options.body ?? ""],
    {cwd: root, encoding: "utf8", stdio: ["ignore", "pipe", "pipe"], maxBuffer: 64 * 1024 * 1024,
      env: {...process.env, PYTHONDONTWRITEBYTECODE: "1"}});
  assert.equal(result.status, 0, result.stderr);
  const delimiter = result.stdout.indexOf("\n");
  const status = Number(result.stdout.slice(0, delimiter));
  const data = result.stdout.slice(delimiter + 1);
  return {data, ok: status >= 200 && status < 300, json: async () => JSON.parse(data)};
}

const virtualConsole = new VirtualConsole();
const domErrors = [];
virtualConsole.on("jsdomError", error => domErrors.push(error.message));
const {window} = new JSDOM(flask("/").data, {url: "http://localhost/", virtualConsole});
globalThis.window = window; globalThis.document = window.document;
globalThis.Option = window.Option;
Object.defineProperty(globalThis, "crypto", {value: {randomUUID}, configurable: true});
globalThis.fetch = async (path, options) => flask(path, options);
globalThis.ResizeObserver = class { observe() {} };
const frames = new Map();
let frameNumber = 0;
globalThis.requestAnimationFrame = callback => {frames.set(++frameNumber, callback); return frameNumber;};
globalThis.cancelAnimationFrame = id => frames.delete(id);
const canvas = window.HTMLCanvasElement.prototype;
Object.defineProperties(canvas, {
  clientWidth: {get() {return this.classList.contains("velocity") ? 220 : 680;}},
  clientHeight: {get() {return this.classList.contains("velocity") ? 110 : 450;}},
});
let paintCalls = 0;
canvas.getContext = function () {return new Proxy({}, {get: () => () => paintCalls++});};
canvas.getBoundingClientRect = () => ({left: 0, top: 0, width: 680, height: 450});
const $ = id => document.getElementById(id);
const tick = () => new Promise(resolve => setImmediate(resolve));

function frame(time = 100) {
  for (const [id, callback] of [...frames]) {
    frames.delete(id); callback(time);
  }
}
function change(target, value, type = "change") {
  target.value = value;
  target.dispatchEvent(new window.Event(type, {bubbles: true}));
  frame();
}
function choose(name) {
  document.querySelector(`[data-algorithm="${name}"]`).click();
}
function edit(tool, x, y) {
  const active = document.querySelector(`[data-tool="${tool}"]`);
  if (active.getAttribute("aria-pressed") !== "true") active.click();
  const view = $("map-primary");
  const a = view.map.world(0, 0), b = view.map.world(1, 1);
  view.setPointerCapture = () => {};
  view.dispatchEvent(new window.MouseEvent("pointerdown", {
    clientX: Math.round((x - a[0]) / (b[0] - a[0])),
    clientY: Math.round((y - a[1]) / (b[1] - a[1])),
  }));
  view.dispatchEvent(new window.Event("lostpointercapture"));
  frame();
}
async function run() {
  $("run").click();
  await tick();
  assert.notEqual($("status").textContent, "계산 중");
  if (!$("play").disabled && $("play").textContent === "일시정지") $("play").click();
}

// Load the browser-native modules without adding a Node module-mode file to deployment.
const moduleData = source => "data:text/javascript;base64," + Buffer.from(source).toString("base64");
const render = moduleData(readFileSync(new URL("../static/render.js", import.meta.url), "utf8"));
const education = moduleData(readFileSync(new URL("../static/education.js", import.meta.url), "utf8")
  .replace("./render.js", render));
await import(moduleData(readFileSync(new URL("../static/app.js", import.meta.url), "utf8")
  .replace("./render.js", render).replace("./education.js", education)));

assert.equal($("lesson-name").textContent, "A*");
assert.equal($("algorithms").childElementCount, 5);
const theoryPanel = $("theory-panel");
const theorySummary = theoryPanel.querySelector("summary");
assert.equal(theoryPanel.open, false);
assert.match($("theory-preview").textContent, /추정 비용/);
theorySummary.click();
assert.equal(theoryPanel.open, true);
assert.match($("theory").textContent, /A의 점수는 8, B는 6/);
assert.equal($("theory").querySelectorAll("ol li").length, 3);
assert(paintCalls > 0);
await run();
assert.match($("metrics").textContent, /목표 도달/);
$("next").click();
assert.match($("explanation").textContent, /노드 확장/);
const first = $("explanation").textContent;
$("prev").click();
assert.match($("explanation").textContent, /초기 상태/);
$("next").click();
assert.equal($("explanation").textContent, first);
change($("timeline"), 12, "input");
assert.match($("step-count").textContent, /^12 /);
change($("speed"), 4);
$("play").click();
frame(100); frame(220);
assert(Number($("timeline").value) > 12);
$("play").click();
$("last").click();
assert.match($("explanation").textContent, /목표 노드/);
$("play").click();
assert.equal(Number($("timeline").value), 0);
$("play").click();
change($("param-weight"), 2, "input");
assert.match($("message").textContent, /이전 실행/);
await run();
$("next").click();
assert.match($("explanation").textContent, /현재 가중치는 2/);

edit("start", 5, 5);
edit("goal", 18, 14);
assert.match($("map-points").textContent, /시작 \(5, 5\).*목표 \(18, 14\)/);
edit("add", 5, 5);
assert.match($("map-points").textContent, /6개/);
await run();
assert.match($("message").textContent, /시작점.*겹칩니다/);
edit("erase", 5, 5);
assert.match($("map-points").textContent, /5개/);
await run();
assert.match($("metrics").textContent, /목표 도달/);
change($("preset"), "maze");
change($("mode"), "grid");
await run();
$("next").click();
assert.equal($("reference-map").hidden, false);
assert.equal($("explanation").querySelectorAll(".compare-copy").length, 2);
assert.match($("metrics").textContent, /Dijkstra.*A\*/);

for (const [name, preset, description, example] of [
  ["dijkstra", "open", /누적 비용이 가장 작은/, /기록을 5 m로/],
  ["rrt", "avoid", /랜덤 샘플 생성/, /나뭇가지/],
  ["hybrid", "parking", /차량 자세/, /같은 위치에 멈춰 있어도/],
  ["dwa", "narrow", /속도 평가/, /0\.76~1\.24 m\/s/],
]) {
  choose(name);
  assert.equal(theoryPanel.open, true);
  assert.match($("theory").textContent, example);
  assert.equal($("theory").querySelectorAll("ol li").length, 3);
  assert.match($("theory").textContent, /시뮬레이션에서 확인하기/);
  theorySummary.click();
  assert.equal(theoryPanel.open, false);
  theorySummary.click();
  assert.equal(theoryPanel.open, true);
  change($("preset"), preset);
  await run();
  assert.match($("metrics").textContent, /목표 도달/);
  $("next").click(); frame();
  assert.match($("explanation").textContent, description);
  if (name === "dwa") {
    assert($("explanation").querySelector("canvas").samples.length > 0);
    const button = $("explanation").querySelector(".candidates button");
    button.click();
    assert($("explanation").querySelector('.candidates button[aria-pressed="true"]'));
    change($("preset"), "dead");
    await run();
    $("last").click();
    assert.equal($("status").textContent, "정체");
  }
}
$("reset").click();
assert.equal($("status").textContent, "실행 대기");
assert.equal($("timeline").disabled, true);
assert.deepEqual(domErrors, []);
console.log("DOM integration passed: 5 algorithms, real API, playback, editing, comparison, and failure recovery.");
