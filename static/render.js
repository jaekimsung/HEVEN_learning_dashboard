export const colors = {
  start: "#126247", goal: "#9f263c", obstacle: "#53647b", current: "#8a5a0c",
  visited: "#4269a3", open: "#188975", candidate: "#a75015", rejected: "#b63148",
  path: "#12284a", reverse: "#653c9d", analytic: "#12677b", tree: "#315d82",
};
const plotColors = {grid: "#dfe7f1", axis: "#53677e", border: "#8da1b8"};
const key = p => p.join(",");
const grid = name => name === "dijkstra" || name === "astar";
export const number = (value, digits = 2) => value == null ? "—" : Number(value.toFixed(digits)).toLocaleString("ko-KR", {maximumFractionDigits: digits});
export const position = p => "(" + p.slice(0, 2).map(x => number(x)).join(", ") + ")";
export const degrees = rad => rad * 180 / Math.PI;

export class Replay {
  constructor(trace) {
    this.trace = trace;
    this.nodes = new Map();
    this.history = [];
    this.tree = [];
    this.undo = [];
    this.index = 0;
    const {node, pose} = trace.initial;
    if (node) this.nodes.set(key(node.xy), node);
    if (trace.algorithm === "dwa" && pose) this.history.push(pose);
  }

  seek(target) {
    target = Math.min(target, this.trace.steps.length);
    while (this.index > target) {
      const restore = this.undo.pop();
      restore();
      this.index--;
    }
    while (this.index < target) {
      const event = this.trace.steps[this.index++];
      const changes = [];
      const historySize = this.history.length, treeSize = this.tree.length;
      const replace = (n, closed) => {
        const id = key(n.xy);
        changes.push([id, this.nodes.get(id)]);
        this.nodes.set(id, {...n, closed});
      };
      if (event.kind.startsWith("grid_")) {
        replace(event.node, true);
        for (const n of event.neighbors ?? []) {
          if (n.result === "updated" || n.result === "reopened") replace(n, false);
        }
      }
      if (event.kind === "rrt_check" && event.result === "accepted") this.tree.push(event.edge);
      if (event.kind === "hybrid_expand") this.history.push(event.pose);
      if (event.kind === "dwa_control" && event.selected !== null) this.history.push(event.after);
      this.undo.push(() => {
        for (let i = changes.length - 1; i >= 0; i--) {
          const [id, previous] = changes[i];
          if (previous) this.nodes.set(id, previous);
          else this.nodes.delete(id);
        }
        this.history.length = historySize;
        this.tree.length = treeSize;
      });
    }
    return this.trace.steps[this.index - 1];
  }
}


function context(canvas) {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (!w || !h) return null;
  const ratio = Math.min(window.devicePixelRatio || 1, 2);
  if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
    canvas.width = Math.round(w * ratio); canvas.height = Math.round(h * ratio);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return {ctx, w, h};
}


export function drawMap(canvas, env, algorithm, playback, index, layers, focused, resolution) {
  const surface = context(canvas);
  if (!surface) return;
  const {ctx, w, h} = surface;
  const hits = [];
  const scale = Math.min((w - 50) / env.width, (h - 46) / env.height);
  if (scale <= 0) return;
  const left = (w - env.width * scale) / 2;
  const bottom = (h + env.height * scale) / 2 - 3;
  const screen = ([x, y]) => [left + x * scale, bottom - y * scale];
  const world = (x, y) => [(x - left) / scale, (bottom - y) / scale];
  const top = screen([0, env.height])[1];
  const trace = playback?.trace;
  const current = playback?.seek(index);
  const info = (p, description) => hits.push({p: screen(p), description});
  const mark = (p, color, r = 3, description) => {
    const xy = screen(p);
    ctx.beginPath(); ctx.arc(...xy, r, 0, 2 * Math.PI);
    ctx.fillStyle = color; ctx.fill();
    if (description) hits.push({p: xy, description});
  };
  const append = path => {
    if (!path.length) return;
    ctx.moveTo(...screen(path[0]));
    for (let i = 1; i < path.length; i++) ctx.lineTo(...screen(path[i]));
  };
  const line = (path, color, width = 1, dash = []) => {
    ctx.beginPath(); append(path); ctx.lineWidth = width;
    ctx.strokeStyle = color; ctx.setLineDash(dash); ctx.stroke(); ctx.setLineDash([]);
  };
  ctx.font = "11px ui-monospace, monospace";
  ctx.textAlign = "center";
  ctx.fillStyle = "#fff";
  ctx.fillRect(left, top, env.width * scale, env.height * scale);
  const step = Math.max(1, Math.ceil(35 / scale));
  for (let x = 0; x <= env.width; x += step) {
    line([[x, 0], [x, env.height]], plotColors.grid);
    ctx.fillStyle = plotColors.axis; ctx.fillText(x, screen([x, 0])[0], bottom + 15);
  }
  ctx.textAlign = "right";
  for (let y = 0; y <= env.height; y += step) {
    line([[0, y], [env.width, y]], plotColors.grid);
    ctx.fillStyle = plotColors.axis; ctx.fillText(y, left - 6, screen([0, y])[1] + 3);
  }
  ctx.fillText("x (m)", w - 8, h - 6);
  ctx.textAlign = "left";
  ctx.fillText("y (m)", 7, Math.max(12, top - 6));
  ctx.strokeStyle = plotColors.border; ctx.lineWidth = 1;
  ctx.strokeRect(left, top, env.width * scale, env.height * scale);

  ctx.save();
  ctx.beginPath(); ctx.rect(left, top, env.width * scale, env.height * scale); ctx.clip();
  if (layers.obstacles) {
    for (const [x, y, r] of env.obstacles) {
      ctx.beginPath(); ctx.arc(...screen([x, y]), r * scale, 0, 2 * Math.PI);
      ctx.fillStyle = colors.obstacle; ctx.fill();
      ctx.strokeStyle = colors.obstacle; ctx.stroke();
      info([x, y], `장애물 ${position([x, y])} · r = ${number(r)} m`);
    }
  }
  const nodeInfo = (n) => `${position(n.xy)} · ${n.closed ? "Closed" : "Open"}\ng ${number(n.g)} · h ${number(n.h)} · f ${number(n.f)}\n부모 ${n.parent ? position(n.parent) : "—"}`;
  if (layers.search && playback && grid(algorithm)) {
    for (const n of playback.nodes.values()) {
      const [x, y] = screen(n.xy);
      const size = Math.max(2, Math.min(scale * (trace.configuration.resolution ?? resolution) * .75, 14));
      ctx.fillStyle = layers.heat
        ? `hsla(${190 + Math.min(n.g / Math.hypot(env.width, env.height), 1) * 95}, 66%, 42%, .57)`
        : (n.closed ? colors.visited : colors.open) + "80";
      ctx.fillRect(x - size / 2, y - size / 2, size, size);
      info(n.xy, nodeInfo(n));
    }
    if (current) {
      const n = current.node;
      for (const neighbor of current.neighbors ?? []) {
        if (neighbor.xy.some((v, axis) => v < 0 || v > [env.width, env.height][axis])) continue;
        const blocked = neighbor.result === "blocked";
        line([n.xy, neighbor.xy], blocked ? colors.rejected + "80" : colors.candidate, 1.1, blocked ? [3, 3] : []);
        mark(neighbor.xy, blocked ? colors.rejected : colors.candidate, 3,
          `이웃 ${position(neighbor.xy)} · ${neighbor.result}\n이전 g ${number(neighbor.old)} → 후보 g ${number(neighbor.g)}`);
      }
      if (n.parent) line([n.parent, n.xy], colors.visited, 2.3, [4, 2]);
      mark(n.xy, colors.current, 5, nodeInfo({...n, closed: true}));
    }
  }

  if (layers.search && playback && algorithm === "rrt") {
    ctx.beginPath();
    for (const edge of playback.tree) append(edge);
    ctx.strokeStyle = colors.tree + "a3"; ctx.lineWidth = 1.2; ctx.stroke();
    for (const edge of playback.tree) mark(edge.at(-1), colors.tree, 2,
      `트리 노드 ${position(edge.at(-1))}\n부모 ${position(edge[0])}`);
    if (current?.edge) {
      const color = current.result === "accepted" ? colors.start
        : current.result ? colors.rejected : colors.candidate;
      line(current.edge, color, 2.4, current.result && current.result !== "accepted" ? [4, 3] : []);
      info(current.edge.at(-1), `확장 끝 ${position(current.edge.at(-1))} · ${current.result ?? "검사 전"}`);
    }
    if (current?.nearest) mark(current.nearest, colors.current, 5, `최근접 노드 ${position(current.nearest)}`);
    if (current?.sample) mark(current.sample, colors.candidate, 4, `샘플 ${position(current.sample)}`);
  }

  if (layers.search && current?.candidates) {
    const {candidates, selected} = current;
    if (algorithm === "hybrid") {
      for (const pose of playback.history) mark(pose, colors.visited + "90", 2, `확장 자세 ${position(pose)} · ${number(degrees(pose[2]))}°`);
    }
    candidates.forEach((candidate, i) => {
      const rejected = candidate.collision || ["blocked", "reverse_disabled"].includes(candidate.result);
      const chosen = i === selected || candidate.result === "selected";
      const color = rejected ? colors.rejected : candidate.analytic ? colors.analytic : colors.candidate;
      const active = i === focused;
      ctx.globalAlpha = active || chosen ? 1 : rejected ? .42 : .58;
      line(candidate.path, chosen ? colors.analytic : color, chosen || active ? 2.7 : 1, rejected ? [3, 3] : []);
      ctx.globalAlpha = 1;
      const detail = algorithm === "dwa"
        ? `v ${number(candidate.v)} m/s · ω ${number(degrees(candidate.omega))} °/s`
        : candidate.analytic ? "Reeds–Shepp 연결" : `δ ${number(degrees(candidate.steer))}° · ${candidate.gear < 0 ? "후진" : "전진"}`;
      info(candidate.path.at(-1), `${detail}\n${rejected ? "탈락" : "비용 " + number(candidate.cost)}`);
    });
  }
  if (playback && algorithm === "dwa" && layers.path) line(playback.history, colors.path, 3);
  if (trace?.path.length && index >= trace.steps.length && algorithm !== "dwa" && layers.path) {
    if (algorithm === "hybrid") {
      for (let i = 1; i < trace.path.length; i++) {
        line([trace.path[i - 1], trace.path[i]], trace.directions[i] < 0 ? colors.reverse : colors.path, 3);
      }
    } else line(trace.path, colors.path, 3.2);
  }

  const car = (pose, dimensions, stroke) => {
    const [x, y, yaw] = pose, [front, back, width] = dimensions;
    const f = (u, v) => [x + u * Math.cos(yaw) - v * Math.sin(yaw), y + u * Math.sin(yaw) + v * Math.cos(yaw)];
    const corners = [[front, width / 2], [front, -width / 2], [-back, -width / 2], [-back, width / 2], [front, width / 2]];
    const shape = corners.map(([u, v]) => f(u, v));
    ctx.beginPath(); append(shape); ctx.fillStyle = stroke + "22"; ctx.fill();
    line(shape, stroke, 1.8);
    line([f(0, 0), f(front * .85, 0)], stroke, 2);
    line([f(front * .63, .25), f(front * .85, 0), f(front * .63, -.25)], stroke, 1.5);
  };
  if (algorithm === "hybrid") {
    const dimensions = trace?.initial.footprint ?? [3.3, 1, 2];
    const pose = current?.pose ?? [...env.start, env.start_yaw * Math.PI / 180];
    car([...env.goal, env.goal_yaw * Math.PI / 180], dimensions, colors.goal);
    car(pose, dimensions, current ? colors.current : colors.start);
    if (trace?.status === "success" && index >= trace.steps.length && trace.path.length) {
      car(trace.path.at(-1), dimensions, colors.path);
    }
  }
  if (algorithm === "dwa") {
    const pose = current?.after ?? [...env.start, env.start_yaw * Math.PI / 180];
    mark(pose, colors.current + "33", (trace?.initial.radius ?? .7) * scale);
    line([pose, [pose[0] + Math.cos(pose[2]), pose[1] + Math.sin(pose[2])]], colors.current, 2);
  }
  if (trace?.initial.node && key(trace.initial.node.xy) !== key(env.start)) {
    mark(trace.initial.node.xy, colors.start, 3, "격자 시작 노드 (스냅)");
  }
  if (trace?.initial.node && key(trace.initial.goal) !== key(env.goal)) {
    mark(trace.initial.goal, colors.goal, 3, "격자 목표 노드 (스냅)");
  }
  ctx.restore();

  for (const [point, color, text] of [[env.start, colors.start, "시작"], [env.goal, colors.goal, "목표"]]) {
    mark(point, color, 6, `${text} ${position(point)} m`);
    ctx.textAlign = screen(point)[0] > w - 65 ? "right" : "left";
    ctx.font = "bold 11px system-ui"; ctx.fillStyle = color;
    const [px, py] = screen(point);
    ctx.fillText(text, px + (ctx.textAlign === "right" ? -10 : 10), py - 8);
  }
  canvas.map = {world, hits};
}


export function drawVelocity(canvas, event, focus) {
  const surface = context(canvas);
  if (!surface) return;
  const {ctx, w, h} = surface;
  const [v0, v1, a0, a1] = event.window;
  const x = v => 27 + (w - 60) * (v1 === v0 ? .5 : (v - v0) / (v1 - v0));
  const y = a => h - 24 - (h - 45) * (a1 === a0 ? .5 : (a - a0) / (a1 - a0));
  ctx.strokeStyle = plotColors.border; ctx.strokeRect(26, 20, w - 59, h - 43);
  ctx.fillStyle = plotColors.axis; ctx.font = "10px system-ui";
  ctx.fillText("ω (°/s)", 5, 11);
  ctx.fillText(number(degrees(a1), 0), 3, 24);
  ctx.fillText(number(degrees(a0), 0), 3, h - 21);
  ctx.fillText(number(v0), 24, h - 8); ctx.fillText(number(v1) + " v", w - 49, h - 8);
  canvas.samples = [];
  event.candidates.forEach((c, i) => {
    const p = [x(c.v), y(c.omega)], selected = i === event.selected || i === focus;
    canvas.samples.push(p);
    ctx.beginPath(); ctx.arc(...p, selected ? 4 : 2.5, 0, 2 * Math.PI);
    ctx.fillStyle = selected ? colors.current : c.collision ? colors.rejected : colors.candidate;
    ctx.fill();
  });
}
