import {degrees, drawVelocity, number, position} from "./render.js";

export function element(tag, text, kind) {
  const n = document.createElement(tag);
  if (text != null) n.textContent = text;
  if (kind) n.className = kind;
  return n;
}

export function fields(rows, cls = "kv") {
  const list = element("dl", null, cls);
  for (const [label, value] of rows) {
    const group = cls === "metric-list" ? element("div") : list;
    group.append(element("dt", label), element("dd", value));
    if (group !== list) list.append(group);
  }
  return list;
}

export function theoryContent(lesson) {
  const {example, steps, watch, terms} = lesson.theory;
  const order = element("ol", null, "theory-steps");
  order.append(...steps.map(step => element("li", step)));

  const content = document.createDocumentFragment();
  content.append(
    element("h3", "예시로 이해하기"), element("p", example),
    element("h3", "어떻게 동작하나요?"), order,
    element("h3", "시뮬레이션에서 확인하기"), element("p", watch),
    element("h3", "기호와 핵심 식"), element("pre", lesson.formula, "formula"),
    element("p", terms), element("p", "기록하는 상태 · " + lesson.state),
    element("h3", "활용과 한계"), element("p", lesson.use), element("p", lesson.limit),
  );
  return content;
}

const results = {
  updated: "비용 갱신", reopened: "다시 열기", kept: "기존 비용 유지", blocked: "충돌 또는 경계",
  valid: "충돌 없음", accepted: "후보 승인", selected: "최종 선택", reverse_disabled: "후진 제한",
  duplicate: "같은 노드",
};

export function stepPanel(trace, index, focus, selectCandidate) {
  const box = element("div", null, "compare-copy");
  const event = trace.steps[Math.min(index, trace.steps.length) - 1];
  if (!event) {
    box.append(element("p", trace.steps.length ? "초기 상태입니다. 재생하거나 다음 단계로 이동하세요." : trace.reason));
    return box;
  }
  if (event.kind.startsWith("grid_")) {
    const n = event.node, dijkstra = trace.algorithm === "dijkstra";
    box.append(element("h3", (event.kind === "grid_goal" ? "목표 노드 선택 " : "노드 확장 ") + position(n.xy)));
    box.append(element("p", dijkstra
      ? `Open Set에서 누적 비용이 가장 작은 노드를 선택했습니다. 현재 g = ${number(n.g)} m입니다.`
      : `Open Set의 최소 f = ${number(n.f)} m인 노드를 선택했습니다. 현재 가중치는 ${number(trace.configuration.weight)}입니다.`));
    const costs = dijkstra ? [["g(n)", number(n.g)]] : [["g(n)", number(n.g)], ["h(n)", number(n.h)], ["f(n)", number(n.f)]];
    box.append(fields([...costs, ["부모", n.parent ? position(n.parent) : "—"]]));
    if (event.neighbors) {
      const changed = event.neighbors.filter(n => n.result === "updated" || n.result === "reopened").length;
      box.append(element("p", `이웃 ${event.neighbors.length}개 중 ${changed}개를 갱신했습니다. Open ${event.open_count}개 · Closed ${event.closed_count}개.`));
      box.append(fields(event.neighbors.map(n => [
        position(n.xy), n.result === "blocked" ? results.blocked :
          `${n.old == null ? "∞" : number(n.old)} → ${number(n.g)} · ${results[n.result]}`,
      ])));
    }
    return box;
  }
  if (event.kind.startsWith("rrt_")) {
    const titles = {rrt_sample: "랜덤 샘플 생성", rrt_nearest: "최근접 노드 선택",
      rrt_steer: "확장 후보 생성", rrt_check: "간선 충돌 검사", rrt_connect: "목표 연결 검사"};
    box.append(element("h3", titles[event.kind]));
    const paragraphs = {
      rrt_sample: () => `반복 ${event.iteration}에서 ${event.biased ? "목표 편향으로 목표" : "맵 안에서 무작위로 샘플"} ${position(event.sample)}을 선택했습니다.`,
      rrt_nearest: () => `${position(event.nearest)}가 샘플과 가장 가깝습니다. 유클리드 거리 ${number(event.distance)} m입니다.`,
      rrt_steer: () => `${position(event.nearest)}에서 샘플 방향으로 최대 ${trace.configuration.step} m 연장합니다.`,
      rrt_check: () => event.result === "accepted" ? "유효 간선을 트리에 추가했습니다." :
        event.result === "duplicate" ? "확장 끝점이 최근접 노드와 같아 생략했습니다." : "간선이 장애물 또는 경계와 충돌해 버렸습니다.",
      rrt_connect: () => event.result === "accepted" ? "목표까지의 간선이 안전해 트리 부모를 따라 경로를 복원했습니다." : "목표까지 직선 간선에 충돌이 있어 탐색을 계속합니다.",
    };
    box.append(element("p", paragraphs[event.kind]()));
    if (event.edge) box.append(fields([["간선 끝", position(event.edge.at(-1))],
      ["검사 결과", results[event.result] ?? "검사 전"]]));
    return box;
  }

  function candidateList(selected, labels) {
    const details = element("details");
    details.append(element("summary", `후보 ${event.candidates.length}개 살펴보기`));
    const list = element("div", null, "candidates");
    event.candidates.forEach((c, index) => {
      const item = element("button", labels(c));
      item.type = "button";
      item.setAttribute("aria-pressed", String(index === selected));
      item.addEventListener("click", () => selectCandidate(index, true));
      list.append(item);
    });
    details.append(list);
    if (focus !== null) details.open = true;
    return details;
  }
  if (event.kind === "hybrid_expand") {
    const text = c => c.analytic ? "Reeds–Shepp" :
      `${c.gear < 0 ? "후진" : "전진"} · δ ${number(degrees(c.steer))}°`;
    const accepted = event.candidates.filter(c => c.result === "accepted").length;
    const rejected = event.candidates.filter(c => c.result === "blocked").length;
    box.append(element("h3", `차량 자세 ${position(event.pose)}`));
    box.append(element("p", `f가 가장 작은 자세를 선택했습니다. 후보 ${event.candidates.length}개 중 ${accepted}개를 큐에 넣었고 ${rejected}개가 충돌했습니다.`));
    box.append(fields([["방향 ψ", `${number(degrees(event.pose[2]))}°`],
      ["현재 기어 / 조향", `${event.gear < 0 ? "후진" : "전진"} / ${number(degrees(event.steer))}°`],
      ["g / h / f", [event.g, event.h, event.f].map(v => number(v)).join(" / ")],
      ["최소 회전반경", `${number(trace.configuration.wheelbase / Math.tan(trace.configuration.max_steer * Math.PI / 180))} m`]]));
    const selected = focus ?? event.candidates.findIndex(c => c.result === "selected");
    if (selected >= 0) {
      const candidate = event.candidates[selected];
      box.append(element("p", `${text(candidate)} · ${results[candidate.result]} · 비용 ${number(candidate.cost)}`, "callout"));
    }
    if (event.candidates.length) box.append(candidateList(selected, c => `${text(c)} · ${results[c.result]}`));
    return box;
  }

  if (event.kind === "dwa_control") {
    const [v0, v1, a0, a1] = event.window;
    box.append(element("h3", "속도 평가 및 한 틱 적용"));
    const chosen = event.candidates[event.selected];
    const count = event.candidates.filter(c => c.collision).length;
    box.append(element("p", `현재 속도와 가속도 한도로 창을 계산했습니다. 후보 ${event.candidates.length}개 중 ${count}개가 충돌했습니다.`));
    box.append(fields([["현재 위치", position(event.pose)],
      ["현재 v / ω", `${number(event.pose[3])} m/s / ${number(degrees(event.pose[4]))}°/s`],
      ["v 창 (m/s)", `${number(v0)} … ${number(v1)}`],
      ["ω 창 (°/s)", `${number(degrees(a0))} … ${number(degrees(a1))}`],
      ["적용 후 목표 거리", `${number(event.distance)} m`],
      ["시뮬레이션 시간", `${number(event.elapsed)} s`]]));
    box.append(element("p", chosen
      ? `최소 비용 입력 v = ${number(chosen.v)} m/s, ω = ${number(degrees(chosen.omega))}°/s를 적용했습니다.`
      : "안전 후보가 없어 제어 입력을 적용하지 않았습니다."));
    const velocity = element("canvas", null, "velocity");
    velocity.setAttribute("aria-label", "동적 속도 창의 후보 분포");
    box.append(velocity);
    const selected = focus ?? event.selected;
    requestAnimationFrame(() => drawVelocity(velocity, event, selected));
    velocity.addEventListener("click", e => {
      const sample = velocity.samples?.map(([x, y], i) => [Math.hypot(e.offsetX - x, e.offsetY - y), i])
        .sort((a, b) => a[0] - b[0])[0];
      if (sample && sample[0] < 14) selectCandidate(sample[1]);
    });
    if (selected != null) {
      const c = event.candidates[selected];
      box.append(fields([["선택해 보는 후보", c.collision ? "충돌로 제외" : `합계 ${number(c.cost, 3)}`],
        ["목표 방향 비용", number(c.heading, 3)], ["속도 비용", number(c.speed, 3)],
        ["장애물 비용", c.collision ? "∞" : number(c.obstacle, 3)], ["최소 표본 이격", `${number(c.clearance)} m`]]));
    }
    box.append(candidateList(selected, c => `v ${number(c.v)} · ω ${number(degrees(c.omega))}°/s · ${c.collision ? "충돌" : number(c.cost, 3)}`));
  }
  return box;
}

export const statusLabels = {
  success: "목표 도달", no_path: "후보 소진", budget: "탐색 예산 소진", timeout: "시간·스텝 초과",
  stuck: "정체", collision: "충돌", invalid: "입력 오류", cancelled: "취소",
};

const metricLabels = {
  expanded: ["확장 수", ""], discovered: ["발견 노드", ""], path_cost: ["경로 비용", ""],
  length_m: ["경로 길이", "m"], planning_ms: ["계산 + Trace 기록", "ms"], reverse_m: ["후진 거리", "m"],
  gear_changes: ["기어 변경", "회"], collision: ["실행 경로 충돌", ""], samples: ["샘플", "회"],
  accepted: ["승인 노드", ""], rejected: ["거절 확장", ""], tree: ["트리 크기", ""],
  control_steps: ["평가 스텝", ""], applied_steps: ["적용 스텝", ""], reached: ["목표 도달", ""],
  final_distance_m: ["최종 목표 거리", "m"], rejected_candidates: ["충돌 후보 합계", ""],
};

export function metricPanel(trace, title) {
  const box = element("div", null, "metric-group");
  box.append(element("h3", title + " · " + statusLabels[trace.status]), element("p", trace.reason, "muted"));
  const entries = Object.entries(trace.metrics).filter(([k]) => metricLabels[k]).map(([k, v]) => {
    let [name, unit] = metricLabels[k];
    if (k === "length_m" && trace.algorithm === "dwa") name = "실제 이동 거리";
    if (k === "path_cost" && ["dijkstra", "astar"].includes(trace.algorithm)) unit = "m";
    return [name, typeof v === "boolean" ? v ? "예" : "아니요" : `${number(v)} ${unit}`.trim()];
  });
  box.append(fields(entries, "metric-list"));
  return box;
}
