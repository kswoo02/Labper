import { createBench } from "./scene.js";
// 랩퍼 화면. 서버가 보내는 snapshot 전체로 매번 그린다.

const $ = (id) => document.getElementById(id);
const CHIP = { connecting: "연결 중", disconnected: "연결 안 됨", ready: "준비 완료",
               running: "동작 중", estop: "비상정지", error: "오류" };

const bench = createBench($("bench"));
let snap = null;
let ws = null;

function send(msg) { if (ws && ws.readyState === 1) ws.send(JSON.stringify(msg)); }

function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onmessage = (e) => { snap = JSON.parse(e.data); render(); };
  ws.onclose = () => {
    snap = null; ws = null;
    setHero("disconnected", "서버와 연결이 끊어졌습니다", "다시 연결하는 중입니다");
    for (const id of ["start", "reset", "goal-a", "goal-b"]) $(id).disabled = true;
    setTimeout(connect, 1500);
  };
}

function setHero(state, now, sub) {
  $("hero").dataset.s = state;
  $("chip").textContent = CHIP[state];
  $("now").textContent = now;
  $("msg").textContent = sub || "";
}

// ---------- 컨트롤 ----------
// 붓는 양: 고치는 중(포커스)에는 서버 값으로 덮지 않는다. 바꾸면(change) 서버에 보내고, 잘못된 값이면 서버 값으로 돌아온다
const GOAL_IN = { a: $("goal-a"), b: $("goal-b") };
for (const [k, input] of Object.entries(GOAL_IN)) {
  input.onchange = () => {
    if (!snap) return;
    const g = Number(input.value), [lo, hi] = snap.goal_range;
    if (input.value === "" || !(g >= lo && g <= hi)) { input.value = snap.goals[k]; return; }
    send({ type: "set", goals: { [k]: g } });
  };
}

function renderControls() {
  const editable = snap.state === "ready" || snap.state === "error";
  const [lo, hi] = snap.goal_range;
  for (const [k, input] of Object.entries(GOAL_IN)) {
    input.min = lo; input.max = hi; input.disabled = !editable;
    if (document.activeElement !== input) input.value = snap.goals[k];
  }
  $("goal-hint").textContent = `병마다 부을 자갈 무게 (${lo}~${hi} g)`;
  $("start").disabled = snap.state !== "ready" || !!snap.external || !snap.runner;      // 다른 작업 중이거나 실행 노드가 없으면 시작할 수 없다
  $("start").title = snap.external ? "다른 작업이 로봇을 움직이는 중입니다. 끝난 뒤에 시작하세요"
    : snap.runner ? "" : "로봇 노트북에서 실행 노드(web_runner)를 켜야 시작할 수 있습니다";
  $("reset").disabled = snap.state === "running" || snap.state === "connecting";
  $("reset").lastChild.textContent = snap.state === "disconnected" ? "다시 연결" : "초기화";
  $("estop").disabled = false;
  $("driver").textContent = snap.driver;
}

let boardSig = "", prevDone = 0;
function el(tag, cls, text) { const e = document.createElement(tag); if (cls) e.className = cls; if (text !== undefined) e.textContent = text; return e; }
function renderSteps() {
  const total = snap.steps.length;
  const sig = [snap.state, snap.current, snap.done, snap.message, snap.steps.map((s) => s.label).join("|")].join("#");
  if (sig === boardSig) return;                      // 바뀐 게 없으면 다시 그리지 않는다 (끝난 칸 효과가 끊기지 않게)
  boardSig = sig;
  const justDone = snap.done > prevDone ? snap.done - 1 : -1; prevDone = snap.done;
  const stopped = (snap.state === "error" || snap.state === "estop") && snap.current >= 0;
  const running = snap.state === "running" && snap.current >= 0;
  const box = $("steps"); box.textContent = "";
  snap.steps.forEach((s, i) => {
    let kind = "wait", mark = String(s.id);
    if (i < snap.done) { kind = "done"; mark = "✓"; }
    else if (stopped && i === snap.current) { kind = "fail"; mark = "✕"; }
    else if (running && i === snap.current) { kind = "now"; }
    const c = el("li", "pt " + kind + (i === justDone ? " pop" : ""));
    c.append(el("i", "", mark), el("span", "", s.label));
    box.append(c);
  });
  // 지나온 구간만 초록 선으로 채운다
  box.style.setProperty("--n", total);                 // 칸 수 = 단계 수 (한 줄에 다 놓는다)
  box.style.setProperty("--fill", `${Math.min(snap.done, total - 1) / Math.max(total - 1, 1)}`);
}
function renderHero() {
  const total = snap.steps.length, cur = snap.current >= 0 ? snap.steps[snap.current] : null;
  const finished = snap.state === "ready" && snap.current < 0 && snap.done >= total;
  let now = "", sub = "";
  switch (snap.state) {
    case "connecting": now = "로봇에 연결하는 중"; break;
    case "disconnected": now = "로봇에 연결되지 않았습니다"; sub = `${snap.message}. 다시 연결을 눌러 주세요`; break;
    case "ready":
      if (finished) { now = "혼합 완료"; sub = "비커를 확인하세요. 새로 시작하려면 초기화를 누르세요"; }
      else { now = "대기 중"; sub = snap.runner ? `A ${snap.goals.a} g · B ${snap.goals.b} g 붓습니다. 맞으면 혼합 시작을 누르세요` : "로봇 노트북의 실행 노드가 꺼져 있습니다 (ros2 run labper web_runner)"; }
      break;
    case "running": now = cur ? cur.label : "시작하는 중"; sub = cur ? `${cur.id}/${total}단계` : ""; break;
    case "estop": now = "비상정지"; sub = (cur ? `“${cur.label}” 도중에 멈췄습니다. ` : "") + "로봇 상태를 확인한 뒤 초기화를 눌러 해제하세요"; break;
    default: now = "동작이 중단되었습니다"; sub = snap.message;
  }
  setHero(snap.state, now, sub);
  $("pcount").textContent = snap.done; $("ptotal").textContent = total;
}

// 다른 프로그램(전체 과정 등)이 도는 중이면 어느 작업의 어느 부분·단계인지 맨 위에 보여 준다
function renderExternal() {
  const x = snap.external, box = $("ext");
  box.hidden = !x;
  if (!x) return;
  $("ext-what").textContent = x.part ? `${x.label} · ${x.part}` : x.label;
  const step = x.step ? `${x.step}${x.total ? "/" + x.total : ""}단계  ` : "";
  $("ext-step").textContent = x.step || x.text ? `${step}${x.text}` : "시작하는 중";
  if (x.elapsed == null) { $("ext-time").textContent = ""; return; }
  const s = Math.floor(x.elapsed);
  $("ext-time").textContent = `경과 ${String(Math.floor(s / 60)).padStart(2, "0")}:${String(s % 60).padStart(2, "0")}`;
}

function renderWeight() {
  const w = snap.weight, box = $("weight");
  box.hidden = !w;
  if (!w) return;
  $("weight-value").textContent = `병 무게 약 ${w.weight_g} g`;
  const at = new Date(w.at * 1000).toTimeString().slice(0, 5);
  const notes = [`액체 약 ${w.liquid_g} g`, `±${w.error_g} g`, `${at} 측정`];
  if (!w.in_range) notes.push("확인한 범위(250~500 g) 밖");
  if (!w.verified_position) notes.push("이 자리는 확인 안 됨");
  $("weight-note").textContent = notes.join(" · ");
  box.title = `${w.bottle} 자리에서 잰 병 포함 무게`;
}

function render() {
  renderExternal();
  renderWeight();
  renderHero();
  renderControls();
  renderSteps();
  bench.update(snap);
}

$("start").onclick = () => {
  if (confirm(`A 병 ${GOAL_IN.a.value} g, B 병 ${GOAL_IN.b.value} g 을 붓고 섞습니다.\n로봇이 5초 뒤 움직이기 시작합니다. 주변을 비우고 비상정지에 사람이 있습니까?`)) send({ type: "start" });
};
$("reset").onclick = () => send({ type: "reset" });
$("estop").onclick = () => send({ type: "estop" });
document.addEventListener("keydown", (e) => { if (e.key === "Escape") send({ type: "estop" }); });

setHero("connecting", "서버에 연결하는 중", "");
connect();
