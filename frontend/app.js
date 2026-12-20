import { createBench } from "./scene.js";
import { openLink } from "./link.js";
import { HAND_SUBS, handSub, needsHuman } from "./hand_steps.js";
// 랩퍼 화면. 명령은 REST(/api/...)로 보내 답을 받고, 상태는 WebSocket(/ws)으로 받는다.
// /ws 는 두 가지를 보낸다: state(바뀔 때와 1초마다, 화면 전체를 다시 그림) / motion(관절·그리퍼, 10Hz, 3D 만 움직임)

const $ = (id) => document.getElementById(id);
const CHIP = { connecting: "연결 중", disconnected: "연결 안 됨", ready: "준비 완료",
               running: "동작 중", estop: "비상정지", error: "오류" };

const bench = createBench($("bench"));
let snap = null;
let link = null;

let motion = { joints: null, gripper: null };

// ---------- 명령 ----------
const COMMAND_TIMEOUT_MS = 5000, ESTOP_TIMEOUT_MS = 2000, NOTICE_MS = 6000;
let noticeTimer = null;
function notice(text) {                              // 명령이 거부되거나 안 갔을 때 잠깐 보이는 짧은 문구
  clearTimeout(noticeTimer);
  $("notice").textContent = text; $("notice").hidden = !text;
  if (text) noticeTimer = setTimeout(() => notice(""), NOTICE_MS);
}
// 명령을 보내고 받아들여졌으면 true. 거부되면 서버가 준 짧은 이유를 보여 준다
async function call(method, path, body, timeout = COMMAND_TIMEOUT_MS) {
  let text = "서버가 응답하지 않습니다";
  try {
    const r = await fetch("/api/" + path, { method, signal: AbortSignal.timeout(timeout),
      ...(body && { headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) }) });
    if (r.ok) { notice(""); return true; }
    if (r.status === 401 && path !== "login") askLogin();
    text = (await r.json().catch(() => ({}))).message || "명령을 처리하지 못했습니다";
  } catch { /* 연결 안 됨·시간 초과: 위의 문구 */ }
  notice(text);
  return false;
}
// 설정은 누른 순서대로 하나씩 보낸다 (두 요청이 앞뒤로 바뀌어 옛 값이 남지 않게)
let settingsQueue = Promise.resolve();
const saveSettings = (body) => { settingsQueue = settingsQueue.then(() => call("PUT", "settings", body)); };
// 확인 창에 보인 컵과 양. 서버 값과 다르면 서버가 시작을 거부한다
const confirmed = () => ({ confirmed: Object.fromEntries(snap.picked.map((k) => [k, snap.goals[k]])) });
// 비상정지는 두 길(REST, WebSocket)로 같이 보낸다: 한쪽이 막혀도 가게. 서버는 같은 것이 두 번 와도 한 번만 처리한다
async function estop() {
  if (link) link.send({ type: "estop" });
  if (await call("POST", "estop", undefined, ESTOP_TIMEOUT_MS)) return;
  // 연결이 조용히 끊기면 WebSocket 으로 보낸 것도 안 갔을 수 있다. 서버가 받았다는 상태가 온 때만 경고를 뺀다
  if (!snap || !(snap.estop_pending || snap.state === "estop")) notice("비상정지를 보내지 못했습니다 · 펜던트 비상정지를 누르세요");
}

function connect() {
  if (link) { link.open(); return; }
  link = openLink({
    url: `ws://${location.host}/ws`,
    onMessage: ({ type, ...msg }) => {
      if (type === "motion") { motion = msg; if (snap) renderBench(); }
      else if (type === "state") { snap = msg; render(); }
    },
    onDown: (code) => {
      snap = null; motion = { joints: null, gripper: null };
      setHero("disconnected", "서버와 연결이 끊어졌습니다", "다시 연결하는 중 · 급하면 펜던트 비상정지를 누르세요");
      for (const id of ["start", "wipe", "reset", "release", "goal-a", "goal-b", "goal-c"]) $(id).disabled = true;
      for (const btn of PICK_BTNS) btn.disabled = true;
      if (code !== 4401) return true;
      setHero("disconnected", "로그인이 필요합니다", ""); askLogin();
      return false;
    },
  });
}

// ---------- 로그인 (서버에 비밀번호를 걸었을 때만) ----------
function askLogin() {
  if (!$("login").hidden) return;
  $("login").hidden = false; $("password").value = ""; $("password").focus();
}
$("login").onsubmit = async (e) => {
  e.preventDefault();
  if (!await call("POST", "login", { password: $("password").value })) { $("password").select(); return; }
  $("login").hidden = true; $("password").value = "";
  connect();
};

function setHero(state, now, sub) {
  $("hero").dataset.s = state;
  $("chip").textContent = CHIP[state];
  $("now").textContent = now;
  $("msg").textContent = sub || "";
}

// ---------- 컨트롤 ----------
// 붓는 양(병에서 덜어 낼 g): 고치는 중(포커스)에는 서버 값으로 덮지 않는다. 범위 밖이면 되돌리고 이유를 보여 준다
const GOAL_IN = { a: $("goal-a"), b: $("goal-b"), c: $("goal-c") };
let goalError = "";
// 범위 밖(50 g 미만 등)이거나 빈 값이면 true. 타이핑 중에도 바로 경고하고 시작을 막는다 (12-18 사용자: 50 g 미만은 경고 + 입력 불가)
const goalBad = (input) => { const g = Number(input.value), [lo, hi] = snap.goal_range; return input.value === "" || !(g >= lo && g <= hi); };
for (const [k, input] of Object.entries(GOAL_IN)) {
  input.oninput = () => { if (snap) { goalError = goalBad(input) ? `${k.toUpperCase()} 컵은 ${snap.goal_range[0]}~${snap.goal_range[1]} g 로 정하세요` : ""; renderControls(); } };
  input.onchange = () => {
    if (!snap) return;
    const g = Number(input.value), [lo, hi] = snap.goal_range;
    if (goalBad(input)) {
      goalError = `${k.toUpperCase()} 컵은 ${lo}~${hi} g 로 정하세요 (${snap.goals[k]} g 으로 되돌림)`;
      input.value = snap.goals[k];
    } else {
      goalError = "";
      saveSettings({ goals: { [k]: g } });
    }
    renderControls();
  };
}

// 부을 컵: A·B·C 중 2개. 처음에는 비어 있다. 고른 컵을 다시 누르면 빠지고, 세 번째를 누르면 먼저 골랐던 컵이 빠진다. 무엇을 고를지는 서버가 기억하고 로봇에 보낸다 (붓는 순서는 늘 A, B, C)
const PICK_N = 2;
let pickOrder = [];                                                  // 고른 순서 (먼저 고른 것이 앞)
const PICK_BTNS = [...document.querySelectorAll(".pick button")];
for (const btn of PICK_BTNS) {
  btn.onclick = () => {
    const k = btn.dataset.bottle;
    if (!snap) return;
    if ([...pickOrder].sort().join() !== snap.picked.join()) pickOrder = [...snap.picked];
    pickOrder = pickOrder.includes(k) ? pickOrder.filter((x) => x !== k) : [...pickOrder, k].slice(-PICK_N);
    saveSettings({ picked: pickOrder });
  };
}
const noCup = () => !!(snap.missing && snap.missing.web);      // 통 확인에서 없어서 기다리는 중 (충돌로 멈춘 것이 아님)
const needPick = () => PICK_N - snap.picked.length;             // 더 골라야 하는 컵 수
const pickedText = (f) => snap.picked.map((k) => f(k.toUpperCase(), k)).join(", ");

function partNames(parts) {
  return parts.map((p) => (snap.steps.find((s) => s.action === p) || {}).label || p).join(" → ");
}

function renderControls() {
  const editable = snap.state === "ready" || snap.state === "error";
  const [lo, hi] = snap.goal_range;
  for (const [k, input] of Object.entries(GOAL_IN)) {
    input.min = lo; input.max = hi; input.disabled = !editable; input.parentElement.hidden = !snap.picked.includes(k);
    if (document.activeElement !== input) input.value = snap.goals[k];
    input.parentElement.classList.toggle("bad", !input.parentElement.hidden && goalBad(input));
  }
  const goalInvalid = Object.values(GOAL_IN).some((i) => !i.parentElement.hidden && goalBad(i));
  for (const btn of PICK_BTNS) { btn.setAttribute("aria-pressed", String(snap.picked.includes(btn.dataset.bottle))); btn.disabled = !editable; }
  $("goal-hint").textContent = goalError || (needPick() > 0 ? `부을 컵을 ${needPick()}개 더 누르세요` : "") || `컵에서 쏟을 양 (${lo}~${hi} g)`;
  $("goal-hint").classList.toggle("bad", !!goalError);
  $("start").disabled = snap.state !== "ready" || !!snap.external || !!snap.missing || !snap.runner || !snap.robot_ready || goalInvalid;      // 다른 작업 중이거나 실행 노드가 없으면 시작할 수 없다
  $("start").title = snap.external ? "다른 작업이 로봇을 움직이는 중입니다. 끝난 뒤에 시작하세요" : "";
  $("wipe").disabled = $("start").disabled;                                              // 바닥 닦기 (12-17): 시작과 같은 때만 누를 수 있다
  $("wipe").hidden = !!snap.waiting;
  const rest = snap.restart || [];                                                       // 중단·오류로 끝난 작업의 남은 부분
  $("restart").hidden = !rest.length || snap.state === "running";
  $("restart").disabled = !!snap.external || !snap.runner || !snap.robot_ready || !(snap.state === "ready" || snap.state === "error") ; // 컵을 덜 골랐으면 누를 때 알림창이 뜸
  $("restart").title = rest.length ? `${partNames(rest)} 부분을 멈춘 곳의 처음부터 다시 합니다` : "";
  $("resume").textContent = noCup() ? "컵·통 넣음, 다시 확인" : "복구하고 이어서";
  $("start").hidden = !!snap.waiting;                                                      // 기다릴 때는 시작 자리에 이어서 버튼을 둬 비상정지가 아래로 밀리지 않게
  $("resume").hidden = !snap.waiting;                                                    // 충돌 등으로 멈춰 복구를 기다릴 때만
  const stopped = !!snap.robot && snap.robot.stopped && (snap.state === "estop" || snap.state === "error");      // 서보가 꺼져 있음: 초기화 자리에 해제를 둔다
  $("release").hidden = !stopped;
  $("release").disabled = !snap.can_release;
  $("reset").hidden = stopped;
  $("reset").disabled = snap.state === "running" || snap.state === "connecting";
  $("reset").lastChild.textContent = snap.state === "disconnected" ? "다시 연결" : "초기화";
  $("estop").disabled = false;
  $("driver").textContent = snap.driver;
}

let boardSig = "", prevDone = 0;

// 단계마다의 세부 동작. 지금 하는 것은 로봇이 보내는 단계 이름(external)으로 찾는다.
// 뚜껑 열기는 신호가 'open' 하나뿐이라 세부 표시 없이 목록만 보여 준다
const SUBSTEPS = {
  check: () => [...snap.picked.map((k) => `${k.toUpperCase()} 컵 자리`), "섞는 통 자리"],
  open: ["뚜껑 돌려 열기", "뚜껑 내려놓기"],
  pour: () => snap.picked.flatMap((k) => [`${k.toUpperCase()} 컵 들기`, `${k.toUpperCase()} 컵 붓고 제자리`]),
  lid: ["뚜껑 집기", "통에 씌우기", "돌려 잠그기"],
  shake: ["통 들어 옮기기", "손목 돌려 섞기", "제자리에 놓기"],
  hand: HAND_SUBS,      // 뒤의 두 칸: 고정 자리의 빈 통을 집어 (1,3) 받침에 꽂기 (12-17, handback.fetch). 판정은 hand_steps.js
  wipe: ["걸레 집기", "바닥 문지르기", "걸레 제자리에"],
};
const subsOf = (a) => { const s = SUBSTEPS[a] || []; return typeof s === "function" ? s() : s; };
let bottle = "", lastSub = { action: "", i: -1 }, handNow = -1;      // handNow: 건네기 세부 단계 (1 잡지 마세요, 2 지금 잡으세요), 아니면 -1
function liveStep() {
  const x = snap.external, action = x && x.action;
  handNow = -1;
  if (!action) { bottle = ""; lastSub = { action: "", i: -1 }; return null; }
  const text = x.text || "", n = x.step || 0;
  let i = -1;
  if (action === "check") {
    const m = text.match(/(?:^|\s)([ABC]) /);
    i = m ? snap.picked.indexOf(m[1].toLowerCase()) : /통/.test(text) ? snap.picked.length : -1;
  }
  if (action === "pour") {
    bottle = (text.match(/(?:^|\s)([ABC]) /) || [])[1] || bottle;
    const after = /붓기|내려놓|놓기|돌아가|올라가|물러나|빠지/.test(text), before = /빈손 기준|힘 재기|무게 재기|잡기|내려가기|방향 맞추/.test(text);
    const at = snap.picked.indexOf(bottle.toLowerCase());
    if (bottle && at >= 0 && (after || before)) i = at * 2 + (after ? 1 : 0);
  }
  if (action === "lid" && n) i = n <= 8 ? 0 : n <= 12 ? 1 : 2;          // lid_close 단계 번호
  if (action === "shake" && n) i = n <= 10 ? 0 : n <= 18 ? 1 : 2;       // shake_move 단계 번호
  if (action === "hand") {                                              // handover 단계 이름
    i = handSub(text, lastSub.action === "hand" ? lastSub.i : -1);
  }
  if (action === "wipe") i = /^\[\d+\]/.test(text) ? 1 : lastSub.action === "wipe" && lastSub.i >= 1 ? 2 : 0;      // 문지르는 묶음은 '[1] ...' 로 온다
  if (i < 0 && lastSub.action === action) i = lastSub.i;                // 시작좌표 이동 같은 사이 동작은 앞의 것을 유지
  lastSub = { action, i };
  if (action === "hand") handNow = i;
  return { action, i };
}

function el(tag, cls, text) { const e = document.createElement(tag); if (cls) e.className = cls; if (text !== undefined) e.textContent = text; return e; }
function renderSteps() {
  const total = snap.steps.length;
  const live = liveStep();
  const x = snap.external, extAt = x && snap.state === "ready" && /^full/.test(x.name || "") ? snap.steps.findIndex((s) => s.action === x.action) : -1;
  const doneN = extAt >= 0 ? Math.max(snap.done, extAt) : snap.done;     // 전체 과정을 다른 곳에서 돌리면 지금 단계 앞은 끝난 것으로 본다
  const sig = [snap.state, snap.current, doneN, snap.message, snap.estop_pending, snap.robot && snap.robot.state, live && live.action + live.i, snap.picked.join(), snap.steps.map((s) => s.label).join("|")].join("#");
  if (sig === boardSig) return;                      // 바뀐 게 없으면 다시 그리지 않는다 (끝난 칸 효과가 끊기지 않게)
  boardSig = sig;
  const justDone = doneN > prevDone ? doneN - 1 : -1; prevDone = doneN;
  const stopped = (snap.state === "error" || snap.state === "estop") && snap.current >= 0;
  const running = snap.state === "running" && snap.current >= 0;
  const box = $("steps"); box.textContent = "";
  snap.steps.forEach((s, i) => {
    let kind = "wait", mark = String(s.id);
    if (i < doneN) { kind = "done"; mark = "✓"; }
    else if (stopped && i === snap.current) { kind = "fail"; mark = "✕"; }
    else if (running && i === snap.current) { kind = "now"; }
    else if (!running && live && s.action === live.action) { kind = "now"; }      // 다른 곳에서 띄운 실행
    const c = el("li", "pt " + kind + (i === justDone ? " pop" : ""));
    c.append(el("i", "", mark), el("span", "", s.label));
    const list = el("ul", "subs"), at = live && live.action === s.action ? live.i : -1;
    subsOf(s.action).forEach((name, j) => {
      const state = kind === "done" || (at >= 0 && j < at) ? "done" : j === at ? (kind === "fail" ? "fail" : "now") : "";
      list.append(el("li", state, name));
    });
    c.append(list);
    box.append(c);
  });
  // 맨 끝에 "완료" 칸: 모든 단계가 끝나 "혼합 완료"가 되면 체크가 된다
  const finished = snap.state === "ready" && snap.current < 0 && doneN >= total;
  const end = el("li", "pt " + (finished ? "done" : "wait"));
  end.append(el("i", "", finished ? "✓" : String(total + 1)), el("span", "", "완료"));
  box.append(end);
  // 지나온 구간만 초록 선으로 채운다
  box.style.setProperty("--n", total + 1);             // 칸 수 = 단계 수 + 완료 (한 줄에 다 놓는다)
  box.style.setProperty("--fill", `${Math.min(doneN, total) / Math.max(total, 1)}`);
}
function renderHero() {
  const total = snap.steps.length, cur = snap.current >= 0 ? snap.steps[snap.current] : null;
  if (snap.missing && !snap.missing.web && snap.state === "ready") {      // 터미널에서 돌린 것이 컵·통을 기다리는 중
    setHero("error", "컵이나 통이 없어 기다리는 중", `${snap.missing.what} · 제자리에 넣고 터미널에서 Enter`);
    $("pcount").textContent = 0; $("ptotal").textContent = total;
    return;
  }
  const finished = snap.state === "ready" && snap.current < 0 && snap.done >= total;
  if (snap.state === "ready" && snap.external) {          // 다른 곳(터미널·HMI)에서 돌리는 중: 세부 동작은 아래 단계 표시에서 체크로 보인다 (맨 위에는 어느 단계인지만)
    const x = snap.external, at = snap.steps.findIndex((s) => s.action === x.action);
    setHero("running", at >= 0 ? snap.steps[at].label : (x.part || x.label || "진행 중"),
      `${at >= 0 ? `${at + 1}/${total}단계 · ` : ""}다른 곳에서 진행 중`);
    $("pcount").textContent = Math.max(at, 0); $("ptotal").textContent = total;
    return;
  }
  let now = "", sub = "";
  if (snap.estop_pending) {        // 비상정지를 보냈고 로봇이 멈췄는지 확인하는 중: 확인되면 비상정지 화면으로 바뀐다
    setHero("error", "비상정지 확인 중", "로봇이 멈췄는지 컨트롤러에 묻고 있습니다");
    $("pcount").textContent = snap.done; $("ptotal").textContent = total;
    return;
  }
  switch (snap.state) {
    case "connecting":
      if (snap.message === "로봇이 응답하지 않습니다") { now = snap.message; sub = "로봇 컨트롤러를 확인해 주세요"; }
      else now = "로봇에 연결하는 중";
      break;
    case "disconnected": now = "로봇에 연결되지 않았습니다"; sub = "다시 연결 버튼을 눌러 주세요"; break;
    case "ready":
      if (finished) { now = "혼합 완료"; sub = "비커를 확인하세요. 새로 시작하려면 초기화를 누르세요"; }
      else if (!snap.runner && !snap.external) {        // 시작 명령을 받을 실행 노드가 없으면 대기가 아니라 연결 안 됨이다
        setHero("disconnected", "실행 노드가 연결되지 않았습니다", "");
        $("pcount").textContent = snap.done; $("ptotal").textContent = total;
        return;
      }
      else { now = "대기 중"; sub = !snap.runner ? "" : needPick() > 0 ? `부을 컵을 ${needPick()}개 더 고르세요` : `${snap.picked.map((k) => `${k.toUpperCase()} ${snap.goals[k]} g`).join(" · ")} 붓습니다. 맞으면 혼합 시작을 누르세요`; }
      break;
    case "running":
      if (noCup()) { setHero("error", "컵이나 통이 없어 기다리는 중", `${snap.wait_what} · 제자리에 넣고 '컵·통 넣음, 다시 확인'을 누르세요`); $("pcount").textContent = snap.done; $("ptotal").textContent = total; return; }
      if (snap.waiting) { setHero("error", "작업이 멈췄습니다", `${snap.wait_what || "충돌"} 중 멈춤 · 사람과 물건을 로봇에서 떼고 '복구하고 이어서'를 누르세요`); $("pcount").textContent = snap.done; $("ptotal").textContent = total; return; }
      now = cur ? cur.label : "시작하는 중"; sub = cur ? `${cur.id}/${total}단계` : ""; break;
    case "estop": {
      const rb = snap.robot;                       // 백엔드가 service 로 물어 본 로봇 상태
      now = rb ? (rb.stopped ? "비상정지 · 로봇 멈춤 확인" : "비상정지 · 로봇이 아직 멈추지 않았습니다") : "비상정지 · 로봇 상태 확인 중";
      sub = (cur ? `“${cur.label}” 도중에 멈췄습니다. ` : "") + (rb ? `로봇 상태: ${rb.name}. ` : "") +
        (rb && !rb.stopped ? "펜던트 비상정지로 직접 멈추세요" : !rb ? "" : snap.can_release ? "주변을 확인한 뒤 비상정지 해제를 누르세요" : [3, 5].includes(rb.state) ? snap.message : "펜던트의 비상정지를 먼저 푸세요");
      break;
    }
    default: now = "동작이 중단되었습니다"; sub = snap.message;
  }
  if (snap.version_differs && snap.state === "ready") sub = sub ? `${sub} · 코드 버전이 다릅니다` : "코드 버전이 다릅니다";
  setHero(snap.state, now, sub);
  $("pcount").textContent = snap.done; $("ptotal").textContent = total;
}

// 컨트롤러가 낸 경고·오류(코드와 설명)를 맨 위에 보여 준다. 닫으면 그 알람만 숨기고, 새 알람이 오면 다시 뜬다
// 알람은 잠깐(ALARM_SHOW_MS)만 보이고 저절로 사라진다
const ALARM_SHOW_MS = 5000;
let alarmClosed = 0, alarmSeen = 0, alarmTimer = null;
$("alarm-close").onclick = () => { alarmClosed = (snap.alarm || {}).id || 0; renderAlarm(); };
// 컵·통이 없어 기다리면 알림 창을 띄운다. 비상정지를 가리거나 막지 않게 화면 전체를 덮지 않는다. 닫으면 이번 기다림 동안만 숨긴다
let missingClosed = false;
$("missing-close").onclick = () => { missingClosed = true; renderMissing(); };
$("missing-ok").onclick = () => $("resume").onclick();
function renderMissing() {
  const m = snap.missing, box = $("missing"), was = box.hidden;
  if (!m) missingClosed = false;
  box.hidden = !m || missingClosed;
  if (box.hidden) return;
  const what = m.what.replace(/^통이 없음:\s*/, ""), cup = /[ABC] 자리/.test(what), jar = what.includes("통 자리");
  $("missing-title").textContent = cup && jar ? "컵과 통이 없습니다" : jar ? "받는 통이 없습니다" : "컵이 없습니다";
  $("missing-what").textContent = what;
  $("missing-how").textContent = m.web ? "제자리에 넣고 손을 뺀 뒤 아래 버튼을 누르세요. 로봇이 없던 자리만 다시 확인하고 이어서 합니다."
    : "제자리에 넣고 손을 뺀 뒤, 로봇을 돌린 터미널에서 Enter 를 누르세요. 없던 자리만 다시 확인하고 이어서 합니다.";
  $("missing-ok").hidden = !m.web;
  if (was) $(m.web ? "missing-ok" : "missing-close").focus();
}
// 사람에게 건넬 때: 힘 재는 동안은 '잡지 마세요', 끝나면 '지금 잡으세요' 를 알림 창으로 띄운다. 닫으면 그 단계 동안만 숨긴다
let handClosed = -1;
$("hand-close").onclick = () => { handClosed = handNow; renderHand(); };
function renderHand() {
  const on = needsHuman(handNow, (snap.external && snap.external.text) || "") && (snap.state === "running" || snap.state === "ready");
  if (!on) handClosed = -1;
  const box = $("hand");
  box.hidden = !on || handClosed === handNow;
  if (box.hidden) return;
  const go = handNow === 2 || handNow === 4;
  box.classList.toggle("go", go);
  if (handNow === 4) {                               // 빈 통 받기: 넛지로 잡고, 잡으면 손을 뗌 (12-17)
    const off = /손을 떼|거둬들이/.test((snap.external && snap.external.text) || "");
    $("hand-title").textContent = off ? "통에서 손을 떼세요" : "빈 통을 건네 주세요";
    $("hand-how").textContent = off ? "로봇이 통을 책상에 내려놓습니다"
      : "통 윗쪽 반을 쥐고 손가락 사이에 넣은 뒤 옆으로 툭 밀어 주세요 (안쪽으로 밀지 마세요)";
    return;
  }
  $("hand-title").textContent = go ? "지금 잡고 들어 올리세요" : "아직 잡지 마세요";
  $("hand-how").textContent = go ? "통을 잡아 위로 들어 올린 뒤 물러나세요" : "로봇이 힘을 재는 중입니다";
}
function renderAlarm() {
  const a = snap.alarm, box = $("alarm");
  if (a && a.id !== alarmSeen) {                       // 새 알람: 처음 본 때부터 잠깐만 보이게 한다
    alarmSeen = a.id; clearTimeout(alarmTimer);
    alarmTimer = setTimeout(() => { alarmClosed = alarmSeen; renderAlarm(); }, ALARM_SHOW_MS);
  }
  box.hidden = !a || a.id === alarmClosed;
  if (box.hidden) return;
  box.dataset.lv = a.level;
  $("alarm-level").textContent = a.level;
  $("alarm-text").textContent = `${a.title || "로봇 " + a.level + "가 발생했습니다"} · 코드 ${a.code}`;       // 원문(영어·숫자)은 화면에 안 쓴다: 서버 로그·HMI 로그에 있음
}

// 결과 통의 무게: 컵으로 붓는 동안 로봇이 추정한 값(cup_estimate)만 보인다. 이번에 시작한 작업의 값만, 아직 없으면 칸을 숨김. 읽기 전용
// ('통' 을 들어 잰 값은 저울로 확인이 안 돼 크게 틀려서 쓰지 않는다)
function renderResult() {
  const t0 = snap.started_at || Infinity;
  let c = snap.cup_estimate;
  if (c && c.at < t0) c = null;
  const hm = (t) => new Date(t * 1000).toTimeString().slice(0, 5);
  const text = c ? `약 ${c.weight_g} g · 추정 (${hm(c.at)})` : "";
  $("result-weight").textContent = text;
  $("result-box").hidden = !text;
}

function renderBench() { bench.update({ ...snap, ...motion, picked: snap.picked.map((k) => k.toUpperCase()) }); }

function render() {
  renderAlarm();
  renderMissing();
  renderResult();
  renderHero();
  renderControls();
  renderSteps();
  renderHand();                // 건네기 단계는 renderSteps 가 구하므로 그 뒤에
  renderBench();
}

// 부을 컵은 A·B·C 중 정확히 2개여야 한다: 아니면 알림창만 띄우고 시작하지 않는다
const needTwo = () => needPick() > 0 && (alert(`부을 컵을 ${PICK_N}개 골라야 시작할 수 있습니다.\n지금 ${snap.picked.length}개 골랐습니다. A·B·C 중 ${PICK_N}개를 누르세요.`), true);
$("start").onclick = () => {
  if (needTwo()) return;
  if (confirm(`${pickedText((n, k) => `${n} 컵에서 ${snap.goals[k]} g`)} 을 붓고, 섞은 통을 사람에게 건넵니다. 다 쓴 빈 통을 다시 건네면 받아서 책상에 둡니다.\n책상에 남은 빈 통은 먼저 치우세요.\n통 받을 사람은 (3,3) 칸 바깥 옆에 서 있다가, 화면에 \"지금 잡고 들어 올리세요\"가 나오면 잡아 들고 물러나세요.\n빈 통은 윗쪽 반을 쥐고 그리퍼 손가락 사이에 넣은 뒤 옆으로 툭 밀면 잡습니다. (1,3) 받침 바로 앞 (로봇 반대쪽, (0,3) 칸 쪽으로 10 cm) 은 빈 통을 세워 다시 잡는 자리라 비우세요.\n받는 통은 비워서 뚜껑을 닫아 두세요.\n연 뚜껑을 (2,3) 칸 (받는 통과 로봇 사이) 에 내려놓으니 그 칸을 비우세요.\n\n확인을 누르면 로봇이 바로 움직입니다. 주변을 비우고 비상정지에 사람이 있습니까?`)) call("POST", "runs", confirmed());
};
$("wipe").onclick = () => {                           // 12-17 사용자: 바닥 닦기는 혼합과 따로, 눌러서 실행 (걸레 자리·닦는 범위는 그대로)
  if (confirm("걸레로 바닥을 닦습니다. 걸레는 제자리에 두세요. 빈 통은 피해서 닦습니다.\n닦는 칸 위의 물건은 치우세요.\n\n확인을 누르면 로봇이 바로 움직입니다. 주변을 비우고 비상정지에 사람이 있습니까?")) call("POST", "wipe");
};
$("restart").onclick = () => {
  const rest = snap.restart || [];
  if (!rest.length) return;
  if (rest.includes("pour") && needTwo()) return;
  const pour = rest.includes("pour") ? `\n붓기는 ${pickedText((n, k) => `${n} 컵 ${snap.goals[k]} g`)} 을 처음부터 붓습니다 (이미 부은 컵도 다시 붓습니다). 컵을 다시 재서 컵 무게를 고쳤는지 확인하세요.` : "";
  if (confirm(`멈춘 곳부터 이어서 합니다: ${partNames(rest)}${pour}\n\n그리퍼에 물건을 든 채 멈췄다면 먼저 내려놓으세요. 확인을 누르면 로봇이 바로 움직입니다. 주변을 비우고 비상정지에 사람이 있습니까?`)) call("POST", "runs/restart", confirmed());
};
$("resume").onclick = () => {
  if (noCup()) {
    if (confirm("컵과 통을 제자리에 넣고 손을 뺐습니까?\n\n누르면 로봇이 바로 움직여 없던 자리만 다시 확인하고, 모두 있으면 끝까지 이어서 합니다. 비상정지에 사람이 있습니까?")) call("POST", "runs/resume");
    return;
  }
  if (confirm("사람과 물건이 로봇에서 떨어졌는지 확인하세요.\n\n누르면 로봇을 복구하고 멈춘 동작을 바로 이어서 합니다. (그리퍼는 잡은 채 그대로입니다)")) call("POST", "runs/resume");
};
$("reset").onclick = () => call("POST", "reset");
$("release").onclick = () => {
  if (confirm("사람과 물건이 로봇에서 떨어졌는지 확인하세요.\n\n누르면 로봇 서보가 켜집니다. 로봇은 움직이지 않고, 이어서 하려면 따로 눌러야 합니다.")) call("POST", "estop/release");
};
$("estop").onclick = estop;
document.addEventListener("keydown", (e) => { if (e.key === "Escape") estop(); });

setHero("connecting", "서버에 연결하는 중", "");
connect();
