// 랩퍼 3D 작업 공간. 두산 M0609 실제 메시 + URDF 관절 구조로 그린다.
// 팔은 서버가 보내는 실제 관절값을 따른다. 병·뚜껑·통은 단계 이름에 맞춰 그리퍼를 따라가고(props.js), 저울 같은 나머지는 고정.
import * as THREE from "three";
import { ColladaLoader } from "three/addons/loaders/ColladaLoader.js";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { createProps, LID_PLACE, OPEN_X } from "./props.js";

const COLORS = { cuso4: "#2563eb", methyl: "#f0641e", extra: "#22a06b" };   // extra = C 컵 (0,2 칸)
const ROBOT_COLOR = "#f1f4f6";                          // 팔 링크와 그리퍼를 한 색으로 통일 (dae 파일 색은 링크마다 달랐다)
const PART_ACTION = { "통 확인": "check", "뚜껑 열기": "open", "붓기": "pour", "뚜껑 닫기": "lid", "섞기": "shake", "건네기": "hand", "닦기": "wipe" };
const LID_ON_JAR_Z = 0.196;   // 뚜껑 가운데 높이 = 병 높이 190 + 6
const DOING = { open: "뚜껑 여는 중", pour: "붓는 중", lid: "뚜껑 닫는 중", shake: "흔드는 중", hand: "건네는 중", wipe: "닦는 중" };

// ---- 작업대 배치 (미터, z 위쪽, 로봇 베이스가 원점) ----
// 맵 좌표는 labper/grid_coordinates.json (15cm 격자, mm, 베이스 기준). 백엔드가 /api/grid 로 내준다.
// 행,열 = "0,0" (slot_move 1번), "0,1", "1,3" (lid_open 통). 파일이 바뀌면 새로고침만으로 따라온다.
const GRID = await fetch("/api/grid").then((r) => (r.ok ? r.json() : null)).catch(() => null);
if (!GRID) console.error("격자 좌표(/api/grid)를 읽지 못했다. 맵의 통 위치가 기본값으로 그려진다.");
// 읽지 못했을 때의 기본값: 위 파일의 실측 기준 좌표(통 0,0 / 통 1,3 / 뚜껑 1,3)와 0,1 = 0,0 에서 y -150
const FALLBACK = { bottle: { "0,0": { x: 717.55, y: 221.38, z: 104.7 }, "0,1": { x: 717.55, y: 71.38, z: 104.7 }, "0,2": { x: 717.55, y: -78.62, z: 104.7 }, "1,0": { x: 567.55, y: 221.38, z: 104.7 }, "1,3": { x: 570.68, y: -225.13, z: 100.93 } },
                   lid: { "1,3": { x: 576.73, y: -219.56, z: 204.26 } } };
const cellOf = (kind, key) => (GRID && GRID[kind] && GRID[kind][key]) || FALLBACK[kind === "통_옆으로_잡기" ? "bottle" : "lid"][key];
const bottle00 = cellOf("통_옆으로_잡기", "0,0"), bottle01 = cellOf("통_옆으로_잡기", "0,1"), bottle02 = cellOf("통_옆으로_잡기", "0,2");
const bottle10 = cellOf("통_옆으로_잡기", "1,0"), bottle13 = cellOf("통_옆으로_잡기", "1,3"), lid13 = cellOf("뚜껑_위에서_잡기", "1,3");
const SLOT_Z = 0;                                                // 바닥에 둔다 (선반 높이는 코드에 없다)
const SLOT = { cuso4: new THREE.Vector3(bottle00.x / 1000, bottle00.y / 1000, SLOT_Z), methyl: new THREE.Vector3(bottle01.x / 1000, bottle01.y / 1000, SLOT_Z),
                extra: new THREE.Vector3(bottle02.x / 1000, bottle02.y / 1000, SLOT_Z) };
const ANSWER = new THREE.Vector3(bottle13.x / 1000, bottle13.y / 1000, SLOT_Z);   // 1,3 칸
const MOP = new THREE.Vector3(0.41755, 0.22138, SLOT_Z);                       // 걸레 자리: 2,0 칸 (사용자 12-16, wipe_move 와 같음)
const LID_SPOT = new THREE.Vector3(LID_PLACE.x, LID_PLACE.y, SLOT_Z); // 뚜껑 놓는 위치: 2,3 칸. 뚜껑이 실제로 놓이는 자리(props.js)와 같은 값을 쓴다
// 병·받침 실제 치수 (labper/urdf/bottle.urdf, wipe_move.py 의 사용자 알림): 병 높이 190, 몸통 지름 65 x 높이 165, 입구(목) 지름 50.
// 병은 받침(75 mm 정사각형, 높이 40) 위에 서 있다 -> 입구 높이 230 mm. 병 그룹의 원점은 병 높이의 가운데
const BOTTLE_H = 0.19, BOTTLE_BODY_H = 0.165, BOTTLE_R = 0.0325, NECK_R = 0.025, HOLDER_H = 0.04, HOLDER_W = 0.075;
// 붓는 컵 (labper/urdf/cup.urdf, cup_shape.py): 높이 95, 밑 지름 55, 위 지름 78, 벽 2. 받침에 꽂아 컵 바닥 Z 14.7, 잡는 높이는 병(104.7)보다 40 mm 아래
const CUP_H = 0.095, CUP_D0 = 0.055, CUP_D1 = 0.078, CUP_BOTTOM_Z = 0.0147, CUP_GRIP_DOWN = 0.04;
const CUP_HALF = CUP_BOTTOM_Z + CUP_H / 2;       // 바닥에서 컵 중심까지
const HOME_Q = [0, 0, Math.PI / 2, 0, Math.PI / 2, 0];
const TOOL_LEN = 0.205;                     // 플랜지에서 TCP 까지. slot_move.py 의 PICK_J/PICK_X 짝으로 계산(잔차 2.5mm 이하)

// URDF(m0609.white.urdf)의 관절 원점/축. rpy 는 고정축 Rz·Ry·Rx → three 의 'ZYX' 순서.
const JOINTS = [
  { xyz: [0, 0, 0.1345], rpy: [0, 0, 0], meshes: ["1_0"] },
  { xyz: [0, 0.0062, 0], rpy: [0, -1.571, -1.571], meshes: ["2_0", "2_1", "2_2"] },
  { xyz: [0.411, 0, 0], rpy: [0, 0, 1.571], meshes: ["3_0"] },
  { xyz: [0, -0.368, 0], rpy: [1.571, 0, 0], meshes: ["4_0", "4_1"] },
  { xyz: [0, 0, 0], rpy: [-1.571, 0, 0], meshes: ["5_0"] },
  { xyz: [0, -0.121, 0], rpy: [1.571, 0, 0], meshes: ["6_0"] },
];

// 조명 없는 단색 재질. 로봇만 matcap 으로 입체감을 준다.
const flat = (o) => new THREE.MeshBasicMaterial({ color: o.color, transparent: !!o.transparent, opacity: o.opacity ?? 1, side: o.side });
const solid = (color) => new THREE.MeshBasicMaterial({ color });
// 로봇 전용 윤곽선: 조명을 없앤 단색 면에서 링크 모양이 보이도록 꺾이는 모서리에 어두운 선을 긋는다
// 로봇 재질 하나를 모든 부품이 공유한다 (아래 matcap 설명 참고)
const ROBOT_MAT = (() => {
  // matcap: 음영이 "보는 방향" 기준으로만 정해져 조명이 없어도 둥근 입체감이 있고, 부품마다 색이 달라지지 않는다
  const cv = document.createElement("canvas"); cv.width = cv.height = 128; const g = cv.getContext("2d");
  const gr = g.createRadialGradient(46, 40, 6, 64, 64, 66); gr.addColorStop(0, "#ffffff"); gr.addColorStop(0.55, "#d9dde0"); gr.addColorStop(1, "#8f979d");
  g.fillStyle = gr; g.fillRect(0, 0, 128, 128);
  const t = new THREE.CanvasTexture(cv); t.colorSpace = THREE.SRGBColorSpace;
  return new THREE.MeshMatcapMaterial({ color: ROBOT_COLOR, matcap: t, side: THREE.DoubleSide });
})();
// 부품 색: URDF/dae 가 정한 색을 그대로 쓴다 (팔 링크는 dae 의 diffuse, 그리퍼는 URDF 의 rgba). 같은 색은 재질 하나를 나눠 씀
const _robotMats = new Map();
function robotMat(c) {
  const col = new THREE.Color(c.r, c.g, c.b), k = col.getHexString();
  if (!_robotMats.has(k)) _robotMats.set(k, new THREE.MeshMatcapMaterial({ color: col, matcap: ROBOT_MAT.matcap, side: THREE.DoubleSide }));
  return _robotMats.get(k);
}
const ROBOT_EDGE = new THREE.LineBasicMaterial({ color: "#3b4a54" });
function robotEdge(mesh, deg = 28) { mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(mesh.geometry, deg), ROBOT_EDGE)); }
const V = (x, y, z) => new THREE.Vector3(x, y, z);
const cylZ = (rt, rb, h, seg = 48, open = false) => new THREE.CylinderGeometry(rt, rb, h, seg, 1, open).rotateX(Math.PI / 2);
// 확인용: 주소에 ?pose=0,0,90,0,90,0 (도) 를 붙이면 실제 값 대신 그 자세로 고정해서 그린다.
const POSE_DEBUG = (() => { const p = new URLSearchParams(location.search).get("pose"); const v = p && p.split(",").map(Number); return v && v.length === 6 && v.every(Number.isFinite) ? v.map((d) => d * Math.PI / 180) : null; })();

export function createBench(host) {
  const canvasBox = host.querySelector(".stage-canvas") || host;
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.toneMapping = THREE.ACESFilmicToneMapping; renderer.toneMappingExposure = 1.0;
  canvasBox.append(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color("#d6e0e8");      // 실험실 배경: 벽 없이 하나의 밝은 회청색
  scene.fog = new THREE.Fog("#d6e0e8", 2.6, 5.2);            // 바닥이 멀어지면 배경색으로 녹아 가장자리 선이 안 보인다
  const camera = new THREE.PerspectiveCamera(34, 2, 0.05, 20);
  camera.up.set(0, 0, 1);
  camera.position.set(1.7, -1.25, 0.9);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0.4, 0.1, 0.22);
  controls.enableDamping = true;
  controls.maxPolarAngle = Math.PI / 2 - 0.06;
  controls.minDistance = 0.7; controls.maxDistance = 3.2;
  controls.update();


  // 바닥: 실험실 작업대. 어두운 에폭시 상판 + 금속 테두리 (윗면 z=-0.001)
  const benchTop = new THREE.Mesh(new THREE.BoxGeometry(1.75, 1.4, 0.03), flat({ color: "#aab4bd" }));
  benchTop.position.set(0.125, 0.25, -0.016); scene.add(benchTop);
  // 상판 윗면: 반사 없는 균일한 무광 단색
  { const top = new THREE.Mesh(new THREE.PlaneGeometry(1.75, 1.4), new THREE.MeshBasicMaterial({ color: "#2a3238", toneMapped: false }));
    top.position.set(0.125, 0.25, 0.0004); scene.add(top); }
  const glass = () => new THREE.MeshBasicMaterial({ color: "#e4f4f8", transparent: true, opacity: 0.3, side: THREE.DoubleSide, depthWrite: false });
  const BX0 = -0.75, BX1 = 1.0, BY0 = -0.45, BY1 = 0.95, EZ = 0.002, ET = 0.007;               // 상판 범위(위 BoxGeometry 와 같음)
  const glowEdge = flat({ color: "#c3cbd2" });
  for (const [w, d, x, y] of [[BX1 - BX0, ET, (BX0 + BX1) / 2, BY0], [BX1 - BX0, ET, (BX0 + BX1) / 2, BY1], [ET, BY1 - BY0, BX0, (BY0 + BY1) / 2], [ET, BY1 - BY0, BX1, (BY0 + BY1) / 2]]) {
    const e = new THREE.Mesh(new THREE.BoxGeometry(w, d, 0.004), glowEdge); e.position.set(x, y, EZ); scene.add(e);
  }
  // 실험실 방: 바닥(밝은 에폭시), 작업대 다리, 안쪽 벽 두 면과 초록 띠
  const FLOOR_Z = -0.85;
  // 바닥 타일: 아주 옅은 줄눈 (60cm 간격). 멀어지면 안개에 녹아 사라진다
  const tileCv = document.createElement("canvas"); tileCv.width = tileCv.height = 256;
  { const g = tileCv.getContext("2d"); g.fillStyle = "#d1dbe3"; g.fillRect(0, 0, 256, 256); g.fillStyle = "#bfcbd6"; g.fillRect(0, 0, 256, 3); g.fillRect(0, 0, 3, 256); }
  const tileTex = new THREE.CanvasTexture(tileCv); tileTex.colorSpace = THREE.SRGBColorSpace;
  tileTex.wrapS = tileTex.wrapT = THREE.RepeatWrapping; tileTex.repeat.set(20, 20); tileTex.anisotropy = renderer.capabilities.getMaxAnisotropy();
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(12, 12), new THREE.MeshBasicMaterial({ map: tileTex }));
  floor.position.z = FLOOR_Z; scene.add(floor);
  // 바닥 안전선: 작업대 둘레의 노란 테이프 사각형
  { const tapeMat = new THREE.MeshBasicMaterial({ color: "#f2b705" }), X0 = -0.87, X1 = 1.12, Y0 = -0.57, Y1 = 1.07, T = 0.05;
    for (const [w, d, x, y] of [[X1 - X0, T, (X0 + X1) / 2, Y0], [X1 - X0, T, (X0 + X1) / 2, Y1], [T, Y1 - Y0, X0, (Y0 + Y1) / 2], [T, Y1 - Y0, X1, (Y0 + Y1) / 2]]) {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(w, d), tapeMat); m.position.set(x, y, FLOOR_Z + 0.002); scene.add(m);
    } }
  // 작업대 다리: 가는 금속 기둥 네 개
  const legMat = solid("#8e9aa5");
  for (const [lx, ly] of [[-0.68, -0.38], [0.93, -0.38], [-0.68, 0.88], [0.93, 0.88]]) {
    const leg = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.82), legMat);
    leg.position.set(lx, ly, -0.03 - 0.41); scene.add(leg);
  }
  // 실험 소품: 작업 칸에서 떨어진 안쪽 모서리에 삼각 플라스크, 비커, 시험관 꽂이
  const lathe = (pts) => new THREE.LatheGeometry(pts.map(([r, h]) => new THREE.Vector2(r, h)), 40).rotateX(Math.PI / 2);
  const liquidMat = (c) => new THREE.MeshBasicMaterial({ color: c, transparent: true, opacity: 0.9 });
  function flask(x, y, c) {
    const f = new THREE.Mesh(lathe([[0.0, 0], [0.05, 0], [0.052, 0.004], [0.03, 0.09], [0.017, 0.12], [0.017, 0.16], [0.021, 0.163]]), glass()); f.position.set(x, y, 0);
    const l = new THREE.Mesh(lathe([[0.0, 0.004], [0.047, 0.004], [0.031, 0.06], [0.0, 0.06]]), liquidMat(c)); l.position.set(x, y, 0);
    scene.add(f, l);
  }
  function beakerProp(x, y, c) {
    const w = new THREE.Mesh(cylZ(0.035, 0.035, 0.09, 32, true), glass()); w.position.set(x, y, 0.045);
    const bt = new THREE.Mesh(cylZ(0.035, 0.035, 0.003, 32), glass()); bt.position.set(x, y, 0.0015);
    const l = new THREE.Mesh(cylZ(0.033, 0.033, 0.04, 32), liquidMat(c)); l.position.set(x, y, 0.022);
    scene.add(w, bt, l);
  }
  flask(0.93, 0.89, "#7ec8e3"); flask(0.86, 0.9, "#e8a05a"); beakerProp(0.93, 0.79, "#9ad1a0");
  { // 시험관 꽂이
    const rack = new THREE.Group(), wood = solid("#c9d1d8");
    const bar = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.05, 0.012), wood); bar.position.z = 0.07; rack.add(bar);
    for (const sx of [-0.09, 0.09]) { const lg = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.05, 0.075), wood); lg.position.set(sx, 0, 0.037); rack.add(lg); }
    const cols = ["#7ec8e3", "#e8a05a", "#9ad1a0", "#d98aa8", "#7ec8e3"];
    cols.forEach((c, i) => {
      const x = -0.075 + i * 0.0375;
      const tube = new THREE.Mesh(cylZ(0.0085, 0.0085, 0.11, 20, true), glass()); tube.position.set(x, 0, 0.1);
      const liq = new THREE.Mesh(cylZ(0.007, 0.007, 0.05, 20), liquidMat(c)); liq.position.set(x, 0, 0.075);
      rack.add(tube, liq);
    });
    rack.position.set(-0.6, 0.89, 0); rack.rotation.z = 0.08; scene.add(rack);
  }

  // 전자 저울: 로봇 왼쪽 옆 (팔과 같은 색 몸체, 은색 접시, 어두운 표시창)
  { const sc = new THREE.Group();
    const bodyM = ROBOT_MAT;
    const base = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.26, 0.04), bodyM); base.position.z = 0.02;
    const panel = new THREE.Mesh(new THREE.BoxGeometry(0.15, 0.03, 0.004), new THREE.MeshBasicMaterial({ color: "#2a3238" })); panel.position.set(0, -0.105, 0.042);
    const digits = new THREE.Mesh(new THREE.PlaneGeometry(0.1, 0.015), new THREE.MeshBasicMaterial({ color: "#7ee0a8" })); digits.position.set(0, -0.105, 0.0442);
    const pan = new THREE.Mesh(cylZ(0.08, 0.08, 0.006, 48), solid("#c3cbd2")); pan.position.set(0, 0.03, 0.043);
    sc.add(base, panel, digits, pan); sc.position.set(-0.3, 0.0, 0); scene.add(sc); }

  // 격자 칸 표시: 요청한 네 칸(0,0 / 0,1 / 0,2 / 1,3)만 바닥에 원으로 그린다
  for (const [pos, color] of [[SLOT.cuso4, "#6f86b8"], [SLOT.methyl, "#6f86b8"], [SLOT.extra, "#6f86b8"], [ANSWER, "#4cc9f0"], [LID_SPOT, "#ffb020"]]) {
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.04, 0.05, 48), new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide }));
    ring.position.set(pos.x, pos.y, 0.002); scene.add(ring);
  }
  // 병 받침: 초록 75 mm 정사각형, 높이 40 (A·B 두 칸. 0,2 칸은 받침 없음). 병은 이 위에 선다
  for (const pos of [SLOT.cuso4, SLOT.methyl]) {          // 0,2 칸(C)은 받침이 없다 (사용자 12-16)
    const holder = new THREE.Mesh(new THREE.BoxGeometry(HOLDER_W, HOLDER_W, HOLDER_H), solid("#3f9d6b"));
    holder.position.set(pos.x, pos.y, HOLDER_H / 2); scene.add(holder);
  }
  // 걸레: 1,0 칸에 평평하게 (납작한 25 cm 천, wipe_move)
  const mopMesh = new THREE.Mesh(new THREE.BoxGeometry(0.25, 0.25, 0.008), solid("#e8d98a")); mopMesh.position.set(MOP.x, MOP.y, 0.004); scene.add(mopMesh);   // 걸레 (로봇이 집으면 그리퍼를 따라옴)
  // 1,3 칸: 통 + 뚜껑 (lid_open). 뚜껑은 위에서 잡는 점(z)에 얇은 원판으로 표시
  // 정답 위치의 받는 병 (bottle.urdf: 높이 190, 몸통 지름 65 x 165, 목 지름 50). 원점 = 병 높이의 가운데. 위에 뚜껑
  const jar = new THREE.Group();
  { const c = BOTTLE_H / 2, neckH = BOTTLE_H - BOTTLE_BODY_H;
    const b = new THREE.Mesh(cylZ(BOTTLE_R, BOTTLE_R, BOTTLE_BODY_H), glass()); b.position.z = BOTTLE_BODY_H / 2 - c;
    const n = new THREE.Mesh(cylZ(NECK_R, NECK_R, neckH), glass()); n.position.z = BOTTLE_BODY_H + neckH / 2 - c;
    jar.add(b, n); }
  jar.position.set(ANSWER.x, ANSWER.y, BOTTLE_H / 2); scene.add(jar);
  // 빈 통: 건넨 뒤 로봇이 집어 (1,3) 에 꽂는 통. 고정 자리 (696, -241.8) 의 2 cm 받침 위에 서 있다 (handback.py pick_x, pick_y, stand)
  const SPARE = { x: 0.696, y: -0.2418, stand: 0.02, tcpZ: 0.123 };
  const spareStand = new THREE.Mesh(new THREE.BoxGeometry(HOLDER_W, HOLDER_W, SPARE.stand), solid("#8a97a3"));
  spareStand.position.set(SPARE.x, SPARE.y, SPARE.stand / 2); scene.add(spareStand);
  const spare = new THREE.Group();
  { const c = BOTTLE_H / 2, neckH = BOTTLE_H - BOTTLE_BODY_H;
    const b = new THREE.Mesh(cylZ(BOTTLE_R, BOTTLE_R, BOTTLE_BODY_H), glass()); b.position.z = BOTTLE_BODY_H / 2 - c;
    const n = new THREE.Mesh(cylZ(NECK_R, NECK_R, neckH), glass()); n.position.z = BOTTLE_BODY_H + neckH / 2 - c;
    spare.add(b, n);
    const cap = new THREE.Mesh(cylZ(NECK_R + 0.004, NECK_R + 0.004, 0.012, 40), solid("#2fb6e0"));      // 뚜껑 (섞는 통과 같은 모양). 빈 통의 자식이라 집어 옮길 때 같이 움직인다
    cap.position.z = BOTTLE_H / 2 + 0.006; spare.add(cap); }
  spare.position.set(SPARE.x, SPARE.y, SPARE.stand + BOTTLE_H / 2); scene.add(spare);
  const lid = new THREE.Mesh(cylZ(NECK_R + 0.004, NECK_R + 0.004, 0.012, 40), solid("#2fb6e0"));
  lid.position.set(ANSWER.x, ANSWER.y, BOTTLE_H + 0.006); scene.add(lid);       // 병 입구 위에 얹는다

  // ---- 로봇 ----
  const root = new THREE.Group(); scene.add(root);
  const rot = [];
  let parent = root;
  const loader = new ColladaLoader();
  function addMesh(group, file) {
    loader.load(`robot/m0609/MF0609_${file}.dae`, (dae) => {
      // ColladaLoader 는 Z_UP 파일을 Y_UP 으로 보이게 X축 -90도 돌려 놓는다. 이 장면은 Z 가 위라서 그 회전을 되돌린다.
      // (돌린 채로 두면 메시마다 링크 원점 기준으로 90도 틀어져 부품이 따로 떨어져 보인다)
      dae.scene.rotation.set(0, 0, 0);
      dae.scene.scale.setScalar(0.001);
      dae.scene.traverse((o) => {
        if (!o.isMesh) return;
        o.material = Array.isArray(o.material) ? o.material.map((m) => robotMat(m.color)) : robotMat(o.material.color);    // dae 에 적힌 부품 색
        robotEdge(o, 28);
      });
      group.add(dae.scene);
    });
  }
  addMesh(root, "0_0");
  for (const j of JOINTS) {
    const frame = new THREE.Group();
    frame.position.set(...j.xyz);
    frame.rotation.set(j.rpy[0], j.rpy[1], j.rpy[2], "ZYX");
    parent.add(frame);
    const r = new THREE.Group(); frame.add(r);
    j.meshes.forEach((m) => addMesh(r, m));
    rot.push(r); parent = r;
  }

  // OnRobot RG2 그리퍼: URDF(m0609_rg2_bringup/xacro/my_m0609_rg2.urdf.xacro + onrobot_rg2_model_macro.xacro)의 관절 위치·자세와 STL 메시를 그대로 쓴다.
  //   link_6 -(rpy π,-π/2,0)-> tool0 -(rpy π/2,0,π/2)-> rg2_base_link. 손가락 4절 링크는 finger_joint 각도 하나(θ)로 움직인다
  //   (바깥 너클 -θ, 안쪽 너클 -θ, 안쪽 손가락 +θ: 손가락은 늘 평행). TCP(TOOL_LEN)는 손가락 면 높이에 있다.
  const tool = new THREE.Group(); tool.position.z = TOOL_LEN; rot[5].add(tool);
  const RG2_BODY_MAT = robotMat({ r: 0.8, g: 0.8, b: 0.8 }), FINGER_MAT = robotMat({ r: 0.1, g: 0.1, b: 0.1 });   // URDF: 몸·관절 0.8, 손가락 0.1
  function parseSTL(buf, scale = 1) {                  // 바이너리 STL: 헤더 80바이트 + 삼각형 수 + (법선 12 + 꼭짓점 36 + 2)바이트씩
    const dv = new DataView(buf), n = dv.getUint32(80, true), pos = new Float32Array(n * 9);
    for (let i = 0; i < n; i++) for (let k = 0; k < 9; k++) pos[i * 9 + k] = dv.getFloat32(84 + i * 50 + 12 + k * 4, true) * scale;
    const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.BufferAttribute(pos, 3)); g.computeVertexNormals();
    return g;
  }
  const rg2Geo = {};                                   // 파일 이름 -> 지오메트리 (왼쪽·오른쪽이 같이 씀)
  const rg2Mesh = (group, name, mat) => {
    const put = () => { const m = new THREE.Mesh(rg2Geo[name].g, mat); group.add(m); robotEdge(m, 35); };
    if (rg2Geo[name]) { if (rg2Geo[name].g) put(); else rg2Geo[name].wait.push(put); return; }
    rg2Geo[name] = { g: null, wait: [put] };
    fetch(`robot/rg2/${name}.stl`).then((r) => r.arrayBuffer()).then((b) => { rg2Geo[name].g = parseSTL(b); rg2Geo[name].wait.forEach((f) => f()); });
  };
  const eul = (x, y, z) => new THREE.Euler(x, y, z, "ZYX");           // URDF rpy (고정축 XYZ) = 내재 ZYX
  const tool0 = new THREE.Group(); tool0.setRotationFromEuler(eul(Math.PI, -Math.PI / 2, 0)); rot[5].add(tool0);
  const rg2 = new THREE.Group(); rg2.setRotationFromEuler(eul(Math.PI / 2, 0, Math.PI / 2)); tool0.add(rg2);
  rg2Mesh(rg2, "base_link", RG2_BODY_MAT);
  const link = (parent, xyz, rpy) => { const g = new THREE.Group(); g.position.set(...xyz); g.setRotationFromEuler(eul(...rpy)); parent.add(g); return g; };
  const sides = [-1, 1].map((reflect) => {             // 1 = 왼쪽(베이스 -y), -1 = 오른쪽
    const outer = link(rg2, [0, -reflect * 0.017178, 0.125797], [0, 0, reflect > 0 ? 0 : Math.PI]);
    const inner = link(rg2, [0, -reflect * 0.007678, 0.142297], [0, 0, (reflect - 1) * Math.PI / 2]);
    const finger = link(outer, [0, -(0.056770 - 0.017178), 0.163974 - 0.125797], [0, 0, 0]);
    rg2Mesh(outer, "outer_knuckle", RG2_BODY_MAT); rg2Mesh(inner, "inner_knuckle", RG2_BODY_MAT); rg2Mesh(finger, "inner_finger", FINGER_MAT);
    return { outer, inner, finger };
  });
  const TH_MIN = -0.558505, TH_MAX = 0.785398, PAD_Y = 0.0189;   // finger_joint 한계, 손가락 메시에서 마주 보는 면의 y
  const padHalf = (th) => -(-0.017178 - 0.039592 * Math.cos(th) + 0.038177 * Math.sin(th) + PAD_Y);   // 손가락 면에서 가운데까지 거리(m). θ 가 클수록 좁아진다
  // fingerX = 손가락 가운데 위치(가운데에서 m). 손가락 면은 그보다 7 mm 안쪽에 있다고 보고 θ 를 풀어 관절을 돌린다.
  function setFingers(fingerX) {
    const want = fingerX - 0.007;
    let lo = TH_MIN, hi = TH_MAX;
    for (let i = 0; i < 30; i++) { const mid = (lo + hi) / 2; if (padHalf(mid) > want) lo = mid; else hi = mid; }
    const th = Math.min(TH_MAX, Math.max(TH_MIN, (lo + hi) / 2));
    sides.forEach((sd, i) => {
      const rpyZ = i === 0 ? Math.PI : 0;              // 오른쪽(i=0, reflect -1)은 z 로 π 돌아 있다
      sd.outer.setRotationFromEuler(eul(-th, 0, rpyZ));
      sd.inner.setRotationFromEuler(eul(-th, 0, i === 0 ? -Math.PI : 0));
      sd.finger.setRotationFromEuler(eul(th, 0, 0));
    });
  }
  setFingers(OPEN_X);

  // ---- 병 ----
  function makeCup(key, bottomZ = CUP_BOTTOM_Z) {             // 붓는 컵: 위가 넓은 원뿔대(속 빈, 위 열림) + 바닥 + 안의 자갈. 자식 순서(몸, 바닥, 자갈)는 setPicked 가 자갈(2번)을 씀
    const g = new THREE.Group(), c = CUP_H / 2, wall = 0.002;
    const cupM = new THREE.MeshBasicMaterial({ color: "#4099f2", transparent: true, opacity: 0.55, side: THREE.DoubleSide, depthWrite: false });
    const body = new THREE.Mesh(cylZ(CUP_D1 / 2, CUP_D0 / 2, CUP_H, 48, true), cupM);
    const floor = new THREE.Mesh(cylZ(CUP_D0 / 2, CUP_D0 / 2, wall), solid("#3a86d6")); floor.position.z = wall / 2 - c;
    const liqH = 0.05, dm = (h) => CUP_D0 + (CUP_D1 - CUP_D0) * h / CUP_H;
    const liquid = new THREE.Mesh(cylZ((dm(wall + liqH) - 2 * wall) / 2, (dm(wall) - 2 * wall) / 2, liqH), new THREE.MeshBasicMaterial({ color: COLORS[key], transparent: true, opacity: 0.92 }));
    liquid.position.z = wall + liqH / 2 - c;
    g.add(body, floor, liquid);
    g.position.copy(SLOT[key]).z = bottomZ + CUP_H / 2;
    scene.add(g);
    return g;
  }
  const bottles = { cuso4: makeCup("cuso4"), methyl: makeCup("methyl"), extra: makeCup("extra", 0) };      // C(0,2)는 받침 없이 바닥에
  const gripZ0 = bottle00.z / 1000;      // 병을 옆에서 잡는 높이 (통 0,0 의 Z)
  bottles.cuso4.userData.grip = CUP_HALF - (gripZ0 - CUP_GRIP_DOWN);   // 컵은 병보다 40 mm 아래를 잡는다
  bottles.methyl.userData.grip = CUP_HALF - (gripZ0 - CUP_GRIP_DOWN);
  bottles.extra.userData.grip = CUP_H / 2 - (gripZ0 - CUP_GRIP_DOWN);   // 바닥에 선 컵의 가운데
  // 잡는 점(TCP) 높이에서 물건 중심까지: 병은 옆에서 z 104.7 mm, 통도 같은 높이, 뚜껑은 위에서 204.3 mm
  const item = (obj, grip, width) => ({ obj, grip, width, home: { x: obj.position.x, y: obj.position.y, z: obj.position.z } });
  const gripZ = bottle00.z / 1000;
  // spare(빈 통)는 TCP Z 123 mm 에서 잡는다
  const propItems = {
    A: item(bottles.cuso4, bottles.cuso4.userData.grip, 0.037), B: item(bottles.methyl, bottles.methyl.userData.grip, 0.037),
    C: item(bottles.extra, bottles.extra.userData.grip, 0.037),
    jar: item(jar, BOTTLE_H / 2 - gripZ, 0.057), spare: item(spare, SPARE.stand + BOTTLE_H / 2 - SPARE.tcpZ, 0.057), lid: item(lid, LID_ON_JAR_Z - lid13.z / 1000, 0.059),
    mop: item(mopMesh, 0.004 - 0.02577, 0.003),       // 걸레: 손끝이 바닥에 닿는 TCP 높이 25.77 mm (wipe_move TABLE_Z) 에서 걸레 가운데(4 mm)까지. 얇아서 손가락을 거의 닫음
  };
  // 손가락: 로봇이 실제 그리퍼 폭(snap.gripper, mm)을 보내면 그걸 따르고, 없으면 props 가 단계 이름으로 추정한 값을 쓴다
  let liveX = null, guessX = OPEN_X;
  const setFingersGuess = (x) => { guessX = x; if (liveX === null) setFingers(x); };
  const props = createProps({ THREE, scene, tool, setFingers: setFingersGuess, items: propItems });
  function followGripper(mm) {
    if (typeof mm === "number" && mm >= 0 && mm <= 125) {
      const x = mm / 2000 + 0.007;                      // 손가락 면 사이 폭 -> 손가락 가운데 위치 (setFingers 의 want = fingerX - 7 mm 의 반대)
      if (liveX === null || Math.abs(x - liveX) > 0.0003) { liveX = x; setFingers(x); }
    } else if (liveX !== null) { liveX = null; setFingers(guessX); }
  }

  function setQ(vals) { for (let i = 0; i < 6; i++) rot[i].rotation.z = vals[i]; }
  setQ(HOME_Q);                       // 관절값을 받기 전에 보이는 자세

  // ---- 라벨 (DOM) ----
  const labelBox = host.querySelector(".stage-labels");
  const mk = (cls, text = "") => { const d = document.createElement("div"); d.className = "tag " + cls; d.textContent = text; labelBox.append(d); return d; };
  const tagCu = mk("tag-cu", "A 컵"), tagMo = mk("tag-mo", "B 컵"), tagExtra = mk("tag-mo", "C 컵"), tagAnswer = mk("tag-answer", "정답 위치"), tagLid = mk("tag-lid", "뚜껑 놓는 곳"), tagMop = mk("tag-mop", "걸레");   // 칸 좌표(0,0 등)는 화면에 쓰지 않는다
  const tagAct = mk("tag-act");

  const proj = new THREE.Vector3();
  function place(el, world, dx = 0, dy = 0) {
    proj.copy(world).project(camera);
    const w = renderer.domElement.clientWidth, h = renderer.domElement.clientHeight;
    el.style.transform = `translate(${(proj.x * 0.5 + 0.5) * w + dx}px, ${(-proj.y * 0.5 + 0.5) * h + dy}px)`;
  }
  const wp = new THREE.Vector3();

  // ---- 프레임 루프 ----
  function frame() {
    controls.update();
    renderer.render(scene, camera);
    bottles.cuso4.getWorldPosition(wp); place(tagCu, wp.add(V(0, 0, 0.09)));
    bottles.methyl.getWorldPosition(wp); place(tagMo, wp.add(V(0, 0, 0.09)));
    bottles.extra.getWorldPosition(wp); place(tagExtra, wp.add(V(0, 0, 0.09)));
    place(tagAnswer, V(ANSWER.x, ANSWER.y, 0.04));
    place(tagLid, V(LID_SPOT.x, LID_SPOT.y, 0.04));
    place(tagMop, V(MOP.x, MOP.y, 0.03));
    tool.getWorldPosition(wp); place(tagAct, wp, 22, -26);
    requestAnimationFrame(frame);
  }

  function resize() {
    const w = canvasBox.clientWidth, h = canvasBox.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(canvasBox); resize();
  requestAnimationFrame(frame);

  // ---- 서버 상태 반영 ----
  const CUPS = { A: [bottles.cuso4, tagCu], B: [bottles.methyl, tagMo], C: [bottles.extra, tagExtra] };
  const CUP_COLOR = { A: COLORS.cuso4, B: COLORS.methyl, C: COLORS.extra };
  function setPicked(picked) {                          // 안 고른 컵은 흐리게
    for (const [n, [obj, tag]] of Object.entries(CUPS)) {
      const on = picked.includes(n);
      obj.children[2].material.color.set(on ? CUP_COLOR[n] : "#9aa5b3");
      tag.style.opacity = on ? "1" : "0.45";
    }
  }
  let wasHandDone = false;
  function update(snap) {
    if (snap.picked) setPicked(snap.picked);
    const q = POSE_DEBUG || snap.joints;                // 팔은 실제 관절값만 따른다
    if (q) setQ(q);
    props.update(snap.external, snap.external && PART_ACTION[snap.external.part]);
    // 사람에게 건넨 통은 건네기가 끝나면 없어져야 한다. 단계 이름을 못 받았거나(끝난 뒤에 화면을 연 경우) 다른 곳에서 돌린 전체 실행이 닦기까지 왔으면 끝난 것으로 본다.
    // 닦기만 따로 돌릴 때는 건네기 단계가 없어 그대로 둔다. 건네기 끝남 -> 아님(초기화·새 실행)으로 바뀌면 통을 제자리로 되돌린다
    const handAt = (snap.steps || []).findIndex((s) => s.action === "hand");
    const handDone = handAt >= 0 && handAt < snap.done;
    const full = snap.external && /^full/.test(snap.external.name || "") && PART_ACTION[snap.external.part] === "wipe";
    if (handDone || full) props.handedOver(); else if (wasHandDone) props.reset();
    wasHandDone = handDone;
    followGripper(snap.gripper);
    const cur = snap.current >= 0 ? snap.steps[snap.current] : null;
    tagAct.textContent = !cur ? "" : snap.state === "estop" ? "정지" : DOING[cur.action];
  }

  return { update };
}
