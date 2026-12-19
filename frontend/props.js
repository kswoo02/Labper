// 병·뚜껑·통이 그리퍼를 따라 움직이게 한다. 실제 그리퍼를 재는 것이 아니라 로봇이 보내는 단계 이름(external)과
// 팔의 실제 위치(TCP)로 추정한 표시라서, 로봇이 물건을 놓쳐도 화면에서는 들고 있는 것으로 보인다.
// three 를 import 하지 않고 받아 쓴다 (node 에서 실행 기록을 재생해 시험할 수 있게).

export const OPEN_X = 0.065;                // 벌린 손가락 위치. 통(반지름 50 mm)과 뚜껑보다 넓어야 겹치지 않는다
export const LID_PLACE = { x: 0.424, y: -0.218, z: 0.006 };   // 연 뚜껑을 내려놓는 곳 (full_process.py LID_PLACES 의 (2,3))
const LID_ON_JAR_Z = 0.206;

/**
 * items: { A, B, C, jar, lid } 각각 { obj, home: {x,y,z}, grip: 잡는 점 높이에서 물건 중심까지(z), width: 손가락 위치 }
 * scene/tool: 물건을 놓을 곳과 그리퍼 끝(TCP). setFingers(x): 손가락 벌림
 */
export function createProps({ THREE, scene, tool, items, setFingers }) {
  let held = "", bottle = "", part = "", lidAtJar = false, fingers = OPEN_X, fetching = false;
  const tcp = new THREE.Vector3();

  const grip = (x) => { if (x !== fingers) { fingers = x; setFingers(x); } };

  function put(name, pos) {                 // 바닥(작업대)에 똑바로 세워 둔다
    const o = items[name].obj;
    scene.add(o);
    o.position.set(pos.x, pos.y, pos.z);
    o.quaternion.identity();
  }

  function take(name) {                     // TCP 에 잡힌 자세로 맞춘 뒤 그리퍼에 붙인다 (신호가 늦어 이미 들기 시작했어도 맞게)
    if (held === name) return;
    drop();
    const it = items[name];
    put(name, { x: tcp.x, y: tcp.y, z: tcp.z + it.grip });
    held = name;
    grip(it.width);
    if (name === "mop") { followMop(); return; }   // 걸레는 손에 붙이지 않음 (followMop)
    tool.updateWorldMatrix(true, false);
    tool.attach(it.obj);
  }

  // 걸레는 손 위치만 따라가고 모양은 그대로 (12-18 사용자: 문지를 때 걸레 모양이 왔다갔다함). 손에 붙이면 문지르는 동안
  // 손이 조금씩 기울고 돌 때마다 25 cm 판이 같이 기울고 돌아 흔들려 보였다. 실제 천은 바닥에 평평하게 깔려 있으므로
  // 늘 평평하게, 방향도 놓여 있던 그대로 두고, 눌러서 TCP 가 바닥 아래로 가도 바닥 밑으로 들어가지 않게 한다
  function followMop() {
    const it = items.mop;
    it.obj.position.set(tcp.x, tcp.y, Math.max(it.home.z, tcp.z + it.grip));
    it.obj.quaternion.identity();
  }

  const lidHome = () => ({ x: items.jar.home.x, y: items.jar.home.y, z: LID_ON_JAR_Z });

  function drop() {                         // 정해진 제자리에 내려놓는다
    if (held === "lid") put("lid", part === "open" ? LID_PLACE : lidHome());
    else if (held === "jar") {
      put("jar", items.jar.home);
      if (items.lid.obj.parent !== scene) put("lid", lidHome());
    } else if (held === "spare") put("spare", items.jar.home);        // 빈 통은 건넨 통이 있던 (1,3) 자리에 꽂는다
    else if (held) put(held, items[held].home);
    held = "";
    grip(OPEN_X);
  }

  // 뚜껑은 통 위에 닫혀 있으면 통과 함께 움직인다
  function lidFollowsJar(on) {
    if (on) { items.jar.obj.updateWorldMatrix(true, false); items.jar.obj.attach(items.lid.obj); }
    else if (items.lid.obj.parent === items.jar.obj) scene.attach(items.lid.obj);
  }

  function handedOver() {                   // 사람에게 건넨 통은 화면에서 뺀다 (뚜껑도 같이). 이미 빠졌으면 아무것도 안 함
    if (!items.jar.obj.parent) return;
    lidFollowsJar(true); items.jar.obj.removeFromParent();
    if (held === "jar") { held = ""; grip(OPEN_X); }
  }

  function reset() {
    held = ""; bottle = ""; lidAtJar = false; fetching = false;
    for (const name of ["A", "B", "C", "jar", "spare", "mop"]) put(name, items[name].home);
    put("lid", lidHome());
    grip(OPEN_X);
  }

  /** ext: 서버의 external {part, step, text} 또는 null. 팔 자세를 반영한 뒤에 부른다 */
  function update(ext, partKey) {
    tool.updateWorldMatrix(true, false);
    tool.getWorldPosition(tcp);
    if (held === "mop") followMop();
    if (!ext || !partKey) return;           // 도는 작업이 없으면 그대로 둔다 (들고 멈췄으면 계속 들고 있는 것)
    const text = ext.text || "", n = ext.step || 0;
    if (partKey !== part) {
      if (partKey === "check" || (partKey === "open" && part !== "check")) reset();
      if (part === "hand" && partKey !== "check" && partKey !== "open") handedOver();     // 건네기가 끝나 다음 단계로 넘어갔는데 아직 남아 있으면 치움 (놓는 단계 이름을 화면이 못 받았을 때)
      part = partKey; fetching = false;
      // 도중에 화면을 연 경우에도 맞게: 붓는 동안 뚜껑은 내려놓은 곳, 섞는 동안은 통 위
      if (part === "pour" && held !== "lid") put("lid", LID_PLACE);
      if (part === "shake" && held !== "lid") put("lid", lidHome());
    }
    bottle = (text.match(/(?:^|\s)([ABC]) /) || [])[1] || bottle;

    if (part === "check") {                 // 통 확인: 들지 않고 잡아 보기만 한다
      if (/잡아|잡기|닫/.test(text)) grip(items[/통/.test(text) ? "jar" : bottle || "A"].width);
      else grip(OPEN_X);
    } else if (part === "open") {           // 신호가 'open' 하나뿐이라 팔 위치로 판단
      const jar = items.jar.home;
      const fromJar = Math.hypot(tcp.x - jar.x, tcp.y - jar.y);
      if (fromJar < 0.025 && tcp.z < 0.217) { lidAtJar = true; grip(items.lid.width); }      // 잡는 높이 z 204 mm
      else if (lidAtJar && !held && (fromJar > 0.04 || tcp.z > 0.225)) { lidAtJar = false; take("lid"); }   // 똑바로 들 때도 따라온다
      if (held === "lid" && Math.hypot(tcp.x - LID_PLACE.x, tcp.y - LID_PLACE.y) < 0.03 && tcp.z < 0.06) drop();
    } else if (part === "pour") {
      if (/그리퍼 놓기|다 벌리/.test(text)) drop();
      else if (bottle && /^[ABC] 잡기$|무게 재기$/.test(text) && !/빈손/.test(text)) take(bottle);
    } else if (part === "wipe") {           // wipe_move 단계 이름: "N N 누른 채 걸레 집기" ~ "걸레 놓기 (그리퍼 ..)". 도중에 열었어도 문지르는 단계면 들고 있는 것으로 본다
      if (/걸레 놓기/.test(text)) drop();
      else if (/걸레 집기$|문지르기|^\[\d+\]|받침을 피해|걸레 든 채/.test(text)) take("mop");
    } else if (part === "lid" && n) {       // lid_close 단계 번호: 6 잡기 ~ 11 내리기, 12 부터는 통 위에 놓인 뚜껑
      if (n >= 6 && n < 12) take("lid");
      else if (n >= 12 && held === "lid") drop();
      else if (n >= 12) put("lid", lidHome());
    } else if (part === "shake" && n) {     // shake_move 단계 번호: 7 잡기, 22 놓기
      if (n >= 7 && n < 22) {
        if (held !== "jar") { take("jar"); lidFollowsJar(true); }
      } else if (n >= 22 && held === "jar") { lidFollowsJar(false); drop(); }
    } else if (part === "hand") {           // 건네기: 섞은 통을 든 채 오거나, (1,3) 에서 잡음. 놓으면 사람이 가져간 것으로 보고 화면에서 뺀다
      // 빈 통 꽂기 (handback.fetch): 고정 자리의 빈 통을 집어 (1,3) 받침에 넣는다. 단계 이름: '관절 이동: 받침에 넣을 통 위로' -> '통 잡기' -> '받침 입구 위로 옮기기' -> '그리퍼 놓기'
      if (/받침에 넣을 통 위로/.test(text)) { fetching = true; handedOver(); }      // 빈 통을 집으러 가는 것은 건넨 뒤
      if (fetching && items.spare) {
        if (/^통 잡기$/.test(text)) take("spare");
        else if (held === "spare" && /그리퍼 놓기/.test(text)) { drop(); fetching = false; }
        return;
      }
      if (/그리퍼 놓기|물러나|올라가기/.test(text)) {
        if (held === "jar") handedOver();
      } else if (held !== "jar" && items.jar.obj.parent && /잡기|들기|내밀|잡지 마세요|들어 올리세요/.test(text)) { take("jar"); lidFollowsJar(true); }
    }
  }

  reset();
  return { update, handedOver, reset, get held() { return held; } };
}
