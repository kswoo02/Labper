// node frontend/test_hand_steps.mjs : 건네기 단계 이름 -> 화면 칸 번호
import assert from "node:assert/strict";
import { handSub, needsHuman, HAND_SUBS } from "./hand_steps.js";
const run = (names) => { let last = -1; return names.map((t) => (last = handSub(t, last) < 0 ? last : handSub(t, last))); };
// full_test 의 건네기 + 빈 통 꽂기 (handover.run -> handback.fetch)
const seq = ["사람 쪽으로 내밀기", "잡지 마세요 · 힘 재는 중", "지금 잡고 들어 올리세요", "그리퍼 놓기", "물러나기",
  "관절 이동: 받침에 넣을 통 위로 (696, -241.8)", "그리퍼 110 mm 로 벌리기", "똑바로 내려가 잡는 높이로 (TCP Z 123)", "통 잡기",
  "똑바로 들기 (TCP Z 363)", "받침 입구 위로 옮기기", "구멍 입구 10 mm 위까지", "힘을 보며 구멍 입구 높이까지 내려가기", "그리퍼 놓기", "놓은 통 위로 올라가기 (TCP Z 300)"];
assert.deepEqual(run(seq), [0, 1, 2, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 5, 5]);
assert.equal(HAND_SUBS.length, 6);
// 사람 알림: 힘 재는 중·잡으세요만. 고정 자리 빈 통 집기에는 사람 일이 없다
assert.ok(needsHuman(1, "") && needsHuman(2, ""));
for (const t of seq.slice(5, 9)) assert.equal(needsHuman(4, t), false, t);
// 옛 흐름(사람에게서 받기)의 넛지는 그대로 알림
assert.ok(needsHuman(4, "빈 통을 받으려고 그리퍼를 110 mm 로 벌림") && needsHuman(4, "사람이 손을 떼기를 기다림"));
assert.equal(handSub("빈 통 잡기", 3), 4);
console.log("ok");
