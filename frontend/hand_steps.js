// 건네기 세부 단계 판정 (app.js 가 씀). DOM 이 없어 node 에서 시험할 수 있다 (frontend/test_hand_steps.mjs).
// 단계: 0 내밀기, 1 잡지 마세요, 2 지금 잡으세요, 3 놓고 물러나기, 4 빈 통 집기, 5 받침에 꽂기
// full_process 는 건넨 뒤 고정 자리의 빈 통을 집어 (1,3) 받침에 꽂는다 (handback.fetch). 사람에게서 받는 옛 흐름(receive)의 이름도 같은 칸으로 본다.
export const HAND_SUBS = ["사람 쪽으로 내밀기", "잡지 마세요 · 힘 재는 중", "지금 잡고 들어 올리세요", "놓고 물러나기", "빈 통 집기", "받침에 꽂기"];

const PICK_EMPTY = /받침에 넣을 통 위로|그리퍼 \d+ mm 로 벌리기|잡는 높이로|^통 잡기$|빈 통|넛지|손가락 사이|손을 떼|거둬들이/;   // 4
const SEAT = /똑바로 들기|옮기기|넣기|받침|책상|다시 잡|입구/;                                                              // 5

/** text: 로봇이 보낸 단계 이름, last: 바로 앞 칸(없으면 -1) -> 칸 번호, 모르면 -1 */
export function handSub(text, last = -1) {
  let i = PICK_EMPTY.test(text) && !/받침 입구|구멍 입구/.test(text) ? 4 : SEAT.test(text) ? 5
    : /놓기|물러나|올라가기/.test(text) ? 3 : /들어 올리세요/.test(text) ? 2 : /잡지 마세요|힘 재는/.test(text) ? 1 : /내밀|잡기|들기/.test(text) ? 0 : -1;
  if (i >= 0 && i < 4 && last >= 4) i = last;                 // 빈 통을 다룬 뒤의 '그리퍼 놓기' 같은 이름에 앞 칸으로 안 돌아감
  if (i === 4 && last === 5) i = 5;                           // 꽂는 중에 '잡기' 비슷한 이름이 와도 되돌아가지 않음 (다시 잡기 재시도는 5 칸 안)
  return i;
}

/** 사람이 해야 할 때만 알림 창을 띄운다: 힘 재는 동안(1), 잡고 들어 올리세요(2), 사람에게서 빈 통을 받는 옛 흐름의 넛지(4 + 넛지 이름).
 *  고정 자리 빈 통을 로봇이 집는 동안(4)은 사람 일이 없다 */
export function needsHuman(sub, text) {
  return sub === 1 || sub === 2 || (sub === 4 && /받으려고|넛지|손가락 사이|빈 통 잡기|손을 떼|거둬들이/.test(text));
}
