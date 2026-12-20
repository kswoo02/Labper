// node frontend/test_link.mjs : 서버와의 연결이 조용히 끊겨도 알아채고 다시 잇는지
import assert from "node:assert/strict";
import { openLink, STALE_MS } from "./link.js";
let t = 0, tick, retry = [], downs = [], got = [], socks = [], again = true;
class Socket { constructor() { this.readyState = 1; this.sent = []; socks.push(this); } send(x) { this.sent.push(x); } close() { this.closed = true; } }
const link = openLink({ url: "ws://x", Socket, now: () => t, later: (f) => retry.push(f), every: (f) => { tick = f; },
  onMessage: (m) => got.push(m), onDown: (c) => { downs.push(c); return again; } });
socks[0].onmessage({ data: '{"type":"state"}' });
link.send({ type: "estop" });
assert.deepEqual([got.length, socks[0].sent.length], [1, 1]);
t = STALE_MS; tick(); assert.equal(downs.length, 0);
t = STALE_MS + 1; tick(); tick();                              // 닫혔다는 알림 없이 조용히 끊김
assert.deepEqual([downs, retry.length, socks[0].closed, socks[0].onmessage], [[0], 1, true, null]);
link.send({ type: "estop" }); assert.equal(socks[0].sent.length, 1);
retry.pop()(); assert.equal(socks.length, 2);
tick(); assert.equal(downs.length, 1);                         // 새로 이은 뒤 바로 또 끊지 않음
again = false; socks[1].onclose({ code: 4401 });               // 로그인 필요: 저절로 다시 잇지 않음
assert.deepEqual([downs[1], retry.length], [4401, 0]);
link.open(); link.open(); assert.equal(socks.length, 3);
console.log("ok");
