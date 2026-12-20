// 서버와의 WebSocket 한 줄. 끊기면 다시 잇고, 열려 있는 것처럼 보여도 STALE_MS 동안 아무것도 안 오면 끊긴 것으로 본다
// (와이파이가 끊기면 브라우저가 한참 뒤에야 알려 줘서, 화면이 옛 상태로 멈춰 있었다. 서버는 상태를 1초마다 보낸다)
export const STALE_MS = 5000, RETRY_MS = 1500, CHECK_MS = 1000;

export function openLink({ url, onMessage, onDown, Socket = WebSocket, now = () => Date.now(), later = setTimeout, every = setInterval }) {
  let ws = null, last = 0;
  function down(code) {
    const old = ws;
    ws = null;
    if (old) { old.onmessage = old.onclose = null; try { old.close(); } catch { /* 이미 닫힘 */ } }
    if (onDown(code) !== false) later(open, RETRY_MS);        // onDown 이 false 를 돌려주면 다시 잇지 않음 (로그인 필요)
  }
  function open() {
    if (ws) return;
    last = now();
    ws = new Socket(url);
    ws.onmessage = (e) => { last = now(); onMessage(JSON.parse(e.data)); };
    ws.onclose = (e) => down(e.code);
  }
  every(() => { if (ws && now() - last > STALE_MS) down(0); }, CHECK_MS);
  open();
  return { open, send: (msg) => { if (ws && ws.readyState === 1) ws.send(JSON.stringify(msg)); } };
}
