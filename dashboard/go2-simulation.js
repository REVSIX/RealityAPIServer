const layout = await fetch("../assets/blockout.json").then(response => {
  if (!response.ok) throw new Error("Room layout could not load.");
  return response.json();
});
const panel = document.querySelector(".app-layout");
panel.innerHTML = `
  <section class="go2-map" aria-label="Lab map">
    <canvas aria-label="Click clear floor to place a target. Drag the target to simulate Quest input."></canvas>
  </section>
  <aside class="dashboard go2-controls">
    <a href="./">Robot Room</a>
    <strong class="go2-label">SIMULATION</strong>
    <h1>Go2 goals</h1>
    <p id="go2-status" role="status">Connecting…</p>
    <p id="go2-position"></p>
    <p id="go2-target">Choose a point on the map or Home.</p>
    <div class="go2-actions"><button id="go2-home">Home</button><button id="go2-send" disabled>Send goal</button><button id="go2-cancel" disabled>Cancel</button></div>
    <form id="go2-input"><label for="go2-text">Text goal</label>
      <div class="go2-actions"><input id="go2-text" placeholder="go home" autocomplete="off"><button>Send text goal</button></div>
    </form>
    <details><summary>Test the connection</summary>
      <button id="go2-pose">Pause pose feed</button>
      <button id="go2-socket">Disconnect controller</button>
    </details>
  </aside>`;
const el = id => document.getElementById(id);
const canvas = panel.querySelector("canvas");
const ctx = canvas.getContext("2d");
const send = el("go2-send");
const cancel = el("go2-cancel");
const pause = el("go2-pose");
const connection = el("go2-socket");
const home = [1, 14];
const maxX = Math.max(...layout.room.map(([x]) => x));
const maxY = Math.max(...layout.room.map(([, y]) => y));
let selected = null;
let state = null;
let errorMessage = "";
let socket;
let sequence = 0;
let posePaused = false;
let dragging = false;
const replies = new Map();

function scale() {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  const unit = Math.max(1, Math.min((w - 52) / maxX, (h - 52) / maxY));
  return { unit, left: (w - maxX * unit) / 2, top: (h + maxY * unit) / 2 };
}

function draw() {
  const ratio = devicePixelRatio;
  const w = Math.round(canvas.clientWidth * ratio), h = Math.round(canvas.clientHeight * ratio);
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  const { unit, left, top } = scale();
  const screen = ([x, y]) => [left + x * unit, top - y * unit];
  function line(points, stroke, fill) {
    if (!points.length) return;
    ctx.beginPath();
    ctx.moveTo(...screen(points[0]));
    for (const point of points.slice(1)) ctx.lineTo(...screen(point));
    if (fill) { ctx.closePath(); ctx.fillStyle = fill; ctx.fill(); }
    ctx.strokeStyle = stroke; ctx.stroke();
  }
  function marker(point, color, radius) {
    ctx.beginPath(); ctx.arc(...screen(point), radius, 0, 2 * Math.PI);
    ctx.fillStyle = color; ctx.fill();
  }
  ctx.lineWidth = 1.5;
  line(layout.room, "#558894", "#152e37");
  for (const obstacle of layout.obstacles) line(obstacle.polygon, "#65838a", "#29444e");
  ctx.lineWidth = 2;
  line(state?.trail || [], "#79dbdc");
  marker(home, "#7aa6ff", 4);
  if (state?.goal) marker(state.goal, "#f6bc70", 6);
  if (selected) {
    const [x, y] = screen(selected);
    ctx.beginPath(); ctx.arc(x, y, 9, 0, 2 * Math.PI);
    ctx.strokeStyle = "#fbdaac"; ctx.stroke();
  }
  if (state?.pose) {
    const { x, y, yaw } = state.pose;
    marker([x, y], state.stale ? "#819099" : "#77e1cd", 7);
    line([[x, y], [x + Math.cos(yaw) * 0.45, y + Math.sin(yaw) * 0.45]], "#e9ffef");
  }
}
new ResizeObserver(draw).observe(canvas);

function select(position) {
  selected = position;
  el("go2-target").textContent = "Target " + position.map(value => value.toFixed(2)).join(", ") + " m";
  render();
}
function selectPointer(event) {
  const bounds = canvas.getBoundingClientRect();
  const view = scale();
  select([(event.clientX - bounds.left - view.left) / view.unit, (view.top - event.clientY + bounds.top) / view.unit]);
}
canvas.addEventListener("pointerdown", event => { dragging = true; canvas.setPointerCapture(event.pointerId); selectPointer(event); });
canvas.addEventListener("pointermove", event => { if (dragging) selectPointer(event); });
canvas.addEventListener("lostpointercapture", () => { dragging = false; });

function render() {
  const connected = socket?.readyState === WebSocket.OPEN;
  const status = state ? state.status + (state.stale && state.status !== "stale pose" ? " · pose feed stale" : "") : "Waiting for simulated pose";
  el("go2-status").textContent = errorMessage || (connected ? status : "Controller disconnected");
  el("go2-position").textContent = state?.pose
    ? `${state.mode === "planner" ? "ROS planner" : "Waypoint follower"} · ${state.pose.speed.toFixed(2)} m/s`
    : "";
  send.disabled = !connected || !selected || !state || state.stale;
  cancel.disabled = !connected || state?.status !== "moving";
  pause.disabled = !connected;
  connection.textContent = connected ? "Disconnect controller" : "Reconnect controller";
  draw();
}
function request(action, fields = {}) {
  return new Promise((resolve, reject) => {
    if (socket?.readyState !== WebSocket.OPEN) { reject(new Error("Controller disconnected.")); return; }
    const id = ++sequence;
    const timeout = setTimeout(() => { replies.delete(id); reject(new Error("The simulation server did not respond.")); }, 1500);
    replies.set(id, message => {
      clearTimeout(timeout);
      if (message.ok) { state = message.state; resolve(); }
      else reject(new Error(message.error));
    });
    socket.send(JSON.stringify({ id, action, ...fields }));
  });
}
async function action(name, fields) {
  errorMessage = "";
  try { await request(name, fields); } catch (error) { errorMessage = error.message; }
  render();
}
function connect() {
  const endpoint = new URLSearchParams(location.search).get("port") || "65432";
  if (!/^\d{1,5}$/.test(endpoint) || Number(endpoint) > 65535) throw new Error("Choose a valid simulation port.");
  socket = new WebSocket(`ws://${location.hostname}:${endpoint}`);
  socket.onmessage = event => {
    const message = JSON.parse(event.data);
    const reply = replies.get(message.id);
    replies.delete(message.id);
    reply?.(message);
  };
  socket.onopen = () => { errorMessage = ""; render(); };
  socket.onclose = () => { errorMessage = ""; render(); };
}
el("go2-home").onclick = () => select(home);
send.onclick = () => action("go2_goal", { x: selected[0], y: selected[1] });
cancel.onclick = () => action("go2_cancel");
pause.onclick = async () => {
  const enabled = posePaused;
  await action("go2_pose_feed", { enabled });
  if (!errorMessage) posePaused = !enabled;
  pause.textContent = posePaused ? "Resume pose feed" : "Pause pose feed";
};
connection.onclick = () => socket?.readyState === WebSocket.OPEN ? socket.close() : connect();
el("go2-input").onsubmit = event => {
  event.preventDefault();
  if (el("go2-text").value.trim().toLowerCase() === "go home") {
    select(home);
    void action("go2_goal", { home: true });
  } else {
    errorMessage = 'Enter “go home” or pick a point on the map.';
    render();
  }
};

let polling = false;
setInterval(async () => {
  if (socket?.readyState !== WebSocket.OPEN || polling) return;
  polling = true;
  try { await request("go2_state"); } catch (error) { errorMessage = error.message; }
  finally { polling = false; render(); }
}, 100);
connect();
