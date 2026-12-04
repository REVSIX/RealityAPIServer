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
    <h1>Go2 mission</h1>
    <p id="go2-status" role="status">Connecting…</p>
    <p id="go2-position"></p>
    <p id="go2-target">Choose a point on the map or Home.</p>
    <div class="go2-actions"><button id="go2-home">Home</button><button id="go2-send" disabled>Send goal</button><button id="go2-cancel" disabled>Cancel</button></div>
    <section id="go2-mission" hidden aria-labelledby="go2-sequence-heading">
      <h2 id="go2-sequence-heading">Sequence</h2>
      <label for="go2-motion">Motion</label>
      <select id="go2-motion"></select>
      <div class="go2-actions">
        <button id="go2-play">Play now</button>
        <button id="go2-add-motion">Queue motion</button>
        <button id="go2-add-goal">Queue target</button>
      </div>
      <ol id="go2-steps"></ol>
      <div class="go2-actions">
        <button id="go2-run">Run sequence</button>
        <button id="go2-clear">Clear</button>
      </div>
      <p id="go2-active"></p>
    </section>
    <form id="go2-input"><label for="go2-text">Text command</label>
      <div class="go2-actions"><input id="go2-text" placeholder="go home, wave, or heart" autocomplete="off"><button>Send command</button></div>
    </form>
    <details><summary>Test the connection</summary>
      <button id="go2-pose">Pause pose feed</button>
      <button id="go2-socket">Disconnect controller</button>
      <button id="go2-lidar-feed" hidden>Occlude simulated lidar</button>
      <button id="go2-relocalize" hidden>Test localization recovery</button>
      <button id="go2-reset" hidden>Reset virtual robot</button>
    </details>
    <label id="go2-map-control" hidden><input type="checkbox" id="go2-show-map"> Show mapped cells</label>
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
const draft = [];
let availableActions = [];
let mapRevision = "0";
let cellSize = 0;
let mapped = new Map();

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
  if (el("go2-show-map").checked) {
    for (const [x, y, probability] of mapped.values()) {
      if (Math.abs(probability - 0.5) < 0.1) continue;
      ctx.fillStyle = probability > 0.5 ? "rgba(255, 174, 107, .62)" : "rgba(99, 195, 170, .12)";
      ctx.fillRect(...screen([x * cellSize, (y + 1) * cellSize]), cellSize * unit, cellSize * unit);
    }
  }
  for (const obstacle of layout.obstacles) line(obstacle.polygon, "#65838a", "#29444e");
  ctx.lineWidth = 2;
  line(state?.trail || [], "#79dbdc");
  marker(home, "#7aa6ff", 4);
  if (state?.physics) marker(state.physics.qpos.slice(0, 2), "#c0b0eb", 3);
  for (const step of draft) if (step.kind === "goal") marker([step.x, step.y], "#899ad2", 4);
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
  const isPhysics = state?.backend === "physics";
  const controller = isPhysics ? (state.physics?.policy === "onnx" ? "MuJoCo ONNX" : "MuJoCo") : "Kinematic";
  el("go2-position").textContent = state?.pose
    ? `${state.mode === "planner" ? "ROS planner" : "Waypoint follower"} · ${controller} · ${state.pose.speed.toFixed(2)} m/s`
    : "";
  send.disabled = !connected || !selected || !state || state.stale || state.physics?.fallen;
  cancel.disabled = !connected || !state?.active;
  pause.disabled = !connected;
  connection.textContent = connected ? "Disconnect controller" : "Reconnect controller";
  el("go2-mission").hidden = !isPhysics;
  el("go2-map-control").hidden = !isPhysics;
  el("go2-relocalize").hidden = !isPhysics;
  el("go2-lidar-feed").hidden = !isPhysics;
  el("go2-lidar-feed").disabled = !connected;
  el("go2-lidar-feed").textContent = state?.lidar_enabled === false ? "Restore simulated lidar" : "Occlude simulated lidar";
  el("go2-reset").hidden = !isPhysics;
  el("go2-relocalize").disabled = !connected || !!state?.active;
  el("go2-reset").disabled = !connected;
  if (isPhysics && availableActions.length === 0) {
    availableActions = state.actions;
    el("go2-motion").replaceChildren(...availableActions.map(item => new Option(item.label, item.name)));
  }
  el("go2-add-goal").disabled = !selected || draft.length >= 20;
  el("go2-add-motion").disabled = !availableActions.length || draft.length >= 20;
  el("go2-play").disabled = !connected || !availableActions.length || state?.stale || state?.physics?.fallen;
  el("go2-run").disabled = !connected || !draft.length || state?.stale || state?.physics?.fallen;
  el("go2-clear").disabled = !draft.length;
  const maneuver = state?.physics?.maneuver;
  const detail = maneuver?.name === state?.active?.name ? maneuver?.detail : "";
  el("go2-active").textContent = state?.active
    ? [labelStep(state.active), detail, `${state.queue.length} pending`].filter(Boolean).join(" · ") : "";
  draw();
}

function labelStep(step) {
  return step.kind === "goal" ? `Go to ${step.x.toFixed(2)}, ${step.y.toFixed(2)} m`
    : availableActions.find(item => item.name === step.name)?.label || step.name;
}

function updateDraft() {
  el("go2-steps").replaceChildren(...draft.map((step, index) => {
    const item = document.createElement("li");
    const remove = document.createElement("button");
    remove.textContent = "Remove";
    remove.setAttribute("aria-label", `Remove step ${index + 1}`);
    remove.onclick = () => { draft.splice(index, 1); updateDraft(); };
    item.append(labelStep(step), remove);
    return item;
  }));
  render();
}
function request(action, fields = {}) {
  return new Promise((resolve, reject) => {
    if (socket?.readyState !== WebSocket.OPEN) { reject(new Error("Controller disconnected.")); return; }
    const id = ++sequence;
    const timeout = setTimeout(() => { replies.delete(id); reject(new Error("The simulation server did not respond.")); }, 1500);
    replies.set(id, message => {
      clearTimeout(timeout);
      if (message.ok) {
        if (message.state) state = message.state;
        resolve(message);
      }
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
el("go2-add-goal").onclick = () => {
  draft.push({ kind: "goal", x: selected[0], y: selected[1] });
  updateDraft();
};
el("go2-add-motion").onclick = () => {
  draft.push({ kind: "action", name: el("go2-motion").value });
  updateDraft();
};
el("go2-play").onclick = () => action("go2_action", { name: el("go2-motion").value });
el("go2-run").onclick = () => action("go2_plan", { steps: draft });
el("go2-clear").onclick = () => { draft.length = 0; updateDraft(); };
el("go2-relocalize").onclick = () => action("go2_relocalize");
el("go2-lidar-feed").onclick = () => action("go2_lidar_feed", { enabled: !state.lidar_enabled });
el("go2-reset").onclick = () => action("go2_reset");
el("go2-show-map").onchange = draw;
pause.onclick = async () => {
  const enabled = posePaused;
  await action("go2_pose_feed", { enabled });
  if (!errorMessage) posePaused = !enabled;
  pause.textContent = posePaused ? "Resume pose feed" : "Pause pose feed";
};
connection.onclick = () => socket?.readyState === WebSocket.OPEN ? socket.close() : connect();
el("go2-input").onsubmit = event => {
  event.preventDefault();
  const text = el("go2-text").value.trim().toLowerCase();
  if (text === "go home") {
    select(home);
    void action("go2_goal", { home: true });
  } else if (text === "cancel" || text === "stop") {
    void action("go2_cancel");
  } else if (availableActions.some(item => item.name === text.replaceAll(" ", "_")) || (text === "hello" && availableActions.length)) {
    void action("go2_action", { name: text });
  } else {
    errorMessage = availableActions.length
      ? 'Try “go home”, “wave”, “heart”, or “stop”.' : 'Enter “go home” or pick a point on the map.';
    render();
  }
};

let polling = false;
let mapPolledAt = 0;
setInterval(async () => {
  if (socket?.readyState !== WebSocket.OPEN || polling) return;
  polling = true;
  try {
    await request("go2_state");
    if (state?.backend === "physics" && el("go2-show-map").checked && performance.now() - mapPolledAt > 900) {
      mapPolledAt = performance.now();
      const { map } = await request("go2_map", { revision: mapRevision });
      if (map.reset) mapped.clear();
      mapRevision = map.revision;
      cellSize = map.size;
      for (const cell of map.cells) mapped.set(`${cell[0]},${cell[1]}`, cell);
    }
  } catch (error) { errorMessage = error.message; }
  finally { polling = false; render(); }
}, 100);
connect();
