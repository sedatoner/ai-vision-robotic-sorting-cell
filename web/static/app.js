// Sorting cell web panel - plain JavaScript, no framework.
// Receives the view model (web/panel_state.py) over a WebSocket and draws it.
// Buttons POST to /api/command; the bridge turns them into PLC pulses.
"use strict";

const $ = (id) => document.getElementById(id);
const SVG_NS = "http://www.w3.org/2000/svg";
const dash = (v, unit = "") => (v === null || v === undefined ? "—" : `${v}${unit}`);

let lastInspectionKey = null;
let estopPressed = false;
let plan = null;            // SVG elements that change: fields + points group

// ---------------------------------------------------------------- commands
async function sendCommand(body) {
  try {
    const res = await fetch("/api/command", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    if (!res.ok) console.warn("command rejected", await res.text());
  } catch (err) {
    console.warn("command failed", err);
  }
}

document.querySelectorAll("[data-button]").forEach((btn) =>
  btn.addEventListener("click", () => sendCommand({ button: btn.dataset.button })));
$("btn-estop").addEventListener("click", () => sendCommand({ estop: !estopPressed }));

// --------------------------------------------------------------- plan view
function svg(tag, attrs, parent) {
  const el = document.createElementNS(SVG_NS, tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
  parent.appendChild(el);
  return el;
}

// World (x right, y up) -> SVG (y down): draw everything with y negated.
function rect(parent, [x0, x1, y0, y1], cls) {
  return svg("rect", { x: x0, y: -y1, width: x1 - x0, height: y1 - y0, class: cls }, parent);
}

async function buildPlan() {
  const lay = await (await fetch("/api/layout")).json();
  const root = $("plan");
  const [wx0, wx1, wy0, wy1] = lay.warning_field;
  const pad = 0.25;
  const x0 = Math.min(wx0, -lay.belt.length / 2) - pad;
  const x1 = Math.max(wx1, lay.belt.length / 2) + pad;
  const yTop = wy1 + pad;
  const yBottom = lay.reject_bin_xy[1] - 0.4;
  root.setAttribute("viewBox", `${x0} ${-yTop} ${x1 - x0} ${yTop - yBottom}`);

  const hb = lay.belt.width / 2;
  rect(root, [-lay.belt.length / 2, lay.belt.length / 2, -hb, hb], "belt");
  const [bx, by] = lay.reject_bin_xy;
  rect(root, [bx - 0.2, bx + 0.2, by - 0.2, by + 0.2], "bin");
  svg("circle", { cx: lay.robot_xy[0], cy: -lay.robot_xy[1], r: 0.08, class: "robot" }, root);
  svg("text", { x: lay.robot_xy[0] + 0.12, y: -lay.robot_xy[1] + 0.03 }, root).textContent = "UR5e";
  svg("text", { x: bx + 0.24, y: -by + 0.03 }, root).textContent = "reject bin";
  svg("text", { x: lay.camera_x - 0.1, y: 0.03 }, root).textContent = "camera";
  svg("text", { x: -lay.belt.length / 2 + 0.05, y: 0.03 }, root).textContent = "conveyor →";

  plan = {
    warn: rect(root, lay.warning_field, "field warn"),
    prot: rect(root, lay.protective_field, "field prot"),
    points: svg("g", {}, root),
  };
  const [sx, sy] = lay.scanner_xy;
  rect(root, [sx - 0.05, sx + 0.05, sy - 0.05, sy + 0.05], "scanner");
  svg("text", { x: sx + 0.08, y: -sy + 0.03 }, root).textContent = "LiDAR";
}

function drawLidar(lidar) {
  if (!plan) return;
  plan.warn.classList.toggle("occupied", !!lidar && !lidar.warn_free);
  plan.prot.classList.toggle("occupied", !!lidar && !lidar.prot_free);
  plan.points.replaceChildren();
  for (const [x, y] of (lidar && lidar.points) || []) {
    svg("circle", { cx: x, cy: -y, r: 0.018, class: "pt" }, plan.points);
  }
}

// ------------------------------------------------------------------ render
function setBadge(el, level) {
  el.classList.remove("good", "warn", "alarm");
  if (level) el.classList.add(level);
}

function setText(id, text, level) {
  const el = $(id);
  el.textContent = text;
  el.classList.remove("warn", "alarm");
  if (level) el.classList.add(level);
}

function render(v) {
  const p = v.plc;   // null when the PLC data is not Good -> everything shows "—"

  // header
  $("quality").textContent = v.quality;
  setBadge($("quality-badge"), v.quality === "Good" ? "good" : v.quality === "Stale" ? "warn" : "alarm");
  $("state").textContent = p ? p.state : "—";
  const st = p ? p.state : null;
  setBadge($("state-badge"), st === "Running" ? "good" : st === "Paused" || st === "Idle" ? null
    : st ? "alarm" : null);

  const banner = $("link-banner");
  if (!v.bridge_alive) banner.textContent = "No data from the bridge - is run_cell.py running? Values are hidden, not frozen.";
  else if (v.quality !== "Good") banner.textContent = `PLC data ${v.quality} - values are hidden until the PLC connection is good again.`;
  banner.classList.toggle("hidden", v.quality === "Good");

  const linkOk = v.bridge_alive;
  $("btn-start").disabled = !linkOk || !p || !p.ready_to_start;
  $("btn-start").classList.toggle("ready", !!(p && p.ready_to_start));
  $("btn-stop").disabled = !linkOk;
  $("btn-reset").disabled = !linkOk;
  estopPressed = !!v.estop_pressed;
  $("btn-estop").classList.toggle("pressed", estopPressed);
  $("btn-estop").textContent = estopPressed ? "E-STOP ON" : "E-STOP";

  // cameras
  $("live-overlay").classList.toggle("hidden", v.camera_live);
  const insp = v.inspection;
  if (insp && linkOk) {
    const key = `${insp.part}-${insp.frame_seq}`;
    if (key !== lastInspectionKey) {
      lastInspectionKey = key;
      $("inspection").src = `/inspection.jpg?k=${key}`;
    }
    $("insp-overlay").classList.add("hidden");
    $("insp-part").textContent = `part #${insp.part}`;
    const lbl = $("insp-label");
    lbl.textContent = insp.label;
    lbl.className = "pill " + (insp.label === "ok" ? "ok" : insp.label === "none" ? "" : "nok");
    $("insp-conf").textContent = insp.conf !== null ? insp.conf.toFixed(2) : "—";
    $("insp-ms").textContent = dash(insp.inference_ms);
  } else {
    // No current data: hide the old result instead of leaving it on screen.
    lastInspectionKey = null;
    $("insp-overlay").classList.remove("hidden");
    $("insp-part").textContent = "";
    $("insp-label").textContent = "—";
    $("insp-label").className = "pill";
    $("insp-conf").textContent = "—";
    $("insp-ms").textContent = "—";
  }

  // production
  $("ok-count").textContent = dash(p && p.ok_count);
  $("nok-count").textContent = dash(p && p.nok_count);
  $("pick-count").textContent = dash(p && p.pick_count);
  $("missing").textContent = dash(p && p.missing_results);
  const s = v.stats;
  if (s && linkOk) {
    const sorted = (s.ok_passed || 0) + (s.nok_rejected || 0) + (s.ok_rejected || 0)
      + (s.nok_passed || 0) + (s.lost || 0);
    const correct = (s.ok_passed || 0) + (s.nok_rejected || 0);
    $("accuracy").textContent = sorted
      ? `Ground truth (simulation): ${correct}/${sorted} sorted correctly (${(100 * correct / sorted).toFixed(1)} %)`
      : "Ground truth (simulation): no part sorted yet";
  } else {
    $("accuracy").textContent = "Ground truth (simulation): —";
  }

  // line status
  setText("conveyor", p ? (p.conveyor_run ? `running ${p.conveyor_speed.toFixed(0)} %` : "stopped") : "—");
  const r = v.robot;
  setText("robot", r ? (r.error ? `ERROR: ${r.error_text}` : r.step) : "—", r && r.error ? "alarm" : null);
  setText("speed-factor", p ? `${(p.speed_factor * 100).toFixed(0)} %` : "—",
    p && p.speed_factor < 1 ? (p.speed_factor === 0 ? "alarm" : "warn") : null);
  setText("zone", p ? (p.protective_stop ? `${p.zone} (protective stop latched)` : p.zone) : "—",
    p && (p.zone === "danger" || p.zone === "fault" || p.protective_stop) ? "alarm"
      : p && p.zone === "warning" ? "warn" : null);
  setText("estop", v.bridge_alive ? (estopPressed ? "PRESSED" : "released") : "—",
    estopPressed ? "alarm" : null);

  // alarms
  const list = $("alarms");
  list.replaceChildren();
  if (!p) {
    list.innerHTML = '<li class="muted">—</li>';
    $("alarm-count").textContent = "";
  } else if (!p.alarms.length) {
    list.innerHTML = '<li class="muted">No active alarms</li>';
    $("alarm-count").textContent = "";
  } else {
    $("alarm-count").textContent = `(${p.alarms.length}, ${p.unacked_alarms} unacknowledged)`;
    for (const a of p.alarms) {
      const li = document.createElement("li");
      li.className = `alarm p${a.priority}` + (a.acked ? " acked" : "");
      li.innerHTML = `<b>#${a.code} ${a.name}</b> <span class="muted">P${a.priority}`
        + `${a.acked ? " · acknowledged" : ""}${a.cause_present ? " · cause present" : ""}</span>`
        + `<span class="remedy">${a.remedy}</span>`;
      list.appendChild(li);
    }
  }

  drawLidar(linkOk ? v.lidar : null);
}

// --------------------------------------------------------------- websocket
function connect() {
  const ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onmessage = (event) => render(JSON.parse(event.data));
  ws.onclose = () => {
    render({ quality: "Bad", bridge_alive: false, camera_live: false, plc: null });
    $("link-banner").textContent = "Panel server not reachable - reconnecting…";
    setTimeout(connect, 1000);
  };
}

buildPlan().catch((err) => console.warn("layout failed", err));
connect();
