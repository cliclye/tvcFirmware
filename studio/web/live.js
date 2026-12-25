"use strict";
/* Live: the ground link (USB serial, or DroneBridge Wi-Fi over UDP / TCP). Dashboard: mission
 * clock with the parachute and apogee countdowns, readouts, 3D attitude, events and 30 s plots on
 * one screen. Pad tools: board status, config check, log download and the TVC gimbal test.
 * The link runs in Studio's server (studio/groundlink.py: reader thread, recorder, link stats);
 * this page only polls it. Uses el, api, action, notice, confirmModal, lineChart, pal, cfg,
 * vehicle, rocketModel, appState, saveState, liveStatus, renderLive, showLivePorts, showTab,
 * showLog (launch.js) and rocketMesh, qrot and the vector helpers (sim3d.js). */

const LT = {kind: "udp", timer: null, next: null, hist: [], lastMs: null, raf: null, lastDraw: 0,
            evKey: "", padKey: "", yaw: -0.9, pitch: 0.3, drag: null, boardCfg: null, cfgTried: false,
            countEnd: null, countTimer: null, maxAlt: null, apogeeAlt: null,
            defaults: {host: "192.168.2.1", udp_port: 14550, tcp_port: 5760}};
const LT_WINDOW_S = 30, LT_POLL_MS = 100, LT_DRAW_MS = 50;      /* plots at 20 fps at most */
const BATT_WARN_V = 7.0, LT_STALE_S = 1.0;
const LT_KIND_NAMES = {ble: "Bluetooth", serial: "USB serial", udp: "Wi-Fi · UDP", tcp: "Wi-Fi · TCP"};
const LT_HELP = {
  udp: "Single-board setup: the XIAO in the rocket runs DroneBridge as a Wi-Fi access point and this Mac joins its Wi-Fi. Bridge 192.168.2.1, port 14550 (Defaults fills them in).",
  tcp: "Same single-board Wi-Fi access point, over TCP: bridge 192.168.2.1, port 5760.",
  ble: "Bluetooth LE to the DroneBridge (BLE mode). Short range, and needs the Studio app. Connects by itself: after one Connect, Studio keeps looking and links up whenever the flight computer is powered on (Disconnect turns that off).",
  serial: "A 3.3 V USB-UART on TX2/RX2 (115200 baud), or an ESP-NOW ground unit plugged in by USB if you add one later."};

/* ---- settings (kept in Studio's state file: the Mac app's web view forgets local storage) ---- */
function ltSettings() { return (appState.ui && appState.ui.live) || {}; }
async function ltSave(update) {
  try { await saveState({ui: {live: {...ltSettings(), ...update}}}); } catch (error) { /* settings are a convenience */ }
}

/* ---- connection ---- */
function ltShowKind(kind) {
  LT.kind = kind;
  document.querySelectorAll("#link-kind button").forEach(b => b.classList.toggle("selected", b.dataset.kind === kind));
  $("link-serial").hidden = kind !== "serial";
  $("link-net").hidden = kind === "serial" || kind === "ble";
  $("link-ble").hidden = kind !== "ble";
  $("link-listen-wrap").hidden = kind !== "udp";
  if (kind !== "serial") {
    const saved = ltSettings()[kind] || {};
    $("link-host").value = saved.host || LT.defaults.host;
    $("link-port").value = saved.port || (kind === "udp" ? LT.defaults.udp_port : LT.defaults.tcp_port);
    $("link-listen").value = saved.listen_port || LT.defaults.udp_port;
  }
  if (!liveStatus || !liveStatus.connected) $("live-state").textContent = LT_HELP[kind];
  ltRenderConnect(liveStatus || {connected: false});
}
document.querySelectorAll("#link-kind button").forEach(b => b.onclick = () => { ltShowKind(b.dataset.kind); ltSave({kind: b.dataset.kind}); });
action("link-defaults", () => {
  $("link-host").value = LT.defaults.host;
  $("link-port").value = LT.kind === "udp" ? LT.defaults.udp_port : LT.defaults.tcp_port;
  $("link-listen").value = LT.defaults.udp_port;
});
action("live-refresh", async () => showLivePorts((await api("monitor/status", {since: Number.MAX_SAFE_INTEGER})).ports));
action("live-connect", async () => {
  const body = {kind: LT.kind};
  if (LT.kind === "ble") {
    /* nothing to fill in: the relay in the Studio app finds the DroneBridge */
  } else if (LT.kind === "serial") {
    body.port = $("live-port").value;
    if (!body.port) throw new Error("Plug in the USB-UART adapter (or the DroneBridge ground unit) and press Refresh.");
  } else {
    body.host = $("link-host").value.trim();
    body.port = parseInt($("link-port").value, 10);
    if (LT.kind === "udp") body.listen_port = parseInt($("link-listen").value, 10);
    if (!body.host) throw new Error("Enter the bridge's address (DroneBridge: 192.168.2.1).");
  }
  ltSave({kind: LT.kind, ...(LT.kind === "ble" ? {auto: true} : {}), ...(LT.kind === "serial" || LT.kind === "ble" ? {} : {[LT.kind]: {host: body.host, port: body.port, listen_port: body.listen_port}})});
  ltReset();
  liveStatus = await api("monitor/connect", body);
  ltIngest(liveStatus); ltRender(); ltPoll();
});
action("live-disconnect", async () => {
  clearTimeout(LT.timer);
  if (LT.kind === "ble") ltSave({auto: false});      /* a manual Disconnect stays disconnected, also after a restart */
  LT.wasLive = false;
  liveStatus = await api("monitor/disconnect", {});
  ltRender();
});

/* ---- views: one-screen dashboard, or the pad tools ---- */
function ltShowView(view) {
  document.querySelectorAll("#live-view button").forEach(b => b.classList.toggle("selected", b.dataset.view === view));
  $("live-dash").hidden = view !== "dash"; $("live-pad").hidden = view !== "pad";
  $("live").classList.toggle("dash-mode", view === "dash");
  ltRequestDraw();
}
document.querySelectorAll("#live-view button").forEach(b => b.onclick = () => { ltShowView(b.dataset.view); ltSave({view: b.dataset.view}); });

/* ---- how to connect ---- */
const LT_STEPS = {
  udp: ["In the rocket: XIAO ESP32-C3 wired 5V → 5V, GND → GND, board TX2 → XIAO D2 (GPIO4), board RX2 → XIAO D3 (GPIO5).",
    "DroneBridge on the XIAO: mode Wi-Fi Access Point, UART 115200, TX pin 5, RX pin 4, flow control off, protocol Transparent. No ground unit.",
    "Power the rocket, then join its Wi-Fi on this Mac (DroneBridge's network; password dronebridge unless you changed it). While joined, the Mac has no internet over Wi-Fi.",
    "Pick Wi-Fi UDP: bridge 192.168.2.1, port 14550, listen 14550 (Defaults fills them in), then Connect. Studio pings the bridge every second so it knows where to send."],
  tcp: ["Same single-board setup as UDP: the XIAO is a Wi-Fi access point and this Mac joins it.",
    "Pick Wi-Fi TCP: bridge 192.168.2.1, port 5760, then Connect."],
  ble: ["DroneBridge mode Bluetooth LE instead of Wi-Fi (same wiring and UART settings).",
    "Turn Bluetooth on; the first time, macOS asks to let EasyTVC Studio use it: allow it.",
    "Pick Bluetooth and Connect: Studio finds the DroneBridge by itself. Range is short (tens of metres)."],
  serial: ["A 3.3 V USB-UART on the board: its RX → TX2, its TX → RX2, GND → GND. Or, later, an ESP-NOW ground unit (DroneBridge ESP-NOW LR GND, with the rocket's XIAO set to ESP-NOW LR AIR) plugged in by USB.",
    "Pick USB, choose the port (↻ looks again) and press Connect."]};
function ltHowTo(kind) {
  return [el("ol", {}, ...LT_STEPS[kind].map(t => el("li", {text: t}))),
    el("p", {class: "help", text: "Connected means Studio is receiving: the pill turns green and frames/s counts up. STALE means nothing for over 1 s (out of range, or the board is off). Studio records every frame; losing the link has no effect on the rocket."})];
}
action("link-help", () => confirmModal(`How to connect · ${LT_KIND_NAMES[LT.kind]}`, ltHowTo(LT.kind), "OK"));
function ltRenderConnect(s) {
  const box = $("dash-connect");
  box.hidden = !!s.connected;
  if (s.connected || box.dataset.kind === LT.kind) return;
  box.dataset.kind = LT.kind;
  box.replaceChildren(el("div", {class: "connect-card"}, el("span", {class: "eyebrow", text: "NOT CONNECTED"}),
    el("h2", {text: `Connect over ${LT_KIND_NAMES[LT.kind]}`}), ...ltHowTo(LT.kind),
    el("p", {class: "help", text: "Change the link type in the bar above. The dashboard fills in as soon as frames arrive."})));
}

/* ---- polling: the server keeps the history; we ask only for what's new ---- */
async function ltPoll() {
  clearTimeout(LT.timer);
  try {
    const s = await api("monitor/status", LT.next == null ? {} : {since: LT.next});
    liveStatus = s; ltIngest(s); ltRender(); ltAnnounce(s);
  } catch (error) { notice(error.message); reportIssue("studio:poll", "error", "Studio", `Can't read the link from Studio's server: ${error.message}`);
    if (liveStatus) {
      liveStatus = {...liveStatus, connected: false, idle: false};
      ltRenderArm(liveStatus);
      updateGo();
    }
    LT.timer = setTimeout(ltPoll, 1000); return; }
  /* a hidden page polls slowly, just enough to keep the sidebar badge current */
  if (liveStatus.connected) LT.timer = setTimeout(ltPoll, $("live").hidden ? 1000 : LT_POLL_MS);
}
window.liveShown = () => { ltPoll(); };
/* Bluetooth connects by itself: say so when the flight computer shows up or goes away */
function ltAnnounce(s) {
  if (!s.connected || s.transport !== "ble") { LT.wasLive = false; return; }
  const L = s.link || {}, live = !!L.frames && L.age_s != null && L.age_s < 3;   /* 3 s: a short gap is not "lost" */
  if (live && !LT.wasLive) notice("Flight computer connected over Bluetooth.");
  else if (!live && LT.wasLive) notice("Bluetooth link lost. Studio keeps looking and reconnects by itself.");
  LT.wasLive = live;
}

function ltReset() {
  LT.hist = []; LT.next = null; LT.lastMs = null; LT.evKey = LT.padKey = "";
  BS.board = null;
  LT.boardCfg = null; LT.cfgTried = false; LT.maxAlt = LT.apogeeAlt = null;
}
function ltIngest(s) {
  if (s.history_next != null) {
    if (LT.next != null && s.history_next < LT.next) LT.hist = [];   /* a new connection */
    LT.next = s.history_next;
  }
  for (const h of s.history || []) {
    if (LT.lastMs != null && h.ms < LT.lastMs - 1000) {   /* the board rebooted */
      LT.boardCfg = null; LT.cfgTried = false; BS.board = null;
      LT.hist = []; LT.maxAlt = LT.apogeeAlt = null;
      reportIssue("board:reboot", "warn", "Board", `The board restarted (its clock went from ${(LT.lastMs / 1000).toFixed(1)} s back to ${(h.ms / 1000).toFixed(1)} s). Power glitch, brown-out or a reset.`);
    }
    LT.lastMs = h.ms; LT.hist.push(h);
    if (h.since_launch_s != null && !(LT.endedLaunch != null && Math.abs(h.ms - h.since_launch_s * 1000 - LT.endedLaunch) < 1000))
      LT.maxAlt = Math.max(LT.maxAlt ?? h.alt_m, h.alt_m);
  }
  if (LT.lastMs == null) return;
  const cut = LT.lastMs - LT_WINDOW_S * 1000;
  let i = 0; while (i < LT.hist.length && LT.hist[i].ms < cut) i++;
  if (i) LT.hist.splice(0, i);
}

/* ---- DOM, once per poll ---- */
function ltRender() {
  const s = liveStatus; if (!s) return;
  if (cfg) updateGo();
  renderLive();                       /* status tiles, bubble, nose axis, sensor test (launch.js) */
  ltRenderLink(s); ltRenderMode(s); ltRenderConnect(s); ltRenderReadouts(s); ltRenderClock(s); ltRenderEvents(s); ltRenderPad(s); ltRenderArm(s);
  ltCheckIssues(s);
  ltRequestDraw();
  /* once per connection, on the pad: read the board's compiled-in recovery plan for the countdown */
  if (s.connected && s.idle && !LT.cfgTried) {
    LT.cfgTried = true;
    api("monitor/config", {}).then(r => { LT.boardCfg = r.board; }).catch(() => { LT.cfgTried = false; });
  }
}
/* ---- arming from Studio (flight image, on the pad). ARM: the board still waits for the rocket to stand
 * upright and still for 3 s; override skips that. TVC only starts when the board detects the launch.
 * DISARM works while IDLE or ARMED; after launch the board ignores everything from the ground. ---- */
function ltArmView(s) {
  const t = s.latest.tlm, y = s.latest.sys, fresh = s.connected && s.age.tlm != null && s.age.tlm < 2.5;
  const state = t ? t.state : y ? y.state : null, f = t ? t.flags : {};
  const errors = y?.errors || {};
  const block = errors.no_recovery ? "No available parachute output" :
    errors.no_trim ? "No valid servo calibration on the SD card" :
    f.servo_test ? "Gimbal test or trim preview is active" :
    !f.preflight_ok ? "Waiting for board preflight confirmation" : "";
  return {fresh, state, block, req: !!f.arm_req, ovr: !!f.arm_ovr, armed: state === "ARMED",
          launched: !!state && !["IDLE", "ARMED"].includes(state), flightImage: !y || y.image === "flight"};
}
function ltRenderArm(s) {
  const v = ltArmView(s), box = $("arm-box"), slide = $("arm-slide");
  let title = "—", sub = "connect to the board", tone = "";
  if (v.launched) { title = "IN FLIGHT"; sub = "the ground can't change anything now"; tone = "armed"; }
  else if (!v.fresh) { title = v.req || v.armed ? "ARMED?" : "—"; sub = s.connected ? "no fresh telemetry" : "connect to the board"; }
  else if (v.armed) { title = v.ovr ? "ARMED · OVERRIDE" : "ARMED"; sub = v.ovr ? "checks skipped · TVC starts at liftoff" : "hands off · TVC starts at liftoff"; tone = "armed"; }
  else if (v.req) { title = "ARMING…"; sub = v.ovr ? "arming now (override)" : "stand it upright and still for 3 s"; tone = "pending"; }
  else if (!v.flightImage) { title = "SAFE"; sub = "arming only in Flight mode (power cycle the board)"; tone = "safe"; }
  else if (v.block) { title = "BLOCKED"; sub = v.block; }
  else { title = "SAFE"; sub = "slide to arm when the rocket is on the pad"; tone = "safe"; }
  $("arm-state").textContent = title; $("arm-sub").textContent = sub;
  box.className = `clock-arm ${tone}`;
  const canArm = v.fresh && v.state === "IDLE" && s.idle && !v.req && !v.block && v.flightImage && !LT.armBusy;
  slide.disabled = !canArm;
  $("arm-slide-wrap").hidden = v.req || v.armed || v.launched;
  $("arm-slide-wrap").classList.toggle("override", $("arm-override").checked);
  $("arm-slide-label").textContent = $("arm-override").checked ? "Slide to arm · OVERRIDE ›" : "Slide to arm ›";
  $("arm-disarm").hidden = !(v.req || v.armed) || v.launched;
  $("arm-override").disabled = !canArm;
  $("arm-override").closest("label").hidden = v.req || v.armed || v.launched;
}
async function ltArm() {
  const override = $("arm-override").checked;
  if (override && !await confirmModal("Arm with override?", [
      el("p", {text: "The board arms immediately, even if the rocket is leaning or moving, and it won't disarm if the rocket tips over."}),
      el("p", {text: "The gyro bias is NOT re-measured on the pad: the board keeps its power-up calibration, so if it was switched on while being handled the attitude can start off wrong."}),
      el("p", {class: "help", text: "TVC still only starts when the board detects the launch. DISARM stays available until liftoff."})], "Arm (override)")) return;
  LT.armBusy = true;
  try {
    await api("monitor/arm", {override});
    notice(override ? "Armed with override. TVC starts at liftoff. DISARM until then." : "Arm sent: stand the rocket upright and still for 3 s. DISARM to cancel.");
  } catch (error) {
    const m = error.message.replace(/^The board refused \w+: /, "");
    const why = {NOT_IDLE: "the board isn't idle on the pad", NOT_FLIGHT_MODE: "the board isn't in Flight mode (power cycle it)",
                 NOT_READY: "the board isn't ready to fly (IMU, config, SD card or recovery boot: see Issues)",
                 NO_RECOVERY: "no available parachute output",
                 NO_TRIM: "no valid servo calibration on the SD card",
                 SERVO_TEST: "a gimbal test or trim preview is active",
                 GYRO_CAL: "the gyro isn't calibrated, so override can't be used: arm normally (it re-calibrates on the pad)",
                 COMMAND: "this firmware has no arming from Studio: install the current flight image over USB-C"}[m];
    throw new Error(why ? `Not armed: ${why}.` : error.message);
  } finally { LT.armBusy = false; $("arm-override").checked = false; }
}
(() => {
  const slide = $("arm-slide");
  slide.addEventListener("input", () => { $("arm-slide-label").style.opacity = String(1 - slide.value / 120); });
  const release = async () => {
    const v = Number(slide.value);
    slide.value = 0; $("arm-slide-label").style.opacity = "";
    if (v < 95 || slide.disabled) return;
    try { await ltArm(); } catch (error) { notice(error.message); reportIssue("studio:arm", "error", "Studio", error.message); }
    if (liveStatus) ltRenderArm(liveStatus);
  };
  slide.addEventListener("change", release);
  $("arm-override").addEventListener("change", () => { if (liveStatus) ltRenderArm(liveStatus); });
})();
action("arm-disarm", async () => {
  await api("monitor/disarm", {});
  notice("Disarmed. The board is safe on the pad.");
});

/* ---- board mode: one firmware, switched from here while idle (Core/Inc/run_mode.h) ---- */
const MODE_NAMES = {flight: "Flight", bench: "Bench · follow tilt", center: "Servo centre", servotest: "Servo test"};
function ltRenderMode(s) {
  const y = s.connected && s.latest ? s.latest.sys : null, now = y && MODE_NAMES[y.image] ? y.image : null;
  const idle = s.connected && !!s.idle, other = y && !now ? y.image : null;      /* sensor test / pyro bench images */
  document.querySelectorAll("#mode-kind button").forEach(b => {
    const m = b.dataset.mode;
    b.classList.toggle("selected", m === now);
    /* flight is never a button you can press: only a power cycle goes back to it */
    b.disabled = !idle || !now || m === now || m === "flight" || LT.modeBusy;
  });
  $("mode-hint").textContent = !s.connected ? "Connect to switch modes."
    : !y ? "Waiting for the board…"
    : other ? `This board runs the ${other} image, which has no modes. Install the flight image once to get them.`
    : !idle ? "Locked: modes change only while the board is idle on the pad."
    : now === "flight" ? "Flight mode: it arms only after you slide to arm (then upright and still for 3 s). Pick a test mode for bench work."
    : "Test mode: it can't arm. To fly, power-cycle the board (it always starts in Flight).";
}
document.querySelectorAll("#mode-kind button").forEach(b => b.onclick = async () => {
  const mode = b.dataset.mode;
  if (liveStatus && liveStatus.latest.sys && liveStatus.latest.sys.image === "flight" &&
      !await confirmModal(`Switch to ${MODE_NAMES[mode]}?`, [el("p", {text:
        mode === "bench" ? "The gimbal will follow the board's tilt. Keep fingers clear of the mount."
        : mode === "center" ? "Both TVC servos move to their centre and hold there."
        : "The servos start moving through the test pattern (X, Y, circle, diagonals) and keep going until you pick another mode. Keep fingers clear of the mount."}),
        el("p", {class: "help", text: "The board can't arm in a test mode. The only way back to Flight is to power-cycle it."})], "Switch")) return;
  LT.modeBusy = true; ltRenderMode(liveStatus);
  try {
    const r = await api("monitor/mode", {mode});
    notice(`Board mode: ${MODE_NAMES[r.mode] || r.mode}.`);
  } catch (error) { notice(error.message); }
  finally { LT.modeBusy = false; if (liveStatus) ltRenderMode(liveStatus); }
});

const ltChip = (text, tone = "") => el("span", {class: `chip ${tone}`, text});
function ltRenderLink(s) {
  $("live-connect").disabled = s.connected; $("live-disconnect").disabled = !s.connected;
  document.querySelectorAll("#link-kind button, #link-net input, #link-defaults, #live-port, #live-refresh").forEach(e => e.disabled = s.connected);
  if (s.ports) showLivePorts(s.ports, s.transport === "serial" ? s.port : null);
  const L = s.link || {};
  $("link-title").textContent = !s.connected ? "Not connected" :
    !L.frames ? (s.ble && s.ble.state !== "connected" ? "Bluetooth · " + (BLE_TEXT[s.ble.state] || [s.ble.state])[0] : "Connected · waiting for the board") : L.stale ? "Link lost · STALE" : `Connected · ${L.per_s} frames/s`;
  $("link-pill").className = `link-pill ${!s.connected ? "off" : !L.frames ? "wait" : L.stale ? "bad" : "ok"}`;
  const chips = [];
  if (s.connected) {
    chips.push(ltChip(L.age_s == null ? "no packets yet" : L.stale ? `STALE · last ${L.age_s.toFixed(1)} s ago` : `last ${Math.round(L.age_s * 1000)} ms ago`,
      L.age_s == null ? "" : L.stale ? "bad" : "good"));
    chips.push(ltChip(`${L.per_s} frames/s`));
    chips.push(ltChip(`loss ${L.loss_pct.toFixed(1)} %`, L.loss_pct > 20 ? "bad" : L.loss_pct > 5 ? "warn" : ""));
    chips.push(ltChip(`${L.frames} received · ${L.lost} lost · ${L.bad} damaged`));
    if (L.rtt_ms != null) chips.push(ltChip(`ping ${Math.round(L.rtt_ms)} ms`));
    if (s.recording) chips.push(ltChip(`● REC ${s.recording.file} · ${s.recording.lines} lines`, "rec"));
  }
  $("link-chips").replaceChildren(...chips);
  ltRenderBle(s);
  $("live-state").textContent = s.connected
    ? `${LT_KIND_NAMES[s.transport] || s.transport} · ${s.port} · recording every frame (open it later in Flight logs). Losing the link has no effect on the rocket.`
    : LT_HELP[LT.kind];
}

const BLE_TEXT = {starting: ["Bluetooth starting…", ""], ready: ["Bluetooth ready", ""], scanning: ["Looking for the DroneBridge…", "warn"],
  connecting: ["Connecting…", "warn"], discovering: ["Connecting…", "warn"], connected: ["Bluetooth connected", "good"],
  idle: ["Bluetooth idle", ""], bluetooth_off: ["Bluetooth is off on this Mac", "bad"], unsupported: ["No Bluetooth LE on this Mac", "bad"],
  not_allowed: ["Allow Bluetooth: System Settings → Privacy & Security → Bluetooth", "bad"],
  wrong_device: ["Found a device that isn't a DroneBridge in BLE mode", "bad"],
  no_relay: ["Bluetooth needs the EasyTVC Studio app (not a browser)", "bad"]};
function ltRenderBle(s) {
  const chip = $("ble-state");
  if (LT.kind !== "ble") return;
  if (!s.connected || !s.ble) { chip.textContent = "Bluetooth"; chip.className = "chip"; return; }
  const [text, tone] = BLE_TEXT[s.ble.state] || [s.ble.state, ""];
  chip.textContent = s.ble.state === "connected" ? `${s.ble.name || "DroneBridge"}${s.ble.rssi != null ? ` · ${s.ble.rssi} dBm` : ""}` : text;
  chip.className = `chip ${s.ble.state === "connected" && s.ble.rssi != null && s.ble.rssi < -88 ? "warn" : tone}`;
  chip.title = s.ble.state === "connected" ? "Signal: about −60 dBm is strong, below −88 dBm the link starts dropping" : "";
}

const STATE_TONE = {ARMED: "warn", BOOST: "hot", COAST: "hot", APOGEE: "hot", DESCENT: "good", LANDED: "good", FAULT: "bad"};
function ltReadout(label, value, sub = "", tone = "") {
  return el("div", {class: `readout ${tone}`}, el("span", {text: label}), el("strong", {text: value}), el("small", {text: sub}));
}
function ltBatteryVolts(sys) { const r = ltSettings().batt_ratio; return r ? sys.batt_pin_v * r : null; }
/* 2S LiPo state of charge from pack voltage: a resting per-cell curve (under servo load it reads low) */
const LIPO_CELL_CURVE = [[3.30, 0], [3.50, 3], [3.68, 10], [3.74, 20], [3.77, 30], [3.80, 40], [3.83, 50],
                         [3.87, 60], [3.92, 70], [3.98, 80], [4.06, 90], [4.20, 100]];
function ltBatteryPercent(volts, cells = 2) {
  const c = volts / cells, k = LIPO_CELL_CURVE;
  if (c <= k[0][0]) return 0;
  if (c >= k[k.length - 1][0]) return 100;
  for (let i = 1; i < k.length; i++) if (c <= k[i][0]) {
    const [v0, p0] = k[i - 1], [v1, p1] = k[i];
    return Math.round(p0 + (p1 - p0) * (c - v0) / (v1 - v0));
  }
  return 100;
}
function ltRenderReadouts(s) {
  const t = s.latest.tlm, y = s.latest.sys, ageT = s.age.tlm;
  const stale = ageT == null || ageT > LT_STALE_S;
  $("tlm-age").textContent = ageT == null ? "no data" : stale ? `STALE ${ageT.toFixed(1)} s` : "live";
  $("tlm-age").className = `chip ${ageT == null ? "" : stale ? "bad" : "good"}`;
  const state = t ? t.state : y ? y.state : null;
  $("tlm-headline").textContent = !state ? (s.connected ? "Waiting for telemetry…" : "Not connected")
    : state === "ARMED" ? "ARMED · hands off" : state === "IDLE" ? "IDLE · on the pad" : state;
  const box = $("tlm-readouts"); box.classList.toggle("stale", stale);
  const dash = v => v == null ? "—" : v;
  const tilt = t ? Math.hypot(t.tilt_x, t.tilt_y) : null, limit = cfg ? cfg.MAX_TILT_DEG : 25;
  const g = t ? Math.hypot(...t.accel_g) : null, v = y ? ltBatteryVolts(y) : null;
  const armed = t ? t.flags.armed : y ? !!y.armed : false;
  const plan = ltRecoveryPlan();
  const pyro = !y ? "—" : y.continuity.map((c, i) => `P${i + 1}${c ? "●" : "○"}`).join(" ");
  const w = t ? t.gyro_dps : null, rate = w ? Math.hypot(...w) : null;
  box.replaceChildren(
    ltReadout("State", dash(state), armed ? "ARMED · hands off the rocket" : y ? `${MODE_NAMES[y.image] ? MODE_NAMES[y.image] + " mode" : y.image + " image"}${t && t.flags.tvc ? " · TVC on" : ""}` : "",
      armed ? "bad" : STATE_TONE[state] || ""),
    ltReadout("Altitude", t ? `${t.alt_m.toFixed(1)} m` : "—", LT.maxAlt != null ? `max ${LT.maxAlt.toFixed(1)} m` : "baro, above the pad"),
    ltReadout("Vertical speed", t ? `${t.vspeed >= 0 ? "+" : "−"}${Math.abs(t.vspeed).toFixed(1)} m/s` : "—"),
    ltReadout("Tilt", t ? `${tilt.toFixed(1)}°` : "—", t ? `X ${t.tilt_x.toFixed(1)}° · Y ${t.tilt_y.toFixed(1)}°` : "", tilt != null && tilt > limit ? "bad" : ""),
    ltReadout("Acceleration", t ? `${g.toFixed(2)} g` : "—", t ? (t.flags.accel_sat ? "SATURATED" : t.accel_g.map(a => a.toFixed(2)).join(" / ")) : "",
      t && t.flags.accel_sat ? "warn" : ""),
    ltReadout("Rotation", w ? `${rate.toFixed(0)}°/s` : "—", w ? w.map(a => a.toFixed(0)).join(" / ") + " °/s X/Y/Z" : "", t && t.flags.gyro_sat ? "warn" : ""),
    ltReadout("Barometer", t && t.pressure_pa ? `${(t.pressure_pa / 100).toFixed(1)} hPa` : "—", t && t.baro_temp_c != null ? `${t.baro_temp_c.toFixed(1)} °C` : t ? "no barometer data" : ""),
    !y ? ltReadout("Battery", "—") : v == null ? ltReadout("Battery", `${y.batt_pin_v.toFixed(2)} V`, "at the pin · set the divider to see %")
      : ltReadout("Battery", `${ltBatteryPercent(v)}%`, `${v.toFixed(2)} V${v < BATT_WARN_V ? ` · LOW, under ${BATT_WARN_V.toFixed(1)} V` : " · 2S LiPo"}`,
          v < BATT_WARN_V ? "bad" : ltBatteryPercent(v) < 30 ? "warn" : ""),
    ltReadout("Pyro", pyro, !plan.charge ? "continuity (raw)" : `charge on P${plan.charge} · ${plan.lock === "locked" ? "outputs locked" : plan.lock === "live" ? "LIVE" : "lock not read: treat as LIVE"}`,
      plan.charge && plan.lock !== "locked" ? "warn" : ""));
}

/* ---- mission clock: T− (a countdown on this Mac only), T+ from the board, parachute and apogee ---- */
function ltRecoveryPlan() {
  /* the board's compiled-in settings when read on the pad, else the saved Rocket setup */
  const c = LT.boardCfg && LT.boardCfg.PYRO_CHUTE_CHANNEL !== undefined ? LT.boardCfg : cfg, fromBoard = c === LT.boardCfg;
  /* the lock is a fact about the image on the board. With a board connected only its own word counts:
   * the file on this Mac may not be what is installed */
  const onBoard = boardPyro(), connected = !!(liveStatus && liveStatus.connected);
  const lock = onBoard === null ? (connected ? "unknown" : pyroCompiledIn ? "live" : "locked") : onBoard ? "live" : "locked";
  if (!c) return {servo: 0, charge: 0, backup_s: null, delay_s: 0, lock, fromBoard};
  const charge = c.PYRO_CHUTE_CHANNEL || 0, servo = c.CHUTE_CHANNEL || 0;
  return {servo, charge, backup_s: (charge && !servo ? (c.PYRO_BACKUP_MS || c.CHUTE_BACKUP_MS) : c.CHUTE_BACKUP_MS) / 1000,
          delay_s: (c.PYRO_CHUTE_DELAY_MS || 0) / 1000, alt_m: c.PYRO_DEPLOY_ALT_M || 0,
          lock, fromBoard};
}
const clockText = (sign, secs) => {
  const a = Math.abs(secs), m = Math.floor(a / 60), sec = a - m * 60;
  return `T${sign} ${String(m).padStart(2, "0")}:${sec.toFixed(1).padStart(4, "0")}`;
};
function ltSetClock(id, text, sub, tone) {
  $(id).textContent = text;
  if (sub != null) $(id).nextElementSibling.textContent = sub;
  $(id).parentElement.className = $(id).parentElement.className.replace(/ (go|soon|done|hold)$/, "") + (tone ? ` ${tone}` : "");
}
function ltRenderClock(s) {
  const t = s && s.latest.tlm, fresh = !!(t && s.age.tlm <= LT_STALE_S);
  /* "End flight" clears the clock on this Mac for the launch the board reported (a new launch,
   * or a reboot, shows again): the board itself is never told anything */
  const launchAt = t && t.since_launch_s != null ? t.ms - t.since_launch_s * 1000 : null;
  const launched = launchAt != null && !(LT.endedLaunch != null && Math.abs(launchAt - LT.endedLaunch) < 1000);
  $("clock-end").hidden = !launched;
  /* T−/T+ (with the link lost: the last time the board reported, greyed) */
  if (launched) {
    $("clock-label").textContent = fresh ? "MISSION CLOCK · FROM THE BOARD" : "MISSION CLOCK · LAST REPORT (LINK LOST)";
    ltSetClock("clock-time", clockText("+", t.since_launch_s), null, fresh ? "go" : "hold");
    if (LT.countEnd) ltStopCount();
  } else if (LT.countEnd) {
    const left = (LT.countEnd - performance.now()) / 1000;
    $("clock-label").textContent = left > 0 ? "COUNTDOWN · THIS MAC ONLY" : "COUNTDOWN DONE · WAITING FOR LAUNCH DETECT";
    ltSetClock("clock-time", left > 0 ? clockText("−", left) : clockText("+", -left), null, left > 0 && left <= 10 ? "soon" : "");
  } else {
    $("clock-label").textContent = "MISSION CLOCK";
    ltSetClock("clock-time", "T− --:--.-", null, "hold");
  }
  /* parachute */
  const plan = ltRecoveryPlan();
  const how = !plan.servo && !plan.charge ? "motor ejection (nothing from the board)"
    : [plan.servo ? `servo S${plan.servo}` : "", plan.charge ? `charge P${plan.charge}${{locked: " (locked)", live: "", unknown: " (lock not read)"}[plan.lock]}` : ""].filter(Boolean).join(" + ")
      + ` · ${plan.charge && plan.alt_m ? `${plan.alt_m.toFixed(0)} m on the way down` : "apogee"}${plan.charge && plan.delay_s ? ` + ${plan.delay_s.toFixed(1)} s` : ""}`
      + ` or T+${plan.backup_s != null ? plan.backup_s.toFixed(1) : "?"} s`;
  if (plan.charge && !plan.servo && plan.lock === "locked") ltSetClock("chute-eta", "NONE (locked)", "No available onboard parachute output", "soon");
  else if (!plan.servo && !plan.charge) ltSetClock("chute-eta", "—", how, "hold");
  else if (!launched || !t || t.deploy_eta_s == null) ltSetClock("chute-eta", plan.backup_s != null ? `≤ T+${plan.backup_s.toFixed(1)} s` : "—", how, "hold");
  else if (t.deploy_eta_s <= 0) ltSetClock("chute-eta", plan.charge && plan.lock === "locked" && !plan.servo ? "DUE · locked" : "SENT OUT", how, "done");
  else ltSetClock("chute-eta", `in ${t.deploy_eta_s.toFixed(1)} s`, how, t.deploy_eta_s < 2 ? "soon" : "go");
  /* apogee: from the board's own events, else predicted from the climb rate */
  const apogeeSeen = t && ["APOGEE", "DESCENT", "LANDED"].includes(t.state);
  if (apogeeSeen && LT.apogeeAlt == null) LT.apogeeAlt = LT.maxAlt;
  if (!launched) ltSetClock("apogee-eta", "—", "after launch", "hold");
  else if (apogeeSeen) ltSetClock("apogee-eta", LT.apogeeAlt != null ? `${LT.apogeeAlt.toFixed(1)} m` : "reached", "reached", "done");
  else if (t.vspeed > 0.5) {
    const tA = t.vspeed / 9.81, h = t.alt_m + t.vspeed * t.vspeed / (2 * 9.81);
    ltSetClock("apogee-eta", `in ~${tA.toFixed(1)} s`, `~${h.toFixed(0)} m (coasting estimate)`, "go");
  } else ltSetClock("apogee-eta", "now", "climb rate ~0", "soon");
}
function ltStopCount() {
  LT.countEnd = null; clearInterval(LT.countTimer);
  $("count-start").hidden = false; $("count-stop").hidden = true;
  ltRenderClock(liveStatus);
}
action("count-start", () => {
  const secs = parseInt($("count-from").value, 10);
  if (!(secs >= 3 && secs <= 600)) throw new Error("Countdown from 3 to 600 seconds.");
  LT.countEnd = performance.now() + secs * 1000;
  $("count-start").hidden = true; $("count-stop").hidden = false;
  clearInterval(LT.countTimer);
  LT.countTimer = setInterval(() => ltRenderClock(liveStatus), 100);   /* runs even with no link */
  ltRenderClock(liveStatus);
});
action("count-stop", ltStopCount);
action("clock-end", () => {
  const t = liveStatus && liveStatus.latest.tlm;
  if (t && t.since_launch_s != null) LT.endedLaunch = t.ms - t.since_launch_s * 1000;
  LT.maxAlt = LT.apogeeAlt = null;
  if (LT.countEnd) ltStopCount();
  ltRenderClock(liveStatus); ltRenderReadouts(liveStatus);
  notice("Flight ended on this Mac: mission clock reset. The rocket was not sent anything; the recording keeps running.");
});
action("batt-cal", async () => {
  const y = liveStatus && liveStatus.latest.sys;
  if (!y) throw new Error("Connect first: the battery reading comes in the 1 Hz SYS frame.");
  const input = el("input", {type: "number", step: "0.01", min: "1", max: "30", placeholder: "e.g. 8.12"});
  const ratio = ltSettings().batt_ratio;
  const ok = await confirmModal("Battery voltage divider", [
    el("p", {text: "The board reports the voltage at its battery-sense pin (PA4), after the board's divider. Measure the pack with a multimeter now and type it in: Studio works out the ratio and remembers it."}),
    el("p", {class: "help", text: `Pin now: ${y.batt_pin_v.toFixed(3)} V.${ratio ? ` Current ratio ×${ratio.toFixed(3)}.` : ""}`}),
    el("label", {class: "field"}, "Battery voltage (V)", input)], "Save");
  if (!ok) return;
  const measured = parseFloat(input.value), pin = liveStatus.latest.sys.batt_pin_v;
  if (!(measured > 1 && measured < 30)) throw new Error("Enter the measured battery voltage, 1–30 V.");
  if (!(pin > 0.05)) throw new Error("The sense pin reads about 0 V: is the battery plugged in?");
  await ltSave({batt_ratio: measured / pin});
  notice(`Battery divider saved: ×${(measured / pin).toFixed(3)}. Warning below ${BATT_WARN_V.toFixed(1)} V.`);
  ltRender();
});

function ltRenderEvents(s) {
  const events = (s.events || []).slice().reverse();
  const key = events.length ? `${events.length}:${events[0].ms}:${events[0].text}` : "none";
  if (key === LT.evKey) return;
  LT.evKey = key;
  LT.evSeen = LT.evSeen || new Set();
  for (const e of events) {
    const id = `${e.ms}:${e.text}`;
    if (LT.evSeen.has(id)) continue;
    LT.evSeen.add(id);
    if (/FAULT|LOST|MISSING|RECOVERY|FAIL|ERROR|FALSE_LAUNCH/.test(e.text)) reportIssue(`evt:${id}`, "error", "Board event", `${e.text.replace(/_/g, " ")} (board time ${(e.ms / 1000).toFixed(2)} s)`);
  }
  $("evt-count").textContent = String(events.length);
  $("tlm-events").replaceChildren(...(events.length ? events.map(e => el("li", {class: /FAULT|LOST|MISSING|RECOVERY|FALSE_LAUNCH/.test(e.text) ? "bad" : ""},
      el("time", {text: new Date(e.host * 1000).toLocaleTimeString()}), el("span", {class: "evt-board", text: `${(e.ms / 1000).toFixed(2)} s`}),
      el("strong", {text: e.text.replace(/_/g, " ")})))
    : [el("li", {}, el("span", {class: "help-inline", text: "No events yet."}))]));
}

/* ---- pad tools: requests only while the board reports IDLE (the board enforces it too) ---- */
function ltRenderPad(s) {
  const idle = s.connected && !!s.idle, dl = s.download, running = !!(dl && dl.running);
  $("pad-lock").textContent = !s.connected ? "not connected" : idle ? "IDLE · unlocked" : "locked · board not IDLE";
  $("pad-lock").className = `chip ${!s.connected ? "" : idle ? "good" : "bad"}`;
  for (const id of ["pad-status", "pad-config", "pad-download", "pad-beep", "bs-load-board", "bs-send", "bs-reset", "pt-start", "trim-board"])
    $(id).disabled = !idle || running;
  const pyro = boardPyro();                      /* true live, false locked, null: the board hasn't said yet */
  $("pt-eject").disabled = !idle || running || !pyro;
  $("pt-eject-note").textContent = !s.connected ? "" : pyro === null ? "Waiting for the board to report its pyro lock (Read config above)."
    : !pyro ? "Locked in this board's firmware: nothing would fire." : !idle ? "Only while idle." : "Outputs LIVE on this board.";
  const noTrim = s.latest.sys?.errors?.no_trim;
  $("bs-chip").textContent = !s.connected ? "not connected" : !idle ? "locked · not IDLE" : noTrim ? "calibration unavailable" :
    LT.boardCfg?.RADIO_SETTINGS ? "board uses radio settings" : "board uses installed settings";
  $("bs-chip").className = `chip ${idle ? (noTrim ? "bad" : LT.boardCfg?.RADIO_SETTINGS ? "warn" : "good") : ""}`;
  $("pt-chip").textContent = !s.connected ? "not connected" : !idle ? "locked · not IDLE" : pyro === null ? "pyro lock not read" : pyro ? "outputs LIVE" : "outputs locked";
  $("pt-chip").className = `chip ${idle ? (pyro === null ? "warn" : pyro ? "bad" : "good") : ""}`;
  ltRenderGimbal(s, idle && !running && !s.latest.sys?.errors?.no_trim && !s.latest.tlm?.flags?.recovery);
  const resumable = dl && !running && !dl.done && dl.bytes > 0;
  $("pad-resume").hidden = !resumable; $("pad-resume").disabled = !idle;
  $("pad-cancel").hidden = !running;
  $("pad-progress").hidden = !dl;
  if (!dl) return;
  const sys = s.latest.sys, total = sys && sys.session === dl.session && sys.records ? 512 + sys.records * 32 : null;
  const pct = dl.done ? 100 : total ? Math.min(99, 100 * dl.bytes / total) : 3;
  $("pad-bar").style.width = `${pct}%`;
  const kb = x => (x / 1024).toFixed(1);
  $("pad-progress-text").textContent = dl.done ? `Session ${dl.session}: ${kb(dl.bytes)} KB, every chunk CRC-checked, saved as ${dl.saved}.`
    : dl.error ? `Session ${dl.session}: stopped at ${kb(dl.bytes)} KB. ${dl.error}`
    : !running && dl.cancelled ? `Session ${dl.session}: cancelled at ${kb(dl.bytes)} KB. Resume carries on from there.`
    : `Session ${dl.session}: ${kb(dl.bytes)} KB${total ? ` of ~${kb(total)} KB` : ""} · ${dl.speed_kb_s.toFixed(1)} KB/s`;
  const key = dl.done ? dl.saved : "";
  if (key && key !== LT.padKey) {
    LT.padKey = key;
    $("pad-result").replaceChildren(el("div", {class: "actions"}, el("button", {text: "Open in Flight logs", onclick: async () => {
      try { showTab("logs"); showLog(await api("logs/open-saved", {name: dl.saved})); } catch (error) { notice(error.message); } }})));
  }
}
action("pad-status", async () => {
  const hello = (await api("monitor/request", {command: "HELLO"})).reply.split(",");
  const status = (await api("monitor/request", {command: "STATUS"})).reply.split(",").map(Number);
  const yes = v => v ? "OK" : "FAIL";
  LT.padKey = "";
  $("pad-result").replaceChildren(el("div", {class: "telemetry-grid pad-grid"},
    ...[["Firmware", `${hello[2] || "?"} image v${hello[3] || "?"}`], ["Build", hello[4] || "?"],
        ["State", ["IDLE", "ARMED", "BOOST", "COAST", "APOGEE", "DESCENT", "LANDED", "FAULT"][status[0]] || String(status[0])],
        ["Armed", status[1] ? "YES" : "no"], ["Recovery boot", status[2] ? "YES" : "no"], ["IMU", yes(status[3])],
        ["Barometer", yes(status[4])], ["SD card", yes(status[5])]]
      .map(([label, value]) => { const t = textNode("div", label); t.append(textNode("strong", value)); return t; })));
});
action("pad-config", async () => {
  const r = await api("monitor/config", {});
  LT.boardCfg = r.board; LT.cfgTried = true;
  const differ = r.rows.filter(x => !x.same);
  LT.padKey = "";
  const fmt = v => v == null ? "—" : typeof v === "number" ? String(Math.round(v * 1000) / 1000) : String(v);
  $("pad-result").replaceChildren(
    el("div", {class: `assessment ${differ.length ? "" : "good"}`, text: differ.length
      ? `${differ.length} of ${r.rows.length} settings on the board differ from your Rocket setup. Build and reinstall over USB-C to update the board.`
      : `All ${r.rows.length} settings on the board match your saved Rocket setup.`}),
    el("table", {class: "cfg-table"}, el("thead", {}, el("tr", {}, el("th", {text: "Setting"}), el("th", {text: "On the board"}), el("th", {text: "Rocket setup"}))),
      el("tbody", {}, ...r.rows.map(x => el("tr", {class: x.same ? "" : "differ"}, el("td", {text: x.name}), el("td", {text: fmt(x.board)}), el("td", {text: fmt(x.saved)}))))));
});
action("pad-download", async () => { LT.padKey = ""; $("pad-result").replaceChildren(); liveStatus.download = (await api("monitor/log/start", {})).download; ltRenderPad(liveStatus); });
action("pad-resume", async () => { liveStatus.download = (await api("monitor/log/start", {session: liveStatus.download.session})).download; ltRenderPad(liveStatus); });
action("pad-cancel", async () => { liveStatus.download = (await api("monitor/log/cancel", {})).download; ltRenderPad(liveStatus); });

/* ---- TVC gimbal test (IDLE only; the board refuses it otherwise and ends it on leaving IDLE) ---- */
const GIM = {held: null, timer: null, busy: false, misses: 0, trim: [0, 0], trimWant: null, trimSending: false, trimAt: 0};
function ltRenderGimbal(s, enabled) {
  document.querySelectorAll("#gim-a, #gim-b, #gim-sweep, #gim-center, [data-trim], #trim-reset, #trim-save")
    .forEach(e => e.disabled = !enabled);
  const t = s.latest.tlm, testing = t && t.flags.servo_test;
  /* the board dropped the trim (it restarted or left IDLE): its frames stopped flagging it well
   * after our last reply (a frame sent just before the reply doesn't count) */
  if (!testing && (GIM.trim[0] || GIM.trim[1]) && t && s.age.tlm < LT_STALE_S && performance.now() - GIM.trimAt > 1500) GIM.trim = [0, 0];
  $("gim-chip").textContent = !enabled ? "locked" : testing ? "test active" : "ready";
  $("gim-chip").className = `chip ${!enabled ? "" : testing ? "warn" : "good"}`;
  for (const [n, k] of [[0, "a"], [1, "b"]]) {
    $(`gim-${k}-out`).textContent = !t ? "—" : !t.pulse[n] ? "Output off" : `${t.pulse[n]} µs · ${(ltServoFraction(n, t.pulse[n]) * 100).toFixed(0)} %`;
    const trim = (GIM.trimWant || GIM.trim)[n];
    $(`trim-${k}`).textContent = `${trim > 0 ? "+" : ""}${trim} µs`;
  }
}
async function gimCommand(command, a = 0, b = 0) {
  const r = await api("monitor/gimbal", {command, a, b});
  GIM.trim = r.trim_us; GIM.trimAt = performance.now();
  if (liveStatus) ltRenderGimbal(liveStatus, true);
  return r;
}
/* hold-to-move: repeat the position while the slider is held, well inside the board's 1 s hold */
async function gimSend() {
  if (!GIM.held || GIM.busy) return;
  GIM.busy = true;
  try { await gimCommand("SERVO", parseInt($("gim-a").value, 10) * 10, parseInt($("gim-b").value, 10) * 10); GIM.misses = 0; }
  catch (error) {
    /* a lost reply on a lossy link: the next repeat follows in 200 ms. Give up on a refusal
     * (not IDLE any more, say) or when the link is clearly gone. */
    if (!/^No reply/.test(error.message) || ++GIM.misses >= 5) { notice(error.message); gimRelease(); }
  }
  finally { GIM.busy = false; }
}
function gimHold(id) { GIM.held = id; clearInterval(GIM.timer); GIM.timer = setInterval(gimSend, 200); gimSend(); }
function gimRelease() {
  if (!GIM.held) return;
  GIM.held = null; clearInterval(GIM.timer);
  $("gim-a").value = $("gim-b").value = 0;
  gimCommand("CENTER").catch(error => notice(error.message));
}
for (const id of ["gim-a", "gim-b"]) {
  const slider = $(id);
  slider.addEventListener("pointerdown", () => gimHold(id));
  slider.addEventListener("input", () => { if (!GIM.held) gimHold(id); gimSend(); });
  slider.addEventListener("pointerup", gimRelease);
  slider.addEventListener("pointercancel", gimRelease);
  slider.addEventListener("keyup", gimRelease);
  slider.addEventListener("blur", gimRelease);
}
action("gim-sweep", () => gimCommand("SWEEP"));
action("gim-center", () => gimCommand("CENTER"));
/* Quick clicks add up, and go to the board one request at a time, latest value last: requests
 * sent together can arrive out of order and leave the board on an older trim. */
async function trimFlush() {
  if (GIM.trimSending) return;
  GIM.trimSending = true;
  try {
    while (GIM.trimWant) {
      const want = GIM.trimWant;
      await gimCommand("TRIM", want[0], want[1]);
      if (GIM.trimWant === want) GIM.trimWant = null;
    }
  } catch (error) { notice(error.message); GIM.trimWant = null; if (liveStatus) ltRenderGimbal(liveStatus, true); }
  finally { GIM.trimSending = false; }
}
function trimTo(trim) { GIM.trimWant = trim; if (liveStatus) ltRenderGimbal(liveStatus, true); trimFlush(); }
document.querySelectorAll("[data-trim]").forEach(b => b.addEventListener("click", () => {
  const [n, step] = b.dataset.trim.split(",").map(Number), trim = [...(GIM.trimWant || GIM.trim)];
  trim[n] = Math.max(-100, Math.min(100, trim[n] + step));
  trimTo(trim);
}));
action("trim-reset", () => trimTo([0, 0]));
action("trim-save", async () => {
  if (GIM.trimWant || GIM.trimSending) throw new Error("Still sending the trim to the board: try again in a moment.");
  if (!GIM.trim[0] && !GIM.trim[1]) throw new Error("No trim to save: nudge a servo first.");
  /* The trim is relative to the centre currently reported by the board. */
  const board = (await api("monitor/config", {})).board, trim = [...GIM.trim];
  const next = ["A", "B"].map((k, n) => board[`SERVO_${k}_CENTER_US`] + trim[n]);
  /* the endpoints move with the centre, so the travel stays equal both ways around the real centre */
  const ends = ["A", "B"].map((k, n) => [board[`SERVO_${k}_MIN_US`] + trim[n], board[`SERVO_${k}_MAX_US`] + trim[n]]);
  if (ends.some(([lo, hi]) => lo < 1000 || hi > 2000)) throw new Error("Trim would exceed the board's pulse range.");
  const rows = ["A", "B"].map((k, n) => el("li", {text: `Servo ${k}: centre ${board[`SERVO_${k}_CENTER_US`]} → ${next[n]} µs (${trim[n] >= 0 ? "+" : ""}${trim[n]}), endpoints ${ends[n][0]}–${ends[n][1]} µs`}));
  if (!await confirmModal("Save the trim to Rocket setup?", [el("ul", {}, ...rows),
      el("p", {text: "Rocket setup gets the new centres, and both endpoints move by the same amount so the mount swings equally each way. The board keeps flying its compiled-in values until you build and install over USB-C."})], "Save")) return;
  ["A", "B"].forEach((k, n) => {
    cfg[`SERVO_${k}_CENTER_US`] = next[n]; cfg[`SERVO_${k}_MIN_US`] = ends[n][0]; cfg[`SERVO_${k}_MAX_US`] = ends[n][1];
  });
  renderRocket(); cfgChanged();
  notice(`Trim saved to Rocket setup (A ${next[0]} µs, B ${next[1]} µs). Save, build and install over USB-C to fly it.`);
});

/* ---- board settings over the radio (IDLE only): sent, stored on the SD card, echoed back, compared ---- */
const BS_FIELDS = [["KP", "P gain", 0.05], ["KI", "I gain", 0.01], ["KD", "D gain", 0.01], ["INTEGRATOR_LIMIT", "Integrator limit", 0.01],
  ["OUTPUT_RATE_LIMIT", "Slew · travel/s", 0.5], ["DERIVATIVE_CUTOFF", "D filter · Hz", 1], ["MAX_TILT_DEG", "Give-up tilt · °", 1],
  ["SERVO_A_CENTER_US", "TVC X centre · µs", 1], ["SERVO_B_CENTER_US", "TVC Y centre · µs", 1], ["CHUTE_BACKUP_MS", "Servo backup · ms", 100],
  ["PYRO_DEPLOY_ALT_M", "Charge at height · m (0 = apogee)", 0.5], ["PYRO_CHUTE_DELAY_MS", "Charge delay · ms", 50],
  ["PYRO_FIRE_MS", "Charge on-time · ms", 50], ["PYRO_BACKUP_MS", "Charge backup · ms", 100]];
const BS = {board: null};
(() => {
  $("bs-fields").replaceChildren(...BS_FIELDS.map(([key, label, step]) => {
    const input = el("input", {type: "number", step: String(step), id: `bs-${key}`, "aria-label": label});
    input.oninput = bsMarkChanged;
    return el("label", {class: "field"}, el("span", {text: label}), input);
  }));
})();
function bsFill(values) { BS_FIELDS.forEach(([key]) => { if (values && values[key] !== undefined) $(`bs-${key}`).value = String(values[key]); }); bsMarkChanged(); }
function bsValues() {
  const out = {};
  for (const [key, label] of BS_FIELDS) {
    const v = parseFloat($(`bs-${key}`).value);
    if (!Number.isFinite(v)) throw new Error(`${label}: enter a number.`);
    out[key] = v;
  }
  return out;
}
function bsMarkChanged() {
  BS_FIELDS.forEach(([key]) => {
    const v = parseFloat($(`bs-${key}`).value), b = BS.board && BS.board[key];
    $(`bs-${key}`).parentElement.classList.toggle("changed", BS.board != null && Number.isFinite(v) && Math.abs(v - b) > 1e-6);
  });
}
async function bsReadBoard() {
  const r = await api("monitor/config", {});
  LT.boardCfg = r.board; BS.board = r.board;
  return r.board;
}
action("bs-load-board", async () => { bsFill(await bsReadBoard()); notice("Loaded the values the board is using now."); });
action("bs-load-setup", () => { if (!cfg) throw new Error("Rocket setup isn't loaded."); bsFill(cfg); });
async function bsSend(values, title) {
  const before = await bsReadBoard();
  const changes = BS_FIELDS.filter(([key]) => Math.abs(values[key] - before[key]) > 1e-6)
    .map(([key, label]) => el("li", {text: `${label}: ${before[key]} → ${values[key]}`}));
  if (before.RADIO_SETTINGS === 0) changes.push(el("li", {text:
    `Store the SD calibration. Check both centres before continuing. A ${values.SERVO_A_CENTER_US} µs, B ${values.SERVO_B_CENTER_US} µs. Servos may move.`}));
  if (!changes.length) throw new Error("The board already uses these values.");
  if (!await confirmModal(title, [el("ul", {}, ...changes),
      el("p", {text: "The board saves these settings to its SD card and ends any gimbal preview. A firmware change can invalidate the saved settings."})], "Send")) return null;
  const r = await api("monitor/settings/send", {values: {...before, ...values}});
  GIM.trim = [0, 0];
  const board = await bsReadBoard();
  const mismatch = BS_FIELDS.filter(([key]) => Math.abs(board[key] - r.board[key]) > 1e-6);
  if (mismatch.length) throw new Error("Read-back mismatch: " + mismatch.map(([, l]) => l).join(", ") + ". Send again.");
  bsFill(board);
  if ($("bs-also-setup").checked && cfg) {
    BS_FIELDS.forEach(([key]) => {
      /* a new centre takes both endpoints with it: the travel stays the same each way */
      const m = /^SERVO_([AB])_CENTER_US$/.exec(key), shift = m ? board[key] - cfg[key] : 0;
      if (shift) { cfg[`SERVO_${m[1]}_MIN_US`] += shift; cfg[`SERVO_${m[1]}_MAX_US`] += shift; }
      cfg[key] = board[key];
    });
    renderRocket(); cfgChanged();
  }
  $("bs-result").replaceChildren(el("div", {class: "assessment good", text:
    `Verified: the board stored ${changes.length} change${changes.length > 1 ? "s" : ""}, read them back from its card and echoed every value.` +
    ($("bs-also-setup").checked ? " Rocket setup has them too: press Save there so the next install keeps them." : "")}));
  return board;
}
action("bs-send", () => bsSend(bsValues(), "Send these settings to the board?"));
action("bs-reset", async () => {
  if (!await confirmModal("Clear stored settings?", [el("p", {text: "This clears the SD calibration. Firmware 0.6 and later will inhibit TVC and arming without a valid record."})], "Reset")) return;
  await api("monitor/settings/reset", {});
  GIM.trim = [0, 0];
  bsFill(await bsReadBoard());
  $("bs-result").replaceChildren(el("div", {class: "assessment warn", text: "Stored servo calibration cleared. Check the board status."}));
});
action("trim-board", async () => {
  if (GIM.trimWant || GIM.trimSending) throw new Error("Still sending the trim to the board: try again in a moment.");
  if (!GIM.trim[0] && !GIM.trim[1]) throw new Error("No trim to save: nudge a servo first.");
  const board = await bsReadBoard(), trim = [...GIM.trim];
  const values = {...board, SERVO_A_CENTER_US: board.SERVO_A_CENTER_US + trim[0], SERVO_B_CENTER_US: board.SERVO_B_CENTER_US + trim[1]};
  const was = $("bs-also-setup").checked;
  $("bs-also-setup").checked = true;                 /* the new centre goes into Rocket setup too */
  try {
    if (!await bsSend(values, "Make the trimmed position the new centre?")) return;
    trimTo([0, 0]);                                  /* the centre now includes it */
    notice(`New centres stored on the board: X ${values.SERVO_A_CENTER_US} µs, Y ${values.SERVO_B_CENTER_US} µs. Save Rocket setup so the next install keeps them.`);
  } finally { $("bs-also-setup").checked = was; }
});

/* ---- pyro channel ground test: a test load only, IDLE + not armed, one code one pulse ---- */
/* What the connected board says about its own lock (CFG): true = live, false = locked, null = it hasn't
 * said. Never filled in from the source file on this Mac, which may not be what is installed. */
function boardPyro() {
  const v = LT.boardCfg ? LT.boardCfg.PYRO_OUTPUTS_COMPILED_IN : null;
  return v === undefined || v === null ? null : !!v;
}
action("pt-start", async () => {
  const channel = Number($("pt-channel").value), ms = Number($("pt-ms").value);
  const load = el("input", {type: "checkbox"}), away = el("input", {type: "checkbox"});
  if (!await confirmModal(`Test P${channel}?`, [
      el("p", {text: `The board will switch P${channel} on for ${ms} ms. Only do this with a test load on the terminal.`}),
      el("label", {class: "check"}, load, " Only a test load (LED + resistor, or a bulb) is on the terminal: no igniter, no e-match, no charge."),
      el("label", {class: "check"}, away, " The rocket has no motor in it and nobody is in front of it."),
      el("p", {class: boardPyro() === false ? "help" : "warn-text", text: boardPyro() === false
        ? "Pyro outputs are locked in the firmware on this board: the test runs, but the pin stays off."
        : boardPyro() ? "Pyro outputs are LIVE in the firmware on this board: the pin really switches on."
        : "The board hasn't reported its pyro lock. Treat the outputs as LIVE: the pin may really switch on."})], "Arm test")) return;
  if (!load.checked || !away.checked) throw new Error("Tick both boxes to run the test.");
  const armed = await api("monitor/pyro/arm", {channel});
  const cont = armed.continuity.map((c, i) => `P${i + 1} ${c ? "●" : "○"}`).join("  ");
  if (!await confirmModal(`Fire one ${ms} ms pulse on P${channel}?`, [
      el("p", {text: `Armed for P${channel} with code ${armed.code} (good for 10 s, one pulse).`}),
      el("p", {class: "help", text: `Continuity now: ${cont} (raw levels). ${armed.locked ? "Outputs locked: the pin will stay off." : "Outputs LIVE."}`})], "Fire")) return;
  let result;
  try { result = await api("monitor/pyro/fire", {channel, code: armed.code, pulse_ms: ms}); }
  catch (error) {
    if (/No reply/.test(error.message)) throw new Error(`No reply from the board: the pulse may or may not have run (the board never repeats it). Look for PYRO_TEST_P${channel} in Events.`);
    throw error;
  }
  $("pt-result").replaceChildren(el("div", {class: `assessment ${result.locked ? "" : "good"}`, text: result.locked
    ? `Test ran on P${channel} (${result.pulse_ms} ms), but the outputs are locked in the firmware, so the pin stayed off: the LED should NOT have lit. That's the expected result for the locked image.`
    : `P${channel} was switched on for ${result.pulse_ms} ms: the test LED should have lit once. If it didn't, check the wiring before going further.`}));
});
/* Parachute ejection test: the configured charge channel, the flight pulse length, a real charge. */
action("pt-eject", async () => {
  const c = LT.boardCfg || cfg || {}, channel = Number(c.PYRO_CHUTE_CHANNEL) || 0;
  const ms = Math.max(20, Math.min(1000, Number(c.PYRO_FIRE_MS) || 1000));
  if (!channel) throw new Error("No parachute charge is set on a pyro terminal (Rocket setup → Board outputs).");
  if (boardPyro() === null) throw new Error("The board hasn't reported its pyro lock yet. Press Read config, then try again.");
  if (!boardPyro()) throw new Error("The pyro outputs are locked in the firmware on this board, so nothing would fire. Unlock them in Rocket setup → Recovery, then install on board.");
  const y = liveStatus && liveStatus.latest && liveStatus.latest.sys;
  const motor = el("input", {type: "checkbox"}), clear = el("input", {type: "checkbox"}), held = el("input", {type: "checkbox"});
  if (!await confirmModal(`Fire the parachute charge on P${channel}?`, [
      el("p", {class: "warn-text", text: `This fires the real ejection charge: P${channel} switches on for ${ms} ms, as in flight. The nose and parachute will come out with force.`}),
      el("label", {class: "check"}, motor, " There is NO motor in the rocket."),
      el("label", {class: "check"}, held, " The rocket is held down or lying secured, with the nose pointing at open space."),
      el("label", {class: "check"}, clear, " Nobody is in front of the nose or leaning over the rocket, and everyone nearby knows it's about to fire."),
      ...(y && y.image === "flight" ? [el("p", {class: "help", text: "The board is in Flight mode: if it stands upright and still it arms, and then the test is refused. Pick a test mode in Board mode first."})] : [])], "Arm ejection test")) return;
  if (!motor.checked || !held.checked || !clear.checked) throw new Error("Tick all three boxes to run the ejection test.");
  const armed = await api("monitor/pyro/arm", {channel});
  if (armed.locked) throw new Error("The board says its pyro outputs are locked: nothing would fire.");
  const cont = armed.continuity.map((k, i) => `P${i + 1} ${k ? "●" : "○"}`).join("  ");
  if (!await confirmModal(`FIRE the charge on P${channel} now?`, [
      el("p", {text: `Armed for P${channel} with code ${armed.code}: good for 10 s, one pulse. Call it out, then fire.`}),
      el("p", {class: "help", text: `Continuity now: ${cont} (raw levels).`})], "FIRE")) return;
  let result;
  try { result = await api("monitor/pyro/fire", {channel, code: armed.code, pulse_ms: ms}); }
  catch (error) {
    if (/No reply/.test(error.message)) throw new Error(`No reply from the board: the charge may or may not have fired (the board never repeats it). Treat it as live, and look for PYRO_TEST_P${channel} in Events.`);
    throw error;
  }
  $("pt-result").replaceChildren(el("div", {class: "assessment good", text:
    `P${channel} was switched on for ${result.pulse_ms} ms. If the charge did not fire, treat it as live: wait a minute, disconnect the battery, then check the igniter and wiring.`}));
});
action("pad-beep", async () => { await api("monitor/beep", {}); notice("The board is cycling red, green and blue and beeping for 2 seconds."); });

/* ---- canvases: at most every LT_DRAW_MS, only while the page shows ---- */
function ltRequestDraw() {
  if (LT.raf || $("live").hidden) return;
  LT.raf = requestAnimationFrame(now => {
    LT.raf = null;
    const wait = LT_DRAW_MS - (now - LT.lastDraw);
    if (wait > 0) { setTimeout(ltRequestDraw, wait); return; }
    LT.lastDraw = now;
    ltDrawPlots(); ltDrawAttitude();
  });
}
function ltServoFraction(n, pulse) {
  if (!pulse) return 0;
  const calibration = LT.boardCfg || cfg;
  if (!calibration) return 0;
  const k = n ? "B" : "A", c = calibration[`SERVO_${k}_CENTER_US`];
  const span = Math.min(calibration[`SERVO_${k}_MAX_US`] - c, c - calibration[`SERVO_${k}_MIN_US`]);
  return calibration[`SERVO_${k}_DIRECTION`] * (pulse - c) / Math.max(1, span);
}
const LT_PLOTS = ["plot-alt", "plot-vs", "plot-acc", "plot-gyro", "plot-att", "plot-baro", "plot-tvca", "plot-tvcb"];
function ltDrawPlots() {
  const H = LT.hist;
  $("plot-chip").textContent = H.length ? `${H.length} frames · ${((H[H.length - 1].ms - H[0].ms) / 1000).toFixed(0)} s` : "no data";
  if (!H.length) {
    LT_PLOTS.forEach(id => { const c = $(id); c.getContext("2d").clearRect(0, 0, c.width, c.height); });
    return;
  }
  const end = H[H.length - 1].ms, t = H.map(h => (h.ms - end) / 1000);
  const events = (liveStatus.events || []).filter(e => e.ms <= end && e.ms >= end - LT_WINDOW_S * 1000)
    .map(e => ({t: (e.ms - end) / 1000, event: e.text}));
  lineChart($("plot-alt"), t, [H.map(h => h.alt_m)], events);
  lineChart($("plot-vs"), t, [H.map(h => h.vspeed)], []);          /* events on the altitude plot only: room */
  lineChart($("plot-acc"), t, [0, 1, 2].map(i => H.map(h => h.accel_g[i])), []);
  lineChart($("plot-att"), t, [H.map(h => h.tilt_x), H.map(h => h.tilt_y)], []);
  lineChart($("plot-gyro"), t, [0, 1, 2].map(i => H.map(h => h.gyro_dps[i])), []);
  const baro = H.filter(h => h.pressure_pa);
  if (baro.length) lineChart($("plot-baro"), baro.map(h => (h.ms - end) / 1000), [baro.map(h => h.pressure_pa / 100)], []);
  [[0, "plot-tvca"], [1, "plot-tvcb"]].forEach(([n, id]) =>
    lineChart($(id), t, [H.map(h => h.cmd[n]), H.map(h => ltServoFraction(n, h.pulse[n]))], []));
}

/* the rocket at its estimated attitude, drawn with the 3D sim's mesh and renderer maths */
function ltGimbal(pulse, n) {
  if (!pulse) return 0;
  const m = rocketModel, k = n ? "B" : "A", calibration = LT.boardCfg || cfg;
  if (!m || !calibration) return 0;
  const horn = (pulse - calibration[`SERVO_${k}_CENTER_US`]) * m.servo_deg_per_us * Math.PI / 180;
  const g = Math.asin(Math.max(-1, Math.min(1, m.linkage_ratio * Math.sin(horn)))) * 180 / Math.PI;
  return Math.max(-m.stop_deg, Math.min(m.stop_deg, g)) * Math.PI / 180;
}
function ltDrawAttitude() {
  const canvas = $("att-canvas"), rect = canvas.getBoundingClientRect();
  if (!rect.width) return;
  const k = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(rect.width * k) || canvas.height !== Math.round(rect.height * k)) {
    canvas.width = Math.round(rect.width * k); canvas.height = Math.round(rect.height * k);
  }
  const ctx = canvas.getContext("2d"); ctx.setTransform(k, 0, 0, k, 0, 0);
  const W = rect.width, Hh = rect.height;
  const sky = ctx.createLinearGradient(0, 0, 0, Hh); sky.addColorStop(0, pal().sky0); sky.addColorStop(1, pal().sky1);
  ctx.fillStyle = sky; ctx.fillRect(0, 0, W, Hh);
  const s = liveStatus, t = s && s.latest.tlm, stale = !t || s.age.tlm > LT_STALE_S;
  $("att-chip").textContent = !t ? "no data" : stale ? "STALE" : `tilt ${Math.hypot(t.tilt_x, t.tilt_y).toFixed(1)}°`;
  $("att-chip").className = `chip ${!t ? "" : stale ? "bad" : "good"}`;
  const model = rocketModel;
  ctx.font = pal().font(11); ctx.fillStyle = pal().muted;
  if (!model || !vehicle) { ctx.fillText("Set up the rocket in Design → Rocket setup to see it here.", 14, 22); return; }
  let q = t ? t.q : [1, 0, 0, 0];
  const n = Math.hypot(...q) || 1; q = q.map(x => x / n);
  const L = model.length_mm / 1000, dist = L * 2.4 / (LT.zoom || 1);
  const eye = [Math.cos(LT.pitch) * Math.cos(LT.yaw) * dist, Math.cos(LT.pitch) * Math.sin(LT.yaw) * dist, Math.sin(LT.pitch) * dist];
  const f = unit3(sub3([0, 0, 0], eye)), r = unit3(cross3(f, [0, 0, 1])), u = cross3(r, f);
  const F = Math.min(W, Hh) / (2 * Math.tan(0.45));
  const project = p => { const d = sub3(p, eye), z = dot3(d, f); if (z < 0.01) return null;
    return [W / 2 + dot3(d, r) / z * F, Hh / 2 - dot3(d, u) / z * F, z]; };
  const line = (a, b, color, width = 1) => { const A = project(a), B = project(b); if (!A || !B) return;
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.beginPath(); ctx.moveTo(A[0], A[1]); ctx.lineTo(B[0], B[1]); ctx.stroke(); };
  /* ground grid below the rocket and the vertical it should hold */
  const g0 = -L * 0.6, span = L * 0.9, step = span / 3;
  for (let g = -span; g <= span + 1e-9; g += step) {
    line([g, -span, g0], [g, span, g0], pal().line); line([-span, g, g0], [span, g, g0], pal().line);
  }
  ctx.setLineDash([4, 4]); line([0, 0, g0], [0, 0, L * 0.75], pal().line2, 1); ctx.setLineDash([]);
  /* rocket: same mesh as the 3D sim, rotated by the board's attitude estimate */
  const ga = t ? ltGimbal(t.pulse[0], 0) : 0, gb = t ? ltGimbal(t.pulse[1], 1) : 0;
  const light = unit3([0.4, -0.6, 0.7]), faces = [];
  for (const part of rocketMesh(model, ga, gb)) {
    const w = part.pts.map(p => qrot(q, p)), P = w.map(project);
    if (P.some(p => !p)) continue;
    const nrm = unit3(cross3(sub3(w[1], w[0]), sub3(w[2], w[0])));
    faces.push({P, depth: P.reduce((a, p) => a + p[2], 0) / P.length, color: part.color, shade: 0.55 + 0.45 * Math.abs(dot3(nrm, light))});
  }
  faces.sort((a, b) => b.depth - a.depth);
  ctx.globalAlpha = stale ? 0.45 : 1;
  for (const fc of faces) {
    const [r0, g1, b0] = fc.color;
    ctx.fillStyle = `rgb(${r0 * fc.shade | 0},${g1 * fc.shade | 0},${b0 * fc.shade | 0})`;
    ctx.beginPath(); ctx.moveTo(fc.P[0][0], fc.P[0][1]); fc.P.slice(1).forEach(p => ctx.lineTo(p[0], p[1])); ctx.closePath(); ctx.fill();
  }
  ctx.globalAlpha = 1;
  ctx.fillStyle = pal().text; ctx.font = pal().font(12);
  if (t) {
    ctx.fillText(`${t.state}${t.flags.tvc ? " · TVC active" : ""}`, 14, 22);
    ctx.fillStyle = pal().muted; ctx.font = pal().font(11);
    ctx.fillText(`tilt X ${t.tilt_x.toFixed(1)}°  Y ${t.tilt_y.toFixed(1)}° · gimbal A ${(ga * 180 / Math.PI).toFixed(1)}°  B ${(gb * 180 / Math.PI).toFixed(1)}°`, 14, 40);
  }
  if (stale && t) { ctx.fillStyle = pal().badLine; ctx.font = pal().font(14, "600"); ctx.fillText("STALE: no telemetry for over 1 s", 14, Hh - 14); }
}
(() => {
  const canvas = $("att-canvas");
  canvas.addEventListener("pointerdown", e => { LT.drag = [e.clientX, e.clientY]; canvas.setPointerCapture(e.pointerId); });
  canvas.addEventListener("pointermove", e => {
    if (!LT.drag) return;
    LT.yaw -= (e.clientX - LT.drag[0]) * 0.01;
    LT.pitch = Math.max(-0.2, Math.min(1.4, LT.pitch + (e.clientY - LT.drag[1]) * 0.01));
    LT.drag = [e.clientX, e.clientY]; ltRequestDraw();
  });
  canvas.addEventListener("pointerup", () => { LT.drag = null; });
  window.addEventListener("resize", ltRequestDraw);
  /* zoom: scroll wheel / two-finger scroll, trackpad pinch, the + / − buttons; double-click resets the view */
  const zoomTo = z => { LT.zoom = Math.max(0.4, Math.min(8, z)); $("att-zoom-label").textContent = `${LT.zoom.toFixed(1)}×`; ltRequestDraw(); };
  canvas.addEventListener("wheel", e => { e.preventDefault(); zoomTo((LT.zoom || 1) * Math.exp(-e.deltaY * (e.ctrlKey ? 0.01 : 0.002))); }, {passive: false});
  let pinch0 = 1;
  canvas.addEventListener("gesturestart", e => { e.preventDefault(); pinch0 = LT.zoom || 1; });
  canvas.addEventListener("gesturechange", e => { e.preventDefault(); zoomTo(pinch0 * e.scale); });
  canvas.addEventListener("dblclick", () => { LT.yaw = -0.9; LT.pitch = 0.3; zoomTo(1); });
  $("att-zoom-in").onclick = () => zoomTo((LT.zoom || 1) * 1.25);
  $("att-zoom-out").onclick = () => zoomTo((LT.zoom || 1) / 1.25);
  $("att-zoom-label").onclick = () => { LT.yaw = -0.9; LT.pitch = 0.3; zoomTo(1); };
})();

/* restore the last link choice once Studio's state has loaded */
(async () => {
  await window.studioReady;
  try { await window.rocketReady; } catch (error) { /* carry on with defaults */ }
  ltShowKind(["ble", "serial", "udp", "tcp"].includes(ltSettings().kind) ? ltSettings().kind : "udp");
  ltShowView(ltSettings().view === "pad" ? "pad" : "dash");
  ltRenderConnect(liveStatus || {connected: false}); ltRenderMode(liveStatus || {connected: false}); ltRenderClock(null);
  try {
    liveStatus = await api("monitor/status", {});
    /* Bluetooth, like earbuds: start looking for the flight computer as soon as Studio opens */
    if (!liveStatus.connected && ltSettings().kind === "ble" && ltSettings().auto !== false)
      liveStatus = await api("monitor/connect", {kind: "ble"});
    ltIngest(liveStatus); ltRender(); if (liveStatus.connected) ltPoll();
  } catch (error) { /* the server reports problems when the page is used */ }
})();

/* ---- issues & errors (log kept in app.js: reportIssue / issueCondition) ---- */
const SYS_ERROR_TEXT = {
  no_recovery: ["error", "No available onboard parachute output. Arming is blocked."],
  no_trim: ["error", "No valid SD calibration. TVC and arming are blocked."],
  imu_fail: ["error", "IMU (BMI088) not responding"], baro_stale: ["warn", "Barometer data is stale"],
  sd_missing: ["warn", "No SD card: this flight would not be logged"], config_bad: ["error", "The board rejected its configuration"],
  recovery: ["error", "Recovery boot: the board restarted unexpectedly (charges stay safe, servo opens)"], fault: ["error", "Board reports a fault"],
  sd_errors: ["warn", "SD card write errors"], sd_full: ["warn", "SD card is full"],
  link_drops: ["warn", "The board dropped ground-link frames (its radio buffer overflowed)"], late_ticks: ["warn", "Control loop running late (missed 200 Hz ticks)"]};
function ltCheckIssues(s) {
  const L = s.link || {}, t = s.latest.tlm, y = s.latest.sys, on = !!s.connected;
  const fresh = on && t && s.age.tlm != null && s.age.tlm <= LT_STALE_S;
  issueCondition("link:stale", on && !!L.frames && !!L.stale, "warn", "Link", `Link lost: nothing from the rocket for ${L.age_s != null ? L.age_s.toFixed(1) : "?"} s (out of range, or the board is off)`);
  issueCondition("link:loss", on && !L.stale && L.frames > 50 && L.loss_pct > 20, "warn", "Link", `High packet loss: ${(L.loss_pct || 0).toFixed(0)} % of frames missing`);
  issueCondition("link:rssi", on && s.ble && s.ble.state === "connected" && s.ble.rssi != null && s.ble.rssi < -88, "warn", "Link",
    `Weak Bluetooth signal (${s.ble && s.ble.rssi} dBm): check the XIAO's antenna, or move closer`);
  const bleBad = on && s.ble && ["bluetooth_off", "unsupported", "not_allowed", "no_relay", "wrong_device"].includes(s.ble.state);
  issueCondition("link:ble", bleBad, "error", "Link", bleBad ? (BLE_TEXT[s.ble.state] || [s.ble.state])[0] : "");
  if (L.bad > (LT.lastBad ?? L.bad)) reportIssue("link:damaged", "info", "Link", "Damaged frames received (checksum failed, dropped)");
  LT.lastBad = on ? L.bad : undefined;
  const f = fresh ? t.flags : {};
  issueCondition("tlm:imu", fresh && !f.imu_ok, "error", "Board", "IMU reading failed");
  issueCondition("tlm:baro", fresh && !f.baro_ok, "warn", "Board", "Barometer not updating: altitude and vertical speed are frozen");
  issueCondition("tlm:gyrocal", fresh && !f.gyro_cal && t.state === "IDLE", "warn", "Board",
    "Gyro not calibrated: the board was moving when it powered up. It calibrates again when it arms; firmware older than today also freezes tilt and altitude at 0 until then (power-cycle it while it's still)");
  issueCondition("tlm:accsat", fresh && !!f.accel_sat, "warn", "Board", "Accelerometer saturated (over its range)");
  issueCondition("tlm:gyrosat", fresh && !!f.gyro_sat, "warn", "Board", "Gyro saturated (spinning faster than its range)");
  issueCondition("tlm:ctrl", fresh && !!f.ctrl_fault, "error", "Board", "TVC lost its sensor data: gimbal centred until it comes back (TVC stays on)");
  issueCondition("tlm:state", fresh && t.state === "FAULT", "error", "Board", "Flight state FAULT");
  const ySys = on && y && s.age.sys != null && s.age.sys < 5;
  for (const [k, [level, text]] of Object.entries(SYS_ERROR_TEXT)) issueCondition(`sys:${k}`, ySys && !!(y.errors || {})[k], level, "Board", text);
  const v = ySys ? ltBatteryVolts(y) : null;
  issueCondition("sys:batt", v != null && v < BATT_WARN_V, "error", "Board", `Battery low: ${v != null ? v.toFixed(2) : "?"} V`);
}
const ISS_ICON = {error: "●", bug: "◆", warn: "▲", info: "○"};
function ltRenderIssues() {
  const list = ISSUES.list.slice().reverse();
  const nActive = ISSUES.list.filter(e => e.active).length;
  $("iss-count").textContent = nActive ? `${nActive} active` : list.length ? `${list.length} logged` : "none";
  $("iss-count").className = `chip ${ISSUES.list.some(e => e.active && (e.level === "error" || e.level === "bug")) ? "bad" : nActive ? "warn" : list.length ? "" : "good"}`;
  const badge = $("iss-badge"); badge.hidden = !nActive; badge.textContent = String(nActive);
  badge.classList.toggle("warn", !ISSUES.list.some(e => e.active && (e.level === "error" || e.level === "bug")));
  $("iss-list").replaceChildren(...(list.length ? list.map(e => el("li", {class: `iss ${e.level} ${e.active ? "active" : "past"}`},
      el("i", {class: "iss-dot", text: ISS_ICON[e.level] || "●"}),
      el("div", {}, el("strong", {text: e.text + (e.count > 1 ? ` ×${e.count}` : "")}),
        el("small", {text: `${e.source} · ${new Date(e.start).toLocaleTimeString()}${e.active ? " · now" : e.end ? ` · resolved ${new Date(e.end).toLocaleTimeString()}` : ""}`}))))
    : [el("li", {}, el("span", {class: "help-inline", text: "No problems seen."}))]));
}
ISSUES.listeners.push(ltRenderIssues);
action("iss-clear", () => {
  ISSUES.list = ISSUES.list.filter(e => e.active); ISSUES.seen.clear(); ltRenderIssues();
});
ltRenderIssues();

/* ---- full-screen flight dashboard: only the dashboard, nothing to mis-click ---- */
function ltFullscreen(on) {
  document.body.classList.toggle("live-fs", on);
  $("live-fs-label").textContent = on ? "Exit full screen" : "Full screen";
  if (on) { ltShowView("dash"); try { document.documentElement.requestFullscreen && document.documentElement.requestFullscreen().catch(() => {}); } catch (error) { /* the window still fills */ } }
  else if (document.fullscreenElement) { try { document.exitFullscreen(); } catch (error) { /* ignore */ } }
  setTimeout(ltRequestDraw, 50);
}
$("live-fs").onclick = () => ltFullscreen(!document.body.classList.contains("live-fs"));
document.addEventListener("keydown", e => { if (e.key === "Escape" && document.body.classList.contains("live-fs")) ltFullscreen(false); });
document.addEventListener("fullscreenchange", () => { if (!document.fullscreenElement && document.body.classList.contains("live-fs")) ltFullscreen(false); });
