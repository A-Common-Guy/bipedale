// Overview: the robot in 3D, the pre-flight checks, every drive, and what went wrong.

import { $, h, replace, dot, badge, num, signed, deg, hz, age, clock, euler, JOINTS, SHORT } from "./util.js";
import { MapView, worldPose } from "./mapview.js";
import * as camera from "./camera.js";
import { RobotView } from "./robot3d.js";

let ctx, view;
let source = "none";

function jointSource(fast) {
  const ros = fast?.ros;
  if (ros?.joints && ros.joints_age_s !== null && ros.joints_age_s < 0.5 && Object.keys(ros.joints).length) {
    return { kind: "/joint_states", joints: Object.fromEntries(Object.entries(ros.joints).map(([n, j]) => [n, j.position])) };
  }
  const can = fast?.can_joints || {};
  if (Object.keys(can).length) {
    return { kind: "CAN encoder broadcast", joints: Object.fromEntries(Object.entries(can).map(([n, j]) => [n, j.position])) };
  }
  return { kind: null, joints: {} };
}

function onFast(fast) {
  perceptionFast(fast);
  if (!view) return;
  const { kind, joints } = jointSource(fast);
  const imu = fast.ros?.imu && fast.ros.imu_age_s !== null && fast.ros.imu_age_s < 0.5 ? fast.ros.imu : null;
  view.update(joints, imu ? imu.q : null);
  if (kind !== source) {
    source = kind;
    $("#viewer-note").textContent = kind ? `joints from ${kind}` : "no joint data: drawn in the stand pose";
    $("#viewer-note").classList.toggle("warn", !kind);
  }
  const legs = view.legState();
  const att = imu ? euler(imu.q) : null;
  const rows = [
    ["R inner", deg(joints.right_motor_inner)], ["R outer", deg(joints.right_motor_outer)],
    ["L inner", deg(joints.left_motor_inner)], ["L outer", deg(joints.left_motor_outer)],
  ];
  replace($("#pose-overlay"),
    h("table", {},
      h("tbody", {},
        rows.map(([label, value]) => h("tr", {}, h("th", {}, label), h("td", {}, kind ? `${value}°` : "—"))),
        h("tr", { class: "sep" }, h("th", {}, "height R/L"), h("td", {}, legs.right && kind ? `${num(legs.right.height * 1000, 0)} / ${num(legs.left.height * 1000, 0)} mm` : "—")),
        h("tr", {}, h("th", {}, "axle fwd R/L"), h("td", {}, legs.right && kind ? `${num(legs.right.forward * 1000, 0)} / ${num(legs.left.forward * 1000, 0)} mm` : "—")),
        h("tr", { class: "sep" }, h("th", {}, "pitch"), h("td", {}, att ? `${deg(att.pitch)}°` : "—")),
        h("tr", {}, h("th", {}, "roll"), h("td", {}, att ? `${deg(att.roll)}°` : "—")),
        h("tr", { title: "Body roll the two leg heights give with both wheels on level ground" },
          h("th", {}, "roll from legs"), h("td", {}, kind && legs.roll !== undefined ? `${deg(legs.roll)}°` : "—")),
        h("tr", { title: "With both wheels on level ground: the IMU's roll mounting offset" },
          h("th", {}, "IMU − legs"), h("td", {}, att && kind && legs.roll !== undefined ? `${deg(att.roll - legs.roll)}°` : "—")))));
}

function onSlow(slow) {
  camera.tick(slow);
  replace($("#checks"), (slow.checks || []).map((check) =>
    h("li", { class: `check ${check.level}` },
      dot(check.level),
      h("div", { class: "check-main" },
        h("div", { class: "check-line" }, h("span", { class: "check-label" }, check.label), h("span", { class: "check-value" }, check.value)),
        check.detail ? h("div", { class: "check-detail" }, check.detail) : null))));
  drives(slow);
  perception(slow);
  streams(slow);
  problems(slow.problems || []);
}

// Perception (sandro_perception): the map view draws /local_map, /odom and
// /clear_ahead from above; beside it the numbers, and the camera's state.
const trail = { points: [], travelled: 0 };

function perceptionFast(fast) {
  const odom = fast.ros?.odom || null;
  const clear = fast.ros?.clear_ahead ?? null;
  if (odom) {
    const last = trail.points[trail.points.length - 1];
    const step = last ? Math.hypot(odom.x - last[0], odom.y - last[1]) : Infinity;
    if (last && step > 1.0) {
      // The odometry started again (the stack was restarted): a new path.
      trail.points = [];
      trail.travelled = 0;
    }
    if (!last || step > 1.0) trail.points.push([odom.x, odom.y]);
    else if (step > 0.02) {
      trail.points.push([odom.x, odom.y]);
      trail.travelled += step;
      if (trail.points.length > 4000) trail.points.splice(0, 1000);
    }
  }
  const assist = fast.ros?.assist || null;
  // The path to drive: how far it is driven comes with every state, its points with the
  // world map, which is asked for again when another path is held than the one drawn.
  if (mapView?.mode === "world") {
    const held = mapView.route, path = fast.path;
    if (held && path && path.revision === held.revision) mapView.route = { ...held, done_m: path.done_m, target: path.target };
    else if (held || path?.length_m > 0) pollWorld();
  }
  if (odom !== null || mapView?.odom) {
    mapView?.set({ odom, clear, trail: trail.points, fan: fast.ros?.clear_fan || null,
      steer: assist && assist.mode === "avoid" && assist.steer_rad ? assist.steer_rad : null,
      drop: fast.ros?.drop_ahead ?? null, target: fast.ros?.follow_target || null,
      following: !!assist?.following, followDistance: assist?.follow_distance_m ?? null,
      cliffStop: assist?.cliff ? assist.cliff_stop_m ?? null : null,
      stop: assist && assist.mode !== "off" ? assist.stop_m ?? null : null,
      avoid: assist && assist.mode === "avoid" ? assist.avoid_within_m ?? null : null });
  }
  assistStatus(assist, fast.ros?.follow_target || null);
  view?.setMap(odom ? mapView?.map : null, odom, clear, ctx.state.info.perception || {});
  const max = ctx.state.info.perception?.clear_max_m ?? 2.0;
  const tile = $("#clear-tile");
  const level = clear === null ? "" : clear >= max - 1e-3 ? "ok" : clear < 0.5 ? "error" : "warn";
  tile.className = `clear-tile ${level}`;
  replace(tile,
    h("div", { class: "clear-label" }, "Free straight ahead"),
    h("div", { class: "clear-value" }, clear === null ? "—" : clear >= max - 1e-3 ? `> ${num(max, 1)} m` : `${num(clear, 2)} m`),
    h("div", { class: "clear-label" }, clear === null ? "needs the camera" : level === "ok" ? "nothing seen in the robot's track"
      : "to the nearest obstacle in the robot's track"),
    h("div", { class: "clear-bar" }, h("i", { style: `width: ${clear === null ? 0 : Math.min(100, (100 * clear) / max)}%` })));
  const reading = (label, value, unit, title) => h("div", { class: "reading", title },
    h("span", { class: "reading-label" }, label), h("span", { class: "reading-value" }, value), h("span", { class: "reading-unit" }, unit));
  const box = $("#odom-values");
  box.classList.toggle("stale", !odom);
  replace(box,
    reading("x", odom ? signed(odom.x, 2) : "—", "m", "base_link in the odom frame: forward of where the odometry started"),
    reading("y", odom ? signed(odom.y, 2) : "—", "m", "left of where the odometry started"),
    reading("heading", odom ? signed((odom.yaw * 180) / Math.PI, 0) : "—", "°", "The IMU's yaw: it drifts slowly, nothing corrects it"),
    reading("speed", odom ? signed(odom.speed, 2) : "—", "m/s", "From the wheels and the body's pitch rate"),
    reading("turning", odom ? signed((odom.yaw_rate * 180) / Math.PI, 0) : "—", "°/s", "The gyro's yaw rate"),
    reading("driven", num(trail.travelled, 1), "m", "Path length since the page opened or the path was cleared"));
}

// The drive assist of joy_teleop: its mode (the buttons set it, as L1 + square does) and
// what it is doing to the command right now.
const ASSIST = { off: "Off", slow: "Slow down", avoid: "Avoid" };
let assistButtons = {};
// The distances the driver tunes: where the robot stands still, and from where it steers.
const TUNING = [
  { key: "stop_m", label: "Stop distance", min: 0.15, max: 1.5, step: 0.05,
    title: "How far from an obstacle the robot stands still, from the wheels' contact line. The slow-down starts further out, the faster the robot drives." },
  { key: "avoid_within_m", label: "Steer from", min: 0.3, max: 2.0, step: 0.05,
    title: "Avoid mode: an obstacle in the track nearer than this makes the robot steer to the freer side. Beyond the camera's 2 m it sees nothing." },
  { key: "cliff_stop_m", label: "Cliff stop", min: 0.2, max: 1.5, step: 0.05,
    title: "Cliff guard: how far from the edge of a drop the robot stands still, from the wheels' contact line." },
  { key: "follow_distance_m", label: "Follow distance", min: 0.5, max: 1.5, step: 0.05,
    title: "Follow (L1 + R1 held): the distance the robot keeps to what it follows." },
];
let cliffBox = null;
let tuningInputs = {};

function assistStatus(assist, target) {
  if (cliffBox) {
    cliffBox.disabled = !assist;
    if (assist && Date.now() > (cliffBox.heldUntil || 0)) cliffBox.checked = !!assist.cliff;
  }
  const follow = $("#follow-status");
  const where = target ? `${num(target[0], 2)} m ahead, ${num(Math.abs((target[1] * 180) / Math.PI), 0)}° ${target[1] >= 0 ? "left" : "right"}` : null;
  const unseen = target && target[3] > 0.4;
  const moving = target && !unseen && Math.abs(target[2]) >= 0.1
    ? `, ${target[2] > 0 ? "walking away" : "coming closer"} at ${num(Math.abs(target[2]), 1)} m/s` : "";
  const hold = ctx.state.info.guide?.labels ? "L1 + R1" : "the follow buttons";
  if (!assist) [follow.textContent, follow.className] = ["", "small muted follow-status"];
  else if (assist.following) {
    [follow.textContent, follow.className] = unseen
      ? [`Following: lost from view ${num(target[3], 1)} s ago, turning to where it was (${where}).`, "small warn follow-status"]
      : target
      ? [`Following: target ${where}${moving}, keeping ${num(assist.follow_distance_m, 2)} m.`
        + (assist.back_m !== null && assist.back_m !== undefined ? ` Backing away, ${num(assist.back_m, 2)} m free behind.` : ""), "small ok follow-status"]
      : ["Follow held, nothing to follow: the robot stands. Step in front of it, 0.4 to 1.6 m ahead.", "small warn follow-status"];
  } else {
    [follow.textContent, follow.className] = [target
      ? (unseen ? `Follow: the target was last seen ${num(target[3], 1)} s ago, ${where}.`
        : `Follow: something stands ${where}${moving}. Hold ${hold} and the robot follows it.`)
      : `Follow: nothing in front to follow. Stand 0.4 to 1.6 m ahead of the robot, then hold ${hold}.`, "small muted follow-status"];
  }
  for (const [mode, button] of Object.entries(assistButtons)) {
    button.classList.toggle("on", !!assist && assist.mode === mode);
    button.disabled = !assist;
  }
  for (const { key } of TUNING) {
    const { input, output } = tuningInputs[key] || {};
    if (!input) continue;
    input.disabled = !assist || assist[key] === undefined
      || (key === "avoid_within_m" && assist.mode !== "avoid") || (key === "stop_m" && assist.mode === "off")
      || (key === "cliff_stop_m" && !assist.cliff);
    // While it is dragged, and until the robot has answered, the slider is the driver's.
    if (assist && assist[key] !== undefined && document.activeElement !== input && Date.now() > (input.heldUntil || 0)) {
      input.value = assist[key];
    }
    output.textContent = `${Number(input.value).toFixed(2)} m`;
  }
  const status = $("#assist-status");
  let text, level = "";
  if (!assist) text = "Gamepad teleop is not running: start the stack with it to use the assist.";
  else if (assist.cliff_limiting) [text, level] = [`Cliff guard: ${assist.limit_m_s === 0 ? "holding the robot" : "slowing down"} before a drop ${assist.drop_m === null ? "" : `${num(assist.drop_m, 2)} m `}ahead.`, "warn"];
  else if (assist.mode === "off") text = assist.cliff ? "Off, with the cliff guard: only a drop ahead limits the speed." : "Off: the command goes out as the sticks give it.";
  else if (!assist.data) [text, level] = ["No fresh map from the camera: the command goes out untouched.", "warn"];
  else if (assist.limiting && assist.limit_m_s === 0) [text, level] = [assist.steer_rad
    ? `Holding in front of the obstacle, turning ${assist.steer_rad > 0 ? "left" : "right"} to get past it.`
    : "Holding the robot in front of the obstacle.", "warn"];
  else if (assist.limiting) [text, level] = [`Limiting forward speed to ${num(assist.limit_m_s, 2)} m/s`
    + (assist.steer_rad ? `, steering ${assist.steer_rad > 0 ? "left" : "right"}.` : "."), "warn"];
  else if (assist.steer_rad) [text, level] = [`Steering ${assist.steer_rad > 0 ? "left" : "right"} around the obstacle.`, "warn"];
  else [text, level] = [assist.mode === "slow" ? "On: slows down and stops before an obstacle in the track."
    : "On: slows down before an obstacle and steers to the freer side while you push forward.", "ok"];
  status.textContent = text;
  status.className = `small ${level || "muted"}`;
}

function perception(slow) {
  const fast = ctx.state.fast?.ros || {};
  const diag = slow.ros?.diagnostics?.height_profile;
  const values = diag?.values || {};
  const running = ["running", "external"].includes(slow.launch?.state);
  const state = $("#perception-state");
  const note = $("#perception-note");
  const started = !!diag || !!fast.odom;
  perceptionOn = started;
  $("#perception").hidden = !started;
  $("#map-tools").hidden = !started;
  if (!started) {
    replace(state, badge("not started", "off"));
    note.textContent = running
      ? "This stack runs without odometry and camera. Stop it and start it with Depth camera ticked on the Run page (odom:=true gives the odometry alone)."
      : "Tick Depth camera on the Run page before starting the stack: odometry, the map of what the camera sees, and how far the robot can drive straight on.";
    return;
  }
  // A perception node that keeps a world map says where the robot is in it, twice a
  // second: the World view follows that between its own requests for the map.
  const mapped = worldPose(values);
  for (const button of worldButtons) button.hidden = !mapped;
  if (mapped && mapView) mapView.set({ world: { map: mapView.world?.map || null, ...mapped } });
  const depth = values.depth_hz > 5;
  replace(state, depth ? badge("running", "ok") : badge("odometry only", "warn"));
  note.textContent = depth ? ""
    : "No depth images: the odometry runs, the map stays empty. Without camera:=true that is as asked; with it, check the D435's USB cable and the launch log.";
  note.hidden = depth;
  const cell = (label, value, title) => h("span", { title }, h("span", { class: "muted" }, `${label} `), value);
  const has = (key) => values[key] !== undefined;
  replace($("#camera-values"),
    cell("depth", has("depth_hz") ? `${num(values.depth_hz, 1)} Hz` : "—", "Depth images per second (15 expected)"),
    cell("image age", has("image_age_ms") ? `${num(values.image_age_ms, 0)} ms` : "—", "How old an image is when it is used"),
    cell("per image", has("process_ms") ? `${num(values.process_ms, 1)} ms` : "—", "Processing time of one image"),
    cell("floor seen", has("cells_known") ? `${num((100 * values.cells_known) / values.cells, 0)} %` : "—", "Share of the map's 2.5 m window the camera or its memory knows"),
    cell("obstacle cells", has("cells_obstacle") ? num(values.cells_obstacle, 0) : "—", "4 cm cells of the map marked as an obstacle"),
    cell("floor pitch", has("floor_pitch_deg") ? `${num(values.floor_pitch_deg, 1)}°` : "—", "The floor plane the camera sees against the one the robot stands on: on a flat floor, the mount's pitch error"),
    cell("floor roll", has("floor_roll_deg") ? `${num(values.floor_roll_deg, 1)}°` : "—", "On a flat floor, the mount's roll error"),
    cell("floor offset", has("floor_offset_mm") ? `${num(values.floor_offset_mm, 0)} mm` : "—", "On a flat floor, the mount's height error"));
}

// The map itself is asked for while it can be seen: the perception node publishes
// /local_map only while someone reads it, and the page needs it a few times a second.
let mapView = null, perceptionOn = false, visible = false, mapBusy = false;

async function pollMap() {
  if (!visible || !perceptionOn || document.hidden || mapBusy || !mapView) return;
  mapBusy = true;
  try {
    const answer = await ctx.api("map");
    mapView.set({ map: answer.map || null });
  } catch {
    // The next pass asks again.
  } finally {
    mapBusy = false;
  }
}

// The world map (/map) is large and changes every few seconds at most: asked for every
// 2 s, only while the World view shows it, and answered without its cells when the ones
// held here are current. The panel reads the topic only while it is asked.
let worldBusy = false, worldButtons = [];

async function pollWorld() {
  if (!visible || !perceptionOn || document.hidden || worldBusy || mapView?.mode !== "world") return;
  worldBusy = true;
  try {
    const held = mapView.world?.map;
    const answer = await ctx.api(held ? `worldmap?since=${held.revision}` : "worldmap");
    let map = answer.map || null;
    if (map && map.cells === undefined) map = held && held.revision === map.revision ? { ...map, cells: held.cells } : null;
    // With it the path drawn on the Drive page, to see it among the walls here too.
    mapView.set({ world: { map, pose: answer.pose || null, correction: answer.correction || null },
      route: answer.path?.points?.length ? answer.path : null });
  } catch {
    // The next pass asks again.
  } finally {
    worldBusy = false;
  }
}

async function clearWorld() {
  const ok = await ctx.confirm({
    title: "Clear the world map?",
    body: h("p", {}, "The perception node forgets every wall it has mapped and starts again from where the robot stands. A map saved to file stays until the next save, which the node also does by itself."),
    ok: "Clear map", danger: true });
  if (!ok) return;
  await ctx.act("map/clear").catch(() => {});
  pollWorld();
}

function streams(slow) {
  const ros = ctx.state.fast?.ros || {};
  const rates = ros.rates || {};
  const ages = Object.values(ros.joints || {}).map((j) => j.sensor_age_s).filter((v) => v !== null && v !== undefined);
  const sensorAge = { "/joint_states": ages.length ? Math.max(...ages) : null, "/imu_broadcaster/imu": ros.imu_sensor_age_s };
  const running = ["running", "external"].includes(slow.launch?.state);
  const deadman = ctx.state.fast?.pad?.state?.buttons?.[ctx.state.info.guide.deadman];
  const rows = (ctx.state.info.topics || []).map((topic) => {
    const r = rates[topic.name] || {};
    const fresh = r.age_s !== null && r.age_s !== undefined && r.age_s < 1;
    const gated = topic.while === "deadman";
    const camera = topic.while === "camera";      // published only when the camera was started
    let level = "off";
    if (fresh) level = !topic.expect_hz || r.hz >= 0.8 * topic.expect_hz ? "ok" : "warn";
    else if (running && slow.ros?.manager && !(gated && !deadman) && !camera && topic.name !== "/joy") level = "error";
    const note = gated ? `only while ${ctx.state.info.guide.labels[ctx.state.info.guide.deadman]} is held`
      : camera ? (topic.name === "/local_map" ? "with the camera started, and only while a map is on screen" : "only with the camera started (camera:=true)") : "";
    return h("tr", {},
      h("td", {}, dot(level), " ", h("span", { class: "mono" }, topic.name)),
      h("td", { class: "muted" }, topic.type.split("/").pop()),
      h("td", { class: "mono" }, fresh ? `${hz(r.hz)} Hz` : "—"),
      h("td", { class: "mono muted" }, topic.expect_hz ? `${topic.expect_hz} Hz` : ""),
      h("td", { class: "mono" }, r.age_s === null || r.age_s === undefined ? "never" : age(r.age_s)),
      h("td", { class: "mono" }, fresh && sensorAge[topic.name] !== null && sensorAge[topic.name] !== undefined ? age(sensorAge[topic.name]) : ""),
      h("td", { class: "muted" }, note));
  });
  const link = slow.can_link;
  if (link?.present) {
    rows.push(h("tr", {},
      h("td", {}, dot(link.rx_hz > 0 ? "ok" : link.up ? "warn" : "error"), " ", h("span", { class: "mono" }, slow.can?.interface || "can0")),
      h("td", { class: "muted" }, "CAN frames"),
      h("td", { class: "mono" }, link.rx_hz === undefined ? "—" : `${hz(link.rx_hz)} rx · ${hz(link.tx_hz)} tx`),
      h("td", {}), h("td", {}), h("td", {}),
      h("td", { class: "muted" }, "the whole bus, from the interface counters")));
  }
  replace($("#streams"),
    h("thead", {}, h("tr", {}, ["Stream", "Type", "Rate", "Expected", "Last message", "Sample age", ""].map((t) => h("th", {}, t)))),
    h("tbody", {}, rows));
}

function drives(slow) {
  const fast = ctx.state.fast || {};
  const ros = fast.ros || {};
  const rosJoints = ros.joints_age_s !== null && ros.joints_age_s < 0.5 ? ros.joints || {} : {};
  const canNodes = Object.fromEntries((slow.can?.nodes || []).filter((n) => n.joint).map((n) => [n.joint, n]));
  const dynamic = slow.ros?.dynamic || {};
  $("#drives-source").textContent = slow.can ? `bus: ${slow.can.interface}${slow.can.open ? "" : " (not open)"}` : "";
  const head = h("thead", {}, h("tr", {},
    ["Joint", "Node", "State", "Position", "Velocity", "Effort", "Temp", "Heartbeat", "Encoder", "Sample age", "Error"].map((t) => h("th", {}, t))));
  const body = h("tbody", {}, JOINTS.map((name) => {
    const ros = rosJoints[name];
    const can = canNodes[name] || {};
    const dyn = dynamic[name] || {};
    const position = ros ? ros.position : can.position;
    const velocity = ros ? ros.velocity : can.velocity;
    const heard = can.heartbeat_age_s !== null && can.heartbeat_age_s !== undefined && can.heartbeat_age_s < 1;
    const online = dyn.online !== undefined ? dyn.online > 0.5 : heard;
    const error = can.error_text || (dyn.error > 0 ? "drive error" : "");
    const level = error ? "warn" : online ? "ok" : (slow.can || dyn.online !== undefined ? "error" : "off");
    const rates = can.rates || {};
    const temp = can.temperature ?? dyn.temperature;
    return h("tr", { class: level === "error" ? "row-error" : "" },
      h("td", {}, dot(level), " ", SHORT[name]),
      h("td", { class: "mono" }, can.node ?? "—"),
      h("td", {}, can.axis_state ? badge(can.axis_state, can.axis_state === "closed loop" ? "ok" : "") : "—"),
      h("td", { class: "mono" }, position === undefined ? "—" : `${num(position, 3)} rad`),
      h("td", { class: "mono" }, velocity === undefined ? "—" : num(velocity, 2)),
      h("td", { class: "mono" }, ros ? `${num(ros.effort, 2)} Nm` : "—"),
      h("td", { class: "mono" }, temp === undefined || temp === null ? "—" : `${num(temp, 0)} °C`),
      h("td", { class: "mono" }, can.heartbeat_age_s === undefined ? "—" : heard ? `${hz(rates.heartbeat || 0)} Hz`
        : can.heartbeat_age_s === null ? "never heard" : `silent ${age(can.heartbeat_age_s)}`),
      h("td", { class: "mono" }, rates.encoder ? `${hz(rates.encoder)} Hz` : "—"),
      h("td", { class: "mono" }, ros?.sensor_age_s === null || ros?.sensor_age_s === undefined ? "—" : age(ros.sensor_age_s)),
      h("td", { class: error ? "warn-text" : "muted" }, error || (dyn.saturation_count ? `${dyn.saturation_count} saturations` : "")));
  }));
  replace($("#drives"), head, body);
}

function problems(list) {
  const box = $("#problems");
  if (!list.length) {
    replace(box, h("p", { class: "empty" }, "No warnings or errors."));
    return;
  }
  replace(box, h("table", { class: "problems" }, h("tbody", {}, list.map((p) =>
    h("tr", { class: p.level },
      h("td", { class: "mono muted" }, clock(p.last)),
      h("td", {}, badge(p.level, p.level === "warn" ? "warn" : "error")),
      h("td", { class: "mono muted" }, p.source),
      h("td", { class: "problem-text" }, p.text),
      h("td", { class: "mono muted right" }, p.count > 1 ? `×${p.count}` : ""))))));
}

export function init(context) {
  ctx = context;
  const tools = $("#viewer-tools");
  const toggle = (label, key, initial) => {
    const input = h("input", { type: "checkbox", checked: initial });
    input.addEventListener("change", () => view?.setOptions({ [key]: input.checked }));
    return h("label", { class: "check small" }, input, label);
  };
  replace(tools,
    toggle("IMU attitude", "attitude", true), toggle("Frames", "frames", true), toggle("Links", "skeleton", false), toggle("Map", "map", true),
    h("button", { class: "small", onclick: () => view?.resetView() }, "Reset view"));
  try {
    view = new RobotView($("#viewer"));
    view.load().then((meta) => { ctx.state.model = meta; }).catch((error) => {
      $("#viewer-note").textContent = `3D model: ${error.message}`;
      $("#viewer-note").classList.add("warn");
      view.setOptions({ skeleton: true });
    });
  } catch (error) {
    $("#viewer").append(h("p", { class: "empty" }, `WebGL unavailable: ${error.message}`));
  }
  mapView = new MapView($("#map"), ctx.state.info.perception || {});
  const modes = { robot: "Robot", path: "Path", world: "World" };
  const buttons = Object.entries(modes).map(([mode, label]) => {
    const button = h("button", { class: mode === "robot" ? "on" : "", title: {
      robot: "The robot stays put, heading up: what is ahead of it",
      path: "The odometry's frame stays put, zoomed to the whole path: where the robot has been",
      world: "The map that stays, whole: the walls mapped so far, the robot among them, and what the camera sees now laid over it" }[mode] }, label);
    button.addEventListener("click", () => {
      buttons.forEach((b) => b.classList.toggle("on", b === button));
      mapView.set({ mode });
      for (const entry of document.querySelectorAll("#perception .world-only")) entry.hidden = mode !== "world";
      pollWorld();
    });
    return button;
  });
  // Shown when the perception node keeps a world map (perception()).
  worldButtons = [
    h("button", { class: "small", hidden: true, title: "Write the world map to the perception node's file (world.file) now; it also saves by itself",
      onclick: () => ctx.act("map/save").catch(() => {}) }, "Save map"),
    h("button", { class: "small", hidden: true, title: "Forget the world map and start mapping again from here", onclick: clearWorld }, "Clear map")];
  replace($("#map-tools"), h("div", { class: "seg" }, buttons),
    h("button", { class: "small", title: "Forget the path drawn so far", onclick: () => {
      trail.points = [];
      trail.travelled = 0;
      mapView.set({ trail: trail.points });
    } }, "Clear path"), worldButtons);
  assistButtons = Object.fromEntries(Object.entries(ASSIST).map(([mode, label]) => {
    const button = h("button", { disabled: true, title: {
      off: "The command goes out as the sticks give it",
      slow: "The forward speed is limited so the robot stops short of an obstacle in its track",
      avoid: "As Slow down, and while you push forward the robot steers to the heading with the most room" }[mode] }, label);
    button.addEventListener("click", () => ctx.act("assist", { mode }).catch(() => {}));
    return [mode, button];
  }));
  replace($("#assist-modes"), Object.values(assistButtons));
  tuningInputs = {};
  replace($("#assist-tuning"), TUNING.flatMap(({ key, label, min, max, step, title }) => {
    const input = h("input", { type: "range", min, max, step, value: min, disabled: true, id: `assist-${key}`, title });
    const output = h("output", {}, "—");
    input.addEventListener("input", () => { output.textContent = `${Number(input.value).toFixed(2)} m`; });
    input.addEventListener("change", () => {
      input.heldUntil = Date.now() + 1500;
      input.blur();
      ctx.act("assist", { [key]: Number(input.value) }).catch(() => { input.heldUntil = 0; });
    });
    tuningInputs[key] = { input, output };
    return [h("label", { for: `assist-${key}`, title }, label), input, output];
  }));
  cliffBox = h("input", { type: "checkbox", disabled: true });
  cliffBox.addEventListener("change", () => {
    cliffBox.heldUntil = Date.now() + 1500;
    ctx.act("assist", { cliff: cliffBox.checked }).catch(() => { cliffBox.heldUntil = 0; });
  });
  $("#assist-tuning").insertBefore(h("label", { class: "check", title: "In every mode, Off too: the robot stops Cliff stop short of the edge of a drop in its track (a stair down, a kerb, a table's edge)." },
    cliffBox, "Cliff guard: stop before a drop"), $("#assist-cliff_stop_m").previousSibling);
  setInterval(pollMap, 400);
  setInterval(pollWorld, 2000);
  camera.init(ctx);
  $("#problems-clear").addEventListener("click", () => ctx.act("problems/clear", {}, false));
  ctx.on("fast", onFast);
  ctx.on("slow", onSlow);
}

export function show() {
  visible = true;
  camera.show();
  view?.setVisible(true);
}

export function hide() {
  visible = false;
  camera.hide();
  view?.setVisible(false);
}
