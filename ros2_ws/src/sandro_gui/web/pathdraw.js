// The Drive page's Path mode: the world map, a line drawn on it with a finger, and a
// button that drives it for as long as it is held (sandro_gui/pathdrive.py). The panel
// moves the left stick, so holding the button is holding L1 like touching a stick: this
// module only says that its button is held, and drive.js posts it with its own client,
// speed and loop (the `link` it hands in), so the two never post against each other.

import { $, h, replace, badge, num } from "./util.js";
import { MapView, worldPose } from "./mapview.js";

const THIN_M = 0.03;           // a drawn point every 3 cm: the panel resamples to 5
const THIN_PX = 2;             // and none closer than this on the screen, for a map zoomed far out
const NEAR_M = 5;              // the map shows this much around the robot, unless the whole is asked for

let ctx, link, view = null, visible = false;
let drawing = false;           // Draw is on: a finger on the map draws
let stroke = null;             // { pointer, points, last: [px, py], tip: [x, y] } while a finger is down
let whole = false;             // the whole map instead of the robot's surroundings
let held = false, heldSince = 0;   // the drive button is held, and since when
let busy = false;              // a path is on its way to the panel
let refusal = null;            // why the panel did not take the last one
let worldBusy = false, asked = false;   // asked: the panel has said once whether there is a map

export const holding = () => held;
// There is a map to draw on (for the page's own status line).
export const available = () => !!view && missing(ctx.state.fast || {}) === null;

// drive.js lets everything go (page hidden, blur, another tab of the panel): the button too.
export function release() {
  held = false;
  $("#path-hold").classList.remove("held");
  endStroke(false);
}

// The world map, asked for every 2 s while it shows and at once when the path changed:
// with it the pose, the correction and the path's points.
async function pollWorld() {
  if (!visible || document.hidden || worldBusy) return;
  worldBusy = true;
  try {
    const had = view.world?.map;
    const answer = await ctx.api(had ? `worldmap?since=${had.revision}` : "worldmap");
    let map = answer.map || null;
    if (map && map.cells === undefined) map = had && had.revision === map.revision ? { ...map, cells: had.cells } : null;
    view.set({ world: { map, pose: answer.pose || null, correction: answer.correction || null },
      route: answer.path?.points?.length ? answer.path : null });
  } catch {
    // The next pass asks again.
  } finally {
    worldBusy = false;
    render();
  }
}

// Drawing ------------------------------------------------------------------

function point(event) {
  // From the corner of what is drawn on: inside the canvas's border.
  const box = view.canvas.getBoundingClientRect();
  return [event.clientX - box.left - view.canvas.clientLeft, event.clientY - box.top - view.canvas.clientTop];
}

function extend(event) {
  const [px, py] = point(event);
  const [x, y] = view.toMap(px, py);
  stroke.tip = [x, y];
  const last = stroke.points[stroke.points.length - 1];
  if (last && (Math.hypot(x - last[0], y - last[1]) < THIN_M
    || Math.hypot(px - stroke.last[0], py - stroke.last[1]) < THIN_PX)) return;
  stroke.points.push([x, y]);
  stroke.last = [px, py];
  view.set({ stroke: stroke.points });
}

function endStroke(send) {
  if (!stroke) return;
  const points = stroke.points;
  // Where the finger left is the end, however close to the last point kept.
  const last = points[points.length - 1];
  if (Math.hypot(stroke.tip[0] - last[0], stroke.tip[1] - last[1]) > 1e-3) points.push(stroke.tip);
  stroke = null;
  view.freeze(false);
  view.set({ stroke: null });
  if (send) setPath(points);
}

async function setPath(points) {
  busy = true;
  refusal = null;
  render();
  try {
    const answer = await ctx.api("path/set", { points: points.map(([x, y]) => [Number(x.toFixed(3)), Number(y.toFixed(3))]) });
    view.set({ route: answer.path });
    // One line per Draw: the next touch of the map scrolls the page again instead of
    // replacing the path under a thumb on its way to the button.
    drawing = false;
  } catch (error) {
    refusal = error.message;
  } finally {
    busy = false;
    render();
  }
}

async function clearPath() {
  refusal = null;
  try {
    await ctx.api("path/clear", {});
    view.set({ route: null });
  } catch (error) {
    refusal = error.message;
  }
  render();
}

function canvasEvents(canvas) {
  canvas.addEventListener("pointerdown", (event) => {
    if (!drawing || stroke || busy) return;
    event.preventDefault();
    canvas.setPointerCapture(event.pointerId);
    refusal = null;
    view.freeze(true);
    stroke = { pointer: event.pointerId, points: [], last: [0, 0], tip: null };
    extend(event);
    render();
  });
  canvas.addEventListener("pointermove", (event) => {
    if (!stroke || event.pointerId !== stroke.pointer) return;
    // Every sample the browser merged into this event: a fast finger keeps its curve.
    const samples = event.getCoalescedEvents?.() || [];
    for (const sample of samples.length ? samples : [event]) extend(sample);
  });
  const up = (event) => {
    if (stroke && event.pointerId === stroke.pointer) endStroke(event.type === "pointerup");
  };
  canvas.addEventListener("pointerup", up);
  canvas.addEventListener("pointercancel", up);
  canvas.addEventListener("lostpointercapture", up);
  // With Draw on the finger belongs to the line: no scroll starts under it (the canvas's
  // touch-action, style.css), no long-press menu, no selection.
  canvas.addEventListener("touchmove", (event) => { if (drawing) event.preventDefault(); }, { passive: false });
  canvas.addEventListener("contextmenu", (event) => { if (drawing) event.preventDefault(); });
}

// Driving ------------------------------------------------------------------

// Held like a routine's button: never `disabled`, which could swallow the release of a
// finger that is already down; a button that cannot drive ignores the press instead.
function holdButton(button) {
  button.addEventListener("pointerdown", (event) => {
    event.preventDefault();
    if (held || button.classList.contains("off")) return;
    button.setPointerCapture(event.pointerId);
    held = true;
    heldSince = performance.now();
    refusal = null;
    button.classList.add("held");
    link.post();
    render();
  });
  const up = () => {
    if (!held) return;
    held = false;
    button.classList.remove("held");
    link.letGo();
    render();
  };
  button.addEventListener("pointerup", up);
  button.addEventListener("pointercancel", up);
  button.addEventListener("lostpointercapture", up);
  button.addEventListener("contextmenu", (event) => event.preventDefault());
}

// What the page shows ---------------------------------------------------------

// Why nothing can be drawn, or null: the path is metres of the world map, driven by where
// the perception node finds the robot in it.
function missing(fast) {
  if (!fast.touch || !fast.path) return "Driving a path is not available: the panel has no ROS, or its ROS side cannot tell where the robot is in the map.";
  const world = view.world;
  if (world?.map && world.pose) return null;
  if (!asked) return "Reading the world map…";
  return world?.pose
    ? "Drawing a path needs the world map, and the perception node has not published one yet: drive the robot a little so the camera sees the room."
    : "Drawing a path needs the world map and the robot's place in it: start the stack with Depth camera ticked on the Run page (a perception node that keeps a world map), then draw here.";
}

export function render() {
  if (!visible || !view) return;
  const fast = ctx.state.fast || {};
  const path = fast.path, touch = fast.touch;
  const need = missing(fast);
  $("#path-need").hidden = !need;
  $("#path-need").textContent = need || "";
  $("#path-controls").hidden = !!need;
  if (need) {
    // Nothing to hold on to: a button that went away under a finger lets go.
    if (held) link.drop();
    drawing = false;
    return;
  }
  const mine = touch.path && touch.client === link.client;
  const other = touch.driving && touch.client !== link.client;
  // As the sticks say it: what the panel refused, or no answer for half a second.
  const error = !held ? null : link.error()
    || (performance.now() - Math.max(link.lastOk(), heldSince) > 500 ? "link lost: the robot has stopped" : null);
  const progress = path.length_m > 0 ? h("span", { class: "mono" }, `${num(path.done_m, 1)} / ${num(path.length_m, 1)} m`) : null;
  const found = view.world.pose.localized;
  replace($("#path-status"),
    refusal ? badge(refusal, "error")
      : error ? badge(error, "error")
        : busy ? badge("sending the path…", "info")
          : stroke ? badge("drawing: lift the finger at the end", "info")
            : path.state === "idle" ? badge(drawing ? "draw a line on the map, from the robot" : "no path: switch Draw on", "info")
              : path.state === "stopped" ? [badge("stopped", "warn"), progress]
                : path.state === "done" ? [badge(held ? "done: let go" : "done", "ok"), progress]
                  : path.state === "driving" ? [badge(mine ? "driving" : "driven from another browser", mine ? "ok" : "warn"), progress]
                    : [badge(drawing ? "ready: a new line replaces it" : "ready", "info"), progress],
    path.state === "stopped" && path.reason ? h("span", { class: "path-reason" }, path.reason) : null,
    !found && path.state !== "stopped" ? h("span", { class: "path-reason" }, "The map has not found the robot yet: it will not drive until it has.") : null,
    other && !held ? h("span", { class: "muted" }, "another browser is driving") : null);
  const draw = $("#path-draw");
  draw.classList.toggle("on", drawing);
  draw.textContent = drawing ? "Drawing: on" : "Draw";
  view.canvas.classList.toggle("drawing", drawing);
  $("#path-zoom").textContent = whole ? "Near robot" : "Whole map";
  $("#path-clear").disabled = path.state === "idle" || busy;
  // Nothing to drive without a path, and a driven one is over: a new line starts another.
  const off = !held && (path.state === "idle" || path.state === "done");
  const button = $("#path-hold");
  button.classList.toggle("off", off);
  $("#path-hold-label").textContent = path.state === "idle" ? "Draw a path to drive"
    : path.state === "done" ? (held ? "Done: let go" : "Done: draw the next path")
      : !held ? "Hold to drive"
        : error ? "Not driving: let go"
          : path.state === "stopped" ? "Stopped: let go" : "Driving: let go to stop";
  button.querySelector(".routine-bar").style.width = path.length_m > 0 && path.state !== "idle"
    ? `${Math.min(100, 100 * path.done_m / path.length_m)}%` : "0";
}

function onFast(fast) {
  if (!visible || !view) return;
  const path = fast.path;
  // How far it is driven comes with every state; the points come with the world map,
  // asked for again when the panel holds another path than the one drawn here.
  const had = view.route;
  if (had && path && path.revision === had.revision) view.route = { ...had, done_m: path.done_m, target: path.target };
  else if (!busy && (had || path?.length_m > 0)) pollWorld();
  view.set({ odom: fast.ros?.odom || null });
  render();
}

function onSlow(slow) {
  if (!visible || !view) return;
  // The pose and the correction twice a second, between two requests for the map.
  const told = worldPose(slow.ros?.diagnostics?.height_profile?.values);
  if (told) view.set({ world: { map: view.world?.map || null, ...told } });
}

export function init(context, driveLink) {
  ctx = context;
  link = driveLink;
  view = new MapView($("#path-map"), ctx.state.info.perception || {});
  view.mode = "world";
  canvasEvents(view.canvas);
  holdButton($("#path-hold"));
  $("#path-draw").addEventListener("click", () => {
    drawing = !drawing;
    refusal = null;
    if (!drawing) endStroke(false);
    render();
  });
  $("#path-clear").addEventListener("click", clearPath);
  whole = localStorage.getItem("path-whole") === "1";
  view.near = whole ? null : NEAR_M;
  $("#path-zoom").addEventListener("click", () => {
    if (stroke) return;
    whole = !whole;
    localStorage.setItem("path-whole", whole ? "1" : "0");
    view.set({ near: whole ? null : NEAR_M });
    render();
  });
  setInterval(pollWorld, 2000);
  ctx.on("fast", onFast);
  ctx.on("slow", onSlow);
}

export function show() {
  visible = true;
  // "Reading…" until the first answer says whether there is a map at all.
  pollWorld().then(() => { asked = true; render(); });
  render();
}

export function hide() {
  visible = false;
  drawing = false;
  endStroke(false);
}
