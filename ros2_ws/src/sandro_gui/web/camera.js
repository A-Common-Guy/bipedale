// The Overview's camera preview: the Pi camera on the robot, as MJPEG from
// /api/camera.mjpg. The robot runs the sensor only while a picture is asked for,
// so the stream is opened only while the preview is switched on, the Overview is
// the page shown and the tab is visible; switching it off closes the connection.

import { $, h, num, replace } from "./util.js";

const KEY = "sandro.camera";
let ctx = null, wanted = false, pageShown = false, turn = 0;
let image = null, button = null, retry = null, started = 0;

function load() {
  try {
    const saved = JSON.parse(localStorage.getItem(KEY) || "{}");
    wanted = saved.on === true;
    turn = [0, 90, 180, 270].includes(saved.turn) ? saved.turn : 0;
  } catch { /* a private window: nothing is remembered */ }
}

function save() {
  try {
    localStorage.setItem(KEY, JSON.stringify({ on: wanted, turn }));
  } catch { /* as above */ }
}

function note(text, warn = false) {
  const el = $("#camera-note");
  el.textContent = text;
  el.hidden = !text;
  el.classList.toggle("warn", warn);
}

function applyTurn() {
  const frame = $("#camera-view .camera-frame");
  if (!frame || !image) return;
  frame.classList.toggle("turned", turn % 180 !== 0);
  image.style.transform = turn ? `rotate(${turn}deg)` : "";
}

function close() {
  clearTimeout(retry);
  retry = null;
  if (image) {
    image.onerror = image.onload = null;
    image.src = "";          // ends the request: the robot stops the sensor a few seconds later
    image.remove();
    image = null;
  }
  $("#camera-view").hidden = true;
  $("#camera-state").textContent = "";
}

async function failed() {
  close();
  let reason = "no answer from the panel";
  try {
    const answer = await fetch("/api/camera.jpg");
    if (answer.ok) reason = null;
    else reason = (await answer.json()).error || reason;
  } catch { /* the panel is away: the banner says so */ }
  if (!wanted || !pageShown || document.hidden || image) return;
  if (reason === null) return open();
  note(`No picture: ${reason}. Trying again every few seconds.`, true);
  retry = setTimeout(open, 5000);
}

function open() {
  clearTimeout(retry);
  retry = null;
  if (image || !wanted || !pageShown || document.hidden) return;
  note("Starting the camera…");
  started = Date.now();
  image = h("img", { alt: "The robot's camera" });
  image.onload = () => {
    note("");
    $("#camera-view").hidden = false;
  };
  image.onerror = failed;
  replace($("#camera-view"), h("div", { class: "camera-frame" }, image));
  applyTurn();
  image.src = `/api/camera.mjpg?t=${started}`;
}

function update() {
  button.textContent = wanted ? "Hide" : "Show";
  button.classList.toggle("on", wanted);
  if (wanted && pageShown && !document.hidden) open();
  else {
    close();
    note(wanted ? "" : "Off. Show starts the Pi camera on the robot and streams a small picture; "
      + "it runs only while this preview is on screen, at low priority and away from the control loop's core.");
  }
}

async function rate() {
  if (!image || document.hidden) return;
  try {
    const status = await ctx.api("camera");
    if (image) $("#camera-state").textContent = status.fps ? `${num(status.fps, 1)} pictures/s` : "";
  } catch { /* shown again with the next answer */ }
}

// Who in the picture is "me": the robot's recognition service (sandro_gui/who.py).
// Its boxes and scores are drawn into the preview itself.
async function who(verb) {
  try {
    await ctx.act(`who/${verb}`, {});
    if (verb !== "off" && !wanted) { wanted = true; save(); update(); }   // what it sees is in the picture
  } catch { /* the banner says why */ }
}

export function tick(slow) {
  const state = slow?.who, row = $("#who-row");
  if (!row) return;
  row.hidden = !state;
  if (!state) return;
  const [toggle, enrol, forget, only] = row.querySelectorAll("button");
  // Follow's own setting (joy_teleop, sandro_bringup/assist.py): known only while the stack runs.
  const assist = ctx.state.fast?.ros?.assist || null;
  only.disabled = !assist;
  only.classList.toggle("on", !!assist?.follow_me_only);
  only.textContent = assist?.follow_me_only ? "Follow: only me" : "Follow: anybody";
  toggle.textContent = state.on ? "Recognition on" : "Recognise me";
  toggle.classList.toggle("on", !!state.on);
  enrol.disabled = !state.available || !!state.enrolling;
  forget.disabled = !state.available || !state.enrolled;
  const status = $("#who-status");
  let text, warn = false;
  if (!state.available) [text, warn] = [state.error || "The recognition service does not answer.", true];
  else if (state.error) [text, warn] = [state.error, true];
  else if (state.enrolling) text = "Enrolling: stand in the picture and turn around once…";
  else if (!state.enrolled) text = "Nobody enrolled. Stand in the picture, alone, and press Enrol me.";
  else if (!state.enabled) text = "Enrolled. Switch the recognition on to look for you.";
  else {
    const people = state.people || [], me = people.find((p) => p.me);
    const best = people.reduce((a, p) => Math.max(a, p.score ?? 0), 0);
    text = me ? `That is you (score ${num(me.score, 2)}, ${people.length} in view).`
      : people.length ? `${people.length} in view, none clearly you (best ${num(best, 2)}, needs ${num(state.accept, 2)}).`
        : "Nobody in view.";
    text += ` ${num(state.hz, 1)} pictures/s.`;
  }
  status.textContent = text;
  status.className = warn ? "small warn" : "small muted";
}

export function init(context) {
  ctx = context;
  if (!ctx.state.info.camera) return;
  load();
  $("#camera-panel").hidden = false;
  button = h("button", { class: "small", title: "Start or stop the preview of the robot's camera",
    onclick: () => { wanted = !wanted; save(); update(); } }, "Show");
  replace($("#camera-tools"), button,
    h("button", { class: "small", title: "Turn the picture a quarter, for a camera mounted on its side",
      onclick: () => { turn = (turn + 90) % 360; save(); applyTurn(); } }, "Rotate"));
  $("#camera-panel").append(h("div", { id: "who-row", class: "who-row", hidden: true },
    h("div", { class: "tools" },
      h("button", { class: "small", title: "Look for the person enrolled among the people in the picture. Costs about one processor core on the robot while it is on.",
        onclick: (event) => who(event.currentTarget.classList.contains("on") ? "off" : "on") }, "Recognise me"),
      h("button", { class: "small", title: "The next four seconds of the largest person in the picture become \"me\": stand in view, alone, and turn around once",
        onclick: () => who("enrol") }, "Enrol me"),
      h("button", { class: "small", title: "Forget the person enrolled", onclick: () => who("forget") }, "Forget"),
      h("button", { class: "small", title: "Follow (L1 + R1, or Follow on the Drive page) drives after what the depth camera tracks. With only me, it stands unless the recognition has seen you in the last two seconds; the recognition must be on.",
        onclick: (event) => ctx.act("assist", { follow_me_only: !event.currentTarget.classList.contains("on") }).catch(() => {}) }, "Follow: anybody")),
    h("span", { id: "who-status", class: "small muted" })));
  document.addEventListener("visibilitychange", update);
  setInterval(rate, 2000);
  update();
}

export function show() {
  pageShown = true;
  if (button) update();
}

export function hide() {
  pageShown = false;
  if (button) update();
}
