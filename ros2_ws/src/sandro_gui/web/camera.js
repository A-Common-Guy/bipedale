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
