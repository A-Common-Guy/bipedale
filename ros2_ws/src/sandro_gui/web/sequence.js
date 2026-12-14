// Start and Recover (sandro_gui/sequence.py) for the Drive and the Run page: the two buttons,
// their one confirmation, the policy Start ends in, and the job while it runs. The job comes
// with the slow snapshot, so nothing is asked of the robot between a press and its result.

import { h, replace, dot, badge, SHORT } from "./util.js";

const DONE_SHOWN_S = 6;            // a finished job stays this long, then the buttons are back
const LATCH = 0x104000;            // the E-stop and watchdog bits: a latch, not a fault
let ctx;
const mounts = [];
let pending = null;                // the job a press started, until the snapshot has it
let posting = null;                // "start" or "recover" while its request is on its way
const dismissed = new Set();       // failed jobs put away here, by their start time

// What Recover is for, as far as the snapshot tells: a drive that reports an error on the
// bus, drives that dropped out after an E-stop, a controller that fell. Each is a sentence.
export function trouble(slow) {
  const out = [];
  const nodes = (slow.can?.nodes || []).filter((n) => n.joint && (n.axis_error || n.fault_flags));
  const faulted = nodes.filter((n) => (n.axis_error & ~LATCH) || n.fault_flags);
  if (faulted.length) {
    const codes = [...new Set(faulted.map((n) => n.error_text))];
    const names = faulted.length === nodes.length && faulted.length > 3 ? `${faulted.length} drives`
      : faulted.map((n) => SHORT[n.joint] || n.joint).join(", ");
    out.push(`Drive fault: ${names} (${codes.join("; ")})`);
  }
  if (slow.session?.estopped) out.push("E-stopped: the drives are not armed");
  else if (nodes.length && !faulted.length) out.push(`E-stop latch on ${nodes.length} drive${nodes.length === 1 ? "" : "s"}`);
  for (const c of slow.ros?.controllers || []) {
    if (c.owns_commands && c.fault) out.push(`${c.name} ${c.fault.state}: ${c.fault.text}`);
  }
  return out;
}

// The angle between the body's up and the world's, as sequence.py's tilt_of.
function tilt(q) {
  return Math.acos(Math.max(-1, Math.min(1, 1 - 2 * (q[0] * q[0] + q[1] * q[1]))));
}

// What a press will do with the robot as it is now, in the sequence's own order of cases.
function plan(kind, slow, fast) {
  const { default: target, stand_up: standUp } = slow.sequence;
  const limits = ctx.state.info.start || { upright_rad: 0.35, lying_rad: 0.9 };
  const running = (slow.ros?.controllers || []).filter((c) => c.owns_commands);
  const fallen = running.filter((c) => c.fault);
  const healthy = running.filter((c) => !c.fault).map((c) => c.name);
  const imu = fast?.ros?.imu, age = fast?.ros?.imu_age_s;
  const angle = imu && age !== null && age !== undefined && age < 1 ? tilt(imu.q) : null;
  const degrees = angle === null ? "" : ` (tilt ${Math.round(angle * 180 / Math.PI)}°)`;
  const lines = [];
  // Recover stops whatever runs; Start only what fell.
  let names = healthy;
  if (kind === "recover") {
    names = [];
    lines.push(healthy.length ? `${healthy.join(", ")} is balancing the robot: Recover stops it and the robot falls.`
      : "The controllers are stopped.");
    lines.push("Each faulted drive is read and cleared, and rebooted if it keeps its fault; a hot drive or an encoder fault is left alone.");
  } else if (fallen.length) {
    lines.push(`${fallen.map((c) => c.name).join(", ")} ${fallen[0].fault.state}: it is stopped first.`);
  }
  if (kind === "recover" && healthy.length) {
    lines.push(`Then Sandro starts as it lies: lying, it stands up with ${standUp} and hands over to ${target}; held upright, ${target} starts at once.`);
  } else if (names.includes(target)) {
    lines.push(`${target} is already running: nothing changes.`);
  } else if (angle === null) {
    lines.push("There is no fresh IMU reading, so nothing will be armed: is the stack running?");
  } else if (names.includes(standUp)) {
    lines.push(`${standUp} is running: once Sandro is up and still, ${target} takes over.`);
  } else if (names.length) {
    lines.push(angle <= limits.upright_rad ? `${target} takes over from ${names[0]} in one switch.`
      : `${names[0]} is running and Sandro is not upright${degrees}: nothing will be switched. Stop it first.`);
  } else if (angle <= limits.upright_rad) {
    lines.push(`Sandro is upright${degrees}: it arms and ${target} starts at once. Hold it until it balances.`);
  } else if (angle < limits.lying_rad) {
    lines.push(`Sandro is neither lying nor upright${degrees}: nothing will be armed. Lay it down or hold it up.`);
  } else {
    lines.push(`Sandro is lying${degrees}: it arms, stands up with ${standUp} and hands over to ${target} once up and still.`);
  }
  lines.push("Keep clear and keep E-STOP in reach.");
  return lines;
}

async function go(kind) {
  const slow = ctx.state.slow;
  if (!slow?.sequence) return;
  const ok = await ctx.confirm({
    title: kind === "start" ? "Start Sandro?" : "Recover Sandro?",
    body: h("div", { class: "seq-plan" }, plan(kind, slow, ctx.state.fast).map((line) => h("p", {}, line))),
    ok: kind === "start" ? "Start" : "Recover", danger: true,
  });
  if (!ok) return;
  posting = kind;
  render();
  try {
    // No toast for the start: the job is on the page. A refusal is toasted by act.
    pending = (await ctx.act(`sequence/${kind}`, { confirmed: true }, false)).job;
  } catch {
    // said in the toast
  } finally {
    posting = null;
    render();
  }
}

async function setDefault(controller) {
  try {
    await ctx.act("sequence/default", { controller });
  } catch {
    // The select goes back to what the robot has.
    for (const mount of mounts) mount.key = null;
    render();
  }
}

// The job to show: the one a press just started until the snapshot has caught up with it.
function current(slow) {
  const job = slow.sequence.job;
  if (pending && job && job.started >= pending.started) pending = null;
  return pending || job;
}

function jobView(job) {
  const verb = job.kind === "recover" ? "Recovering" : "Starting";
  const earlier = job.steps.slice(0, job.state === "running" ? -1 : undefined);
  const steps = earlier.length ? h("ol", { class: "seq-steps" }, earlier.map((step) => h("li", {}, step))) : null;
  if (job.state === "running") {
    return [
      h("div", { class: "seq-now" }, badge(verb, "info"), h("span", { class: "seq-step" }, job.step || "…"), h("span", { class: "seq-spin" })),
      steps,
      h("button", { class: "danger seq-stop", onclick: () => ctx.act("sequence/stop", {}).catch(() => {}) }, "Stop sequence"),
    ];
  }
  if (job.state === "done") {
    return [h("div", { class: "seq-now" }, dot("ok"), h("span", { class: "seq-step" }, `${job.kind === "recover" ? "Recovered" : "Started"}: ${job.step}`))];
  }
  return [
    h("div", { class: "seq-now seq-ended" }, dot(job.state === "failed" ? "error" : "warn"),
      h("span", { class: "seq-step" }, h("strong", {}, `${job.kind === "recover" ? "Recover" : "Start"} ${job.state}. `), job.error || "")),
    steps ? h("details", { class: "seq-before" }, h("summary", {}, `${earlier.length} step${earlier.length === 1 ? "" : "s"} before that`), steps) : null,
  ];
}

function demoRow() {
  const act = (path, body, label) => h("button", { class: "link", onclick: () => ctx.act(path, body).catch(() => {}) }, label);
  return h("div", { class: "seq-demo small muted" }, "Demo robot: ",
    act("demo/pose", { pose: "lying" }, "lay it down"), act("demo/pose", { pose: "upright" }, "hold it upright"),
    act("demo/fault", { kind: "hop" }, "drive fault"), act("demo/fault", { kind: "stuck" }, "fault that needs a reboot"),
    act("demo/fault", { kind: "hot" }, "hot drive"));
}

function draw(mount, slow) {
  const { box, large } = mount;
  const sequence = slow.sequence;
  box.hidden = !sequence;
  if (!sequence) return;
  const job = current(slow);
  const running = job?.state === "running";
  // Server time on both sides: a done job leaves by the snapshot's clock, not the phone's.
  const done = job?.state === "done" && slow.t - (job.ended || slow.t) < DONE_SHOWN_S;
  const ended = job && ["failed", "stopped"].includes(job.state) && !dismissed.has(job.started);
  const why = trouble(slow);
  const live = ["running", "external"].includes(slow.launch?.state);
  const key = JSON.stringify([job && [job.started, job.state, job.step, job.steps.length, job.error], done, ended, why, live,
    slow.launch?.state, slow.busy, posting, sequence.default, sequence.choices]);
  if (key === mount.key) return;
  mount.key = key;
  box.className = `seq${large ? " large" : ""}`;
  if (running) {
    replace(box, jobView(job));
    return;
  }
  const blocked = !live ? (slow.launch?.state === "starting" ? "The stack is still starting." : "The stack is not running: start it on the Run page first.")
    : slow.busy ? `${slow.busy}…` : null;
  const off = !!blocked || !!posting;
  const start = h("button", { class: `seq-start ${why.length ? "" : "primary"}${posting === "start" ? " busy" : ""}`, disabled: off,
    onclick: () => go("start") }, "Start");
  const recover = h("button", { class: `seq-recover${why.length ? " wanted" : ""}${posting === "recover" ? " busy" : ""}`, disabled: off,
    title: "Stop the controllers, read and clear the drives' faults (a reboot for a drive that keeps one), then start",
    onclick: () => go("recover") }, "Recover");
  const choices = sequence.choices.includes(sequence.default) ? sequence.choices : [sequence.default, ...sequence.choices];
  const select = h("select", { disabled: !!slow.busy, onchange: (e) => setDefault(e.target.value) },
    choices.map((name) => h("option", { value: name, selected: name === sequence.default }, name)));
  replace(box,
    why.length ? h("div", { class: "seq-why" }, dot("error"), h("span", {}, why.join(" · "))) : null,
    done ? jobView(job) : null,
    ended ? [jobView(job), h("button", { class: "link seq-dismiss", onclick: () => { dismissed.add(job.started); render(); } }, "dismiss")] : null,
    h("div", { class: "seq-row" }, why.length ? [recover, start] : [start, recover]),
    h("label", { class: "seq-default" }, h("span", {}, "Start ends in"), select),
    blocked ? h("div", { class: "seq-note small muted" }, blocked) : null,
    ctx.state.info.demo ? demoRow() : null);
}

function render() {
  const slow = ctx?.state.slow;
  if (!slow) return;
  for (const mount of mounts) draw(mount, slow);
}

// The control in `box`, kept current from here on. `large`: the phone's size, for the Drive page.
export function mount(box, { large = false } = {}) {
  mounts.push({ box, large, key: null });
  render();
}

export function init(context) {
  ctx = context;
  ctx.on("slow", render);
}
