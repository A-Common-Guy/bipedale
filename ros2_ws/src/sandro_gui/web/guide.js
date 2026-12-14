// Guide: the start-up procedure and every gamepad combination, from teleop.yaml.

import { $, h, replace } from "./util.js";
import { padSvg, highlight } from "./pad.js";

const STEPS = [
  ["Power and secure", "Robot lifted or on its stand, drives powered, the power cut-off in reach. The Pi starts the panel by itself: open http://<pi>:8080."],
  ["Bus and drives", "Overview: CAN bus error-active at 1 Mbit/s and Drives 6/6 heard, before anything is launched. A silent drive shows its node and how long it has been quiet. Error 0x104000 is the E-stop latch, which arming clears; any other code must be inspected."],
  ["Gamepad", "Press PS: the Gamepad check turns green with the battery level. A new pad is paired on the Gamepad page."],
  ["Start the stack", "Run: pick the controller to preload, gamepad teleop ticked, Start stack. One launch serves the session: the drives come up configured but not armed and the controller is loaded. The Stack check reads starting until everything is there, then drives not armed. Overview: joint states at 300 Hz, the IMU fresh, and the 3D legs following when you move a leg by hand."],
  ["Arm and start", "Hold the robot upright (lay it down for rl_stand_up, which stands up by itself), then Run, Arm and start, and confirm. The first arm of a launch also asks you to tick that the robot is secured. Arm and Start can be separate steps: armed with no controller, the drives hold zero torque. Or one button, on the Drive and the Run page: Start arms and, with the robot lying, stands it up with the stand-up policy and hands over to the default policy once it is up and still; held upright, the default policy starts at once. The policy it ends in is chosen beside the button."],
  ["Drive", "Hold L1 and use the sticks (table below). Watch the Run page's diagnostics for saturation."],
  ["Draw a path (optional)", "Drive page, Path: the world map takes the sticks' place. Draw, drag a finger over the map from the robot to where it should go, then keep Hold to drive pressed: the panel moves the left stick along the line and stops at its end. Lifting the finger stops the robot, and so does E-STOP; the drive assist and the cliff guard still act, because it is only the stick that moves. It needs the stack started with Depth camera and the robot found in the map: with a map loaded from file, drive around by hand first until the map stops saying it is finding the robot."],
  ["Stop", "E-STOP in the header or L2 + R2 for an immediate stop. Run, Stop for a normal shutdown: one SIGINT, the drives go idle and the deadman off before the launch exits."],
  ["IMU alone (optional)", "Diagnostic: Run, Advanced, Launch IMU check, Start IMU check; no drive plugin is loaded. The IMU page should read about 240 new samples per second, tilt near 0° on a level floor, and positive pitch when the robot tips forward. Stop it before starting the stack."],
];

const TROUBLE = [
  ["A drive is silent", "Its heartbeat age grows in the Drives table. Check that drive's CAN cable and power; the rest of the bus keeps working. Arming refuses while any drive is missing."],
  ["CAN bus-off or error-passive", "Bit rate or sample point mismatch, a missing terminator, or a drive powered down mid-run. can0.service configures 1 Mbit/s at boot; the bus error counters are in the CAN check."],
  ["IMU stale or IMU FAULT in the log", "Run the IMU check (Run, Advanced) with the drives off. Over SPI6: INT on GPIO25, RST on GPIO24, P0 and P1 tied high (deploy/pi/README.md)."],
  ["The stack stays starting", "The Run page lists what it still waits for. Controller manager died means ros2_control_node exited (the Run log says why, usually a drive that refused to configure): Stop, then Start again."],
  ["Arm refused", "The message names each drive, its axis error and whether it is clearable. The E-stop and watchdog bits clear on arming, or with Clear drive errors; any other bit is a drive fault, named in the message: Recover (Drive or Run page) reads what the drive reports, clears it, reboots a drive that keeps it, and starts the robot again. It leaves a hot drive (let it cool) and an encoder fault (check the drive) alone, and silent drives mean the motor supply is off. A MIT frame bias above 0.2 rad means a drive zero is off."],
  ["A controller shows fallen", "It cut the drives after a fall or an oscillation and stays latched. Start or Recover stops it and starts the robot again as it lies: lying, through the stand-up policy. Or put the robot upright (lying for rl_stand_up) and Restart it on the Run page."],
  ["A drive faulted after a hop", "A landing can push the supply over the drives' limit, and every drive drops out with a fault. Recover names it and clears it; the motor supply does not need switching off. If a drive keeps its fault after the clear and the reboot, Recover says so: then switch the supply off and on and look at that drive."],
  ["A drawn path stops or is refused", "The line under the Drive page's map says why. No fresh pose: the odometry is not running. The map has not found the robot yet: drive it around by hand. The robot is too far from the path: it was carried or the map jumped, draw a new one from where it stands. A gamepad is connected, or another browser is driving: one source drives at a time. No map at all: start the stack with Depth camera ticked."],
  ["Gamepad does not connect", "Gamepad page: unblock the radio if rfkill blocks it, scan, and pair while the scan runs. Once paired, PS reconnects it."],
  ["A policy oscillates", "The RL controllers cut the drives on a 5-15 Hz oscillation (RL_OSCILLATION in the log) and show fallen. Restart the controller from a calmer pose; check the leg zeros if it repeats."],
];

function keys(entry, labels) {
  const chips = entry.keys.map((k) => h("kbd", {}, labels[k] || k));
  const joined = [];
  chips.forEach((chip, i) => { if (i) joined.push(" + "); joined.push(chip); });
  return h("span", { class: "keys" }, entry.hold ? h("span", { class: "muted" }, "hold ") : null, joined);
}

export function init(ctx) {
  const guide = ctx.state.info.guide;
  const pad = padSvg();
  $("#guide-pad").append(pad.svg);
  const groups = new Map();
  for (const entry of guide.entries) {
    if (!groups.has(entry.group)) groups.set(entry.group, []);
    groups.get(entry.group).push(entry);
  }
  replace($("#guide-combos"), [...groups].map(([group, entries]) => [
    h("h4", {}, group),
    h("table", { class: "combo-table" }, h("tbody", {}, entries.map((entry) =>
      h("tr", { onmouseenter: () => highlight(pad, entry.keys), onmouseleave: () => highlight(pad, []) },
        h("td", { class: "combo-keys" }, keys(entry, guide.labels)),
        h("td", {}, entry.text))))),
  ]));
  replace($("#guide-lights"),
    h("h4", {}, "Light bar"),
    h("ul", { class: "legend-list" }, guide.lightbar.map((item) =>
      h("li", {}, h("i", { class: "swatch", style: { background: `rgb(${item.rgb.join(",")})` } }), item.policy))),
    h("p", {}, "During a policy switch the light bar blinks between the two colours. The player LEDs light up to the running policy's position in the list."),
    h("h4", {}, "Rumble"),
    h("p", {}, "Pulses count the running policy: one for the first, two for the second. It plays whenever the running controller changes and on Circle. One long rumble: a switch was refused or aborted."),
    h("h4", {}, "When teleop runs"),
    h("p", {}, "With Gamepad teleop ticked on the Run page; it starts with the stack and drives only once a controller runs. Full stick deflection is the running controller's own limit, read from its parameters, so it means the same on every policy."));
  replace($("#guide-steps"), h("ol", { class: "steps long" }, STEPS.map(([title, text]) =>
    h("li", {}, h("strong", {}, title), h("span", {}, text)))),
  h("p", { class: "hint" }, "Every action that moves the robot (Start, Recover, start, restart, swap, arm and start) asks one confirmation; stopping a controller, disarming and stopping the stack ask none."));
  replace($("#guide-trouble"), h("table", { class: "combo-table" }, h("tbody", {}, TROUBLE.map(([symptom, fix]) =>
    h("tr", {}, h("td", { class: "combo-keys" }, symptom), h("td", {}, fix))))));
  replace($("#guide-estop"),
    h("p", {}, "The header E-STOP sends the CAN E-stop from the panel's own CAN socket first, so it reaches the drives even with no launch and no ROS; then, at the same time, through the E-stop node and by deactivating every controller. L2 + R2 deactivates every controller and sends the CAN E-stop through the E-stop node. The drives latch ESTOP_REQUESTED and the Stack check reads E-stopped."),
    h("p", {}, "To continue: Recover on the Drive or the Run page (one confirmation: it clears the latch, arms, and starts the robot as it lies, ending in the default policy). Or, step by step: Run page, Re-arm and restart (one confirmation: it arms the drives and starts the controller that ran last), or Re-arm only, or hold Create + Options twice on the pad."),
    h("p", {}, "A controller that fell or latched shows fallen in red: Start or Recover stops it and gets the robot up again; or put the robot back and Restart it on the Run page (or one hold of Create + Options on the pad)."),
    h("p", { class: "warn-text" }, "Software stops ride on the same bus and computer that just misbehaved. The physical cut-off is the real E-stop."));
}
