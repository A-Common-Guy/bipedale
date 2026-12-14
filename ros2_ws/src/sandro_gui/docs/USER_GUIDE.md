# Sandro user guide

The robot serves its control panel on **http://10.42.0.169:8080** (the Pi's
address on the shared connection; any address of the Pi works). It starts
with the Pi: power on, wait about a minute, open the page. The same guide is
on the panel's Guide page, with a gamepad drawing that lights the buttons of
each combination.

## Every start

1. **Power and secure.** Robot lifted or on its stand, drives powered, the
   power cut-off in reach.
2. **Bus and drives.** Overview: CAN bus *error-active* at 1 Mbit/s and
   Drives *6/6 heard*, before anything is launched (the panel listens to the
   bus passively). A silent drive shows its node and how long it has been
   quiet. Axis error `0x104000` is the E-stop latch, which arming clears; any
   other code must be inspected first.
3. **Gamepad.** Press PS: the Gamepad check turns green with the battery
   level. A new pad is paired on the Gamepad page.
4. **Start the stack.** Run → pick the controller to preload, gamepad teleop
   ticked → *Start stack*. One launch serves the whole session: the drives
   come up configured but not armed, and the controller is loaded ready to
   start. The Stack check reads *starting* until the hardware, the
   broadcasters and the controller are there, then *drives not armed*.
   Overview: joint states at 300 Hz, the IMU fresh, and the 3D legs following
   when a leg is moved by hand.
5. **Arm and start.** Hold the robot upright (lay it down for
   `rl_stand_up`, which stands up by itself), then Run → *Arm and start* and
   confirm. The first arm of a launch also asks you to tick that the robot is
   secured. *Arm* and *Start* can be separate steps: armed with no
   controller, the drives hold zero torque. Or one button: *Start* (below).
6. **Drive.** Hold L1 and use the sticks (below). The Run page shows the
   controller's live diagnostics.
7. **Stop.** The header's E-STOP or L2 + R2 for an immediate stop. Run →
   Stop for a normal shutdown: one SIGINT, so the drives go to zero torque,
   idle and deadman off before the launch exits. A balancing robot falls.

**IMU alone (optional, diagnostic).** Run → Advanced → Launch *IMU check* →
Start IMU check. Only the BNO085 plugin is loaded, no drive plugin. The IMU
page should show about 240 new samples per second, tilt near 0° on a level
floor, and positive pitch when the robot tips forward. Stop it before
starting the stack.

## Start and Recover

Two buttons on the Drive page (above the sticks) and on the Run page (under
*Drive the robot*) take the steps of the Run page in order, once the stack
runs. Each asks one confirmation that says what will happen to the robot as
it is now, then shows its steps as it takes them, with *Stop sequence* beside
them. The E-STOP ends a sequence too.

- **Start** gets the robot going from wherever it is. Down (flat, on its back
  or propped on its legs: anything that is not upright): it arms, starts
  the stand-up policy (`rl_stand_up_v4`) and hands over to the default policy
  once the body has been upright and still for 1.5 s. Held upright: it arms
  and the default policy starts at once; hold the robot until it balances. A
  controller that shows *fallen* is stopped first. Without
  a fresh IMU it arms nothing and says so.
- **Recover** is for after a drive fault (a hop's landing can trip the
  supply limit of every drive), an E-stop or a fall; the button turns yellow
  and the reason stands above it when the panel sees one of these. It stops
  the controllers, reads what each faulted drive reports and names it in the
  steps, clears the errors, reboots a drive that keeps its fault (what
  switching the motor supply off and on does to it), and then starts as
  above. The motor supply stays on. It stops every controller, so with a
  healthy one balancing the robot falls first: the confirmation says so.
- **Start ends in** picks the default policy, from the gamepad's list
  (`start.choices` in `gui.yaml` to name others). The panel keeps it across
  restarts.

Recover refuses, and the sentence it ends with stays on the page:

| It says | Then |
|---|---|
| a drive, motor or power stage is too hot | Let it cool; Recover again. |
| an encoder fault, a phase or gate driver fault | Check that drive before it moves again. |
| drives silent on the bus | The motor supply is off, or the CAN cable is out. |
| a drive keeps its fault after a clear and a reboot | Now switch the motor supply off and on, and look at that drive. |

*Stop sequence* ends the sequence at its next step and leaves what already
runs running: a stand-up policy that has the robot keeps it. The timings and
the stand-up policy are `start:` in `gui.yaml`. Without a robot,
`python3 -m sandro_gui.main --demo` has both buttons working on a synthetic
robot, with links under them to lay it down and to give its drives a fault.

Every action that moves the robot (Start, Recover, start, restart, swap, arm and start) asks
one confirmation; stopping a controller, disarming and stopping the stack ask
none. A button spins while its request runs, and a second action waits until
the first is done.

## Gamepad

Teleop runs when *Gamepad teleop* is ticked; it starts with the stack, and
drives only once a controller runs. Full stick deflection is the running
controller's own limit, read from its parameters, so it means the same on
every policy.

| Buttons | What it does |
|---|---|
| hold L1 | Deadman. Driving commands are sent only while it is held; releasing it sends zero speed once and the controller holds position. |
| L1 + left stick up/down | Forward and backward speed. Full deflection is the running controller's own speed limit times speed_fraction (1). |
| L1 + left stick left/right | Turn (yaw rate); stick left turns left. |
| L1 + right stick up/down | Body height up and down (a height rate: the body stays where you leave it). |
| L1 + right stick left/right | Body roll, stick right puts the right side down. Only policies with a roll command (rl_agile_terrain) use it. |
| L1 + R3 | Height back to the running policy's initial height. |
| L1 + Cross | One hop, about 5 cm of wheel clearance, standing or driving. Only policies with a hop input (rl_agile_step) use it. |
| L1 + Square | Next drive assist mode: off, slow (slows down and stops before an obstacle in the robot's track), avoid (and steers around it). One, two or three rumble pulses tell which. Needs the depth camera; also on the Overview's Perception panel. |
| hold L1 + R1 | Follow: the robot drives after what the camera tracks (what stood in front of it, a person's legs) and keeps 0.8 m to it; the left stick is ignored meanwhile. Needs the depth camera; the Overview's Perception panel shows the target. |
| L1 + Triangle | Switch to the next policy (rl_flat_level → rl_agile_terrain → rl_flat_level_fast → rl_agile_terrain_v3 → rl_agile_terrain_v5 → rl_agile_terrain_v6 → rl_agile_step). The robot first settles at 0.17 m with zero speed and roll, then the incoming policy takes over in one control cycle. Releasing L1 or the E-stop aborts the switch (gives up after 8 s). |
| Circle | Rumble the running policy's number: one pulse for the first, two for the second. One long rumble means a switch was refused or aborted. |
| L2 + R2 | Software E-stop: squeeze both triggers past 75%. Deactivates every controller (all torques to zero) and sends the CAN E-stop to the drives. It is not a substitute for the power cut-off. |
| hold Create + Options | Re-arm after an E-stop, in two holds of 2 s each; only once the drives have been armed in this launch (the first arming is the operator's, on the panel). First hold: the drives are armed at zero torque with no controller. Hold the robot upright, then hold again: the controller that ran last starts again (or whole_body_controller). A fallen controller restarts with a single hold. |

Light bar colour:

- rgb(0, 255, 0): rl_flat_level
- rgb(255, 100, 0): rl_agile_terrain
- rgb(0, 80, 255): rl_flat_level_fast
- rgb(255, 220, 0): rl_agile_terrain_v3
- rgb(180, 0, 255): rl_agile_terrain_v5
- rgb(0, 255, 255): rl_agile_terrain_v6
- rgb(255, 0, 120): rl_agile_step
- rgb(255, 0, 0): no controller running
- rgb(255, 255, 255): a controller outside the switch list

During a policy switch the light bar blinks between the two colours, and the
player LEDs light up to the running policy's position in the list. The table
above is generated from `sandro_bringup/config/teleop.yaml`
(`python3 -m sandro_gui.main --print-guide`); a test fails when they differ.

Swapping controllers on the Run page while one runs is a single controller
switch. When the incoming controller is an RL policy and a balancer runs, the
panel arms the policy's handover first, as L1 + Triangle does: an upright
robot is taken over at once, otherwise the policy starts its stand phase.
L1 + Triangle is still the soft way, since it settles the robot first.

## Driving from a phone

Without the gamepad, for example outside with the robot on the phone's
hotspot: open the panel on the phone (`http://<robot>:8080`) and go to
**Drive**. Start the stack on the Run page, with teleop (the default); then
*Start* on the Drive page arms the robot and gets it up (Start and Recover,
above).

| On the page | What it does |
|---|---|
| Start, Recover | Get the robot going, or going again after a fault, an E-stop or a fall: see Start and Recover. |
| Start ends in | The policy Start hands the robot to. |
| Left stick | Forward and back, turn. Touching a stick is holding L1: the robot drives only while a finger is down. |
| Right stick | Body height up and down, roll left and right. |
| Hop | One hop (policies with a hop input). |
| Next policy (hold) | Switches to the next policy of the gamepad's list. Keep holding until it is done; letting go aborts it. |
| Height reset (hold) | Height back to the running policy's initial height. |
| Speed | Scales the left stick, as a fraction of the running controller's limits. Start low. |
| Routines | Hold a routine's button and the panel moves the sticks; let go and the robot stops at once. Each press starts from the beginning. |

The routines (`config/routines.yaml`; the figures are for 50 % speed on a
policy with 0.5 m/s and 1.5 rad/s):

| Routine | Lasts | What the robot does | Room |
|---|---|---|---|
| Greeting | 9 s | Two bows of 2.4 cm, then a look left, right and back, about 25° each side. | On the spot; it creeps up to 0.35 m forward. |
| Spin | 12 s | A turn to the right, a pause, the same turn back: about 200° each (more than a full turn at 100 %). | 0.5 m clear all round. |
| Sway | 10 s | Leans right and left three times, dipping into each lean. Policies without roll only dip. | On the spot; it creeps up to 0.3 m forward. |
| Figure eight | 18 s | A circle to the right, then one to the left, each about 0.55 m across. The circles close at 50 % speed only. | 1.5 m by 1 m, starting in the middle facing along the short side. |
| Show | 29 s | Bows, a turn, a hop, 0.3 m forward with a hop and back, a sway, the turn back, two hops. | 1.5 m by 1.5 m. |
| Stride | 16 s | For `rl_fun_stride`, whose roll stick is the legs' fore-aft split: three strides on the spot, three driving 1.1 m forward (`rl_fun_stride` drives at up to 1 m/s), three driving back. Any other policy sways. | 1.5 m ahead (2.2 m at 100 % speed). |
| Bow | 7 s | For `rl_fun_bow`, whose roll stick is the body's lean: a slow deep bow forward, held 1.5 s, back upright, two quick nods. Any other policy rolls to the right. | On the spot; 0.5 m clear in front. |
| Hops | 7 s | Four hops on the spot, one every 1.5 s. Meant for `rl_fun_hop_high` (11–13 cm in simulation); any policy with a hop input does its own. | Clear, flat floor, 1 m all round. |

The room is what each routine used in simulation with the policy it is meant
for (`rl_fun_show` unless named). A running order for a demo, with each
policy's caveats, is in `docs/DEMO.md` at the top of the repository.

- A routine is the sticks and the hop, nothing more: it works with any
  policy, and a policy without roll, height or hop skips those parts. The
  speed slider scales its driving and turning like the left stick's.
- Routines with bows start with the height reset, so they begin at the
  policy's own height; the first second looks like nothing is happening.
- First run of each routine: robot held or on the stand, low speed. Nothing
  in a routine knows where the walls are.
- While a routine's button is held the sticks on the page do nothing.

- The robot stops when the finger lifts. If the phone loses the robot, the
  screen locks or the browser goes to the background, it stops by itself
  within about half a second and the page says "link lost".
- Hold the phone in landscape for larger sticks. Keep the screen on.
- A connected gamepad has priority: the page is refused while one is
  connected. Only one browser drives at a time.
- E-STOP is the red button at the top of every page. *Recover* on this page
  re-arms and starts the robot again; the page has no E-stop chord.
- The number next to the status is the round trip of a command to the robot
  in milliseconds. Above 150 ms, slow down.

**Yaw filter.** The button under the routines shows and switches the yaw filter
of the running RL controller (`action.wheel_differential_filter_hz`): a low-pass
on the wheels' left-against-right command that quiets a yaw or roll buzz, at the
cost of a slightly slower turn. On is 3 Hz (`yaw_filter.hz` in `gui.yaml`).
Each controller starts with what its configuration says: the policies that need
the filter (`rl_agile_terrain`, `rl_agile_terrain_v8`) have it in
`sandro_real_overrides.yaml` and start with it on. A switch from the page lasts
until the stack is restarted. It needs the controller built from 2026-11-24 or
later; an older build refuses the change and the page says so.

### Drawing a path and driving it

**Sticks | Path** at the top of the Drive page swaps the sticks for the world
map (Perception, below). Draw a line on it and the robot drives it while you
hold a button:

1. Start the robot in *Sticks* (Start is there), then switch to **Path**. The
   map shows 5 m around the robot; *Whole map* shows all of it.
2. **Draw**, then drag a finger over the map, starting at the robot. Lift it
   at the end: the line is the path (0.2 m to 80 m), and Draw switches itself
   off, so the map scrolls with the page again. A new line replaces the path;
   **Clear** removes it.
3. Keep **Hold to drive** pressed. The robot turns towards the line, follows
   it and stops at its end; the button fills as it goes and the line turns
   dim behind the robot. A ring marks the point it aims at, a disc the end.

The panel only moves the left stick, as it does for a routine
(`sandro_gui/pathdrive.py`, the `path:` block of `gui.yaml`), so everything
that holds for the sticks holds here:

- Lifting the finger stops the robot; holding again goes on from where it
  stands. A lost link, a locked screen or a page in the background stop it
  within half a second.
- E-STOP stops it as always; it stays at the top of the screen.
- The drive assist and the cliff guard still act on the command: the robot
  slows, stops or steers for what the camera sees, also on a path drawn
  through a wall. Nothing in the follower knows where the walls are.
- *Speed* scales it like the left stick. At full speed it drives at half the
  running policy's limit on a straight.
- A connected gamepad has priority and one browser drives at a time: the
  status line under the map says so when the button is refused.

The follower steers by where the perception node finds the robot in the map,
and stops, saying why under the map, when it does not know:

| It says | What to do |
|---|---|
| no fresh pose in the map | The odometry is not running: the stack needs the depth camera (`odom:=true` at least). |
| the map has not found the robot yet | After a start with a map loaded from file the robot is first looked for: drive it around by hand with the sticks until *finding the robot in the map…* goes away. |
| the robot is … m from the path | It was carried, or the map's correction jumped: draw a new path from where it is. |

Without a world map, or before the robot has a place in it, the page says so
instead of the map: start the stack with *Depth camera* ticked on the Run
page. The path is kept by the panel, not by the robot: it is gone when the
panel restarts, and it shows in the Overview's World view as well.

In `--demo` the robot drives its circle until the Drive page first moves it;
from then on it goes where the sticks, a routine or a path take it (once a
controller is balancing it), so the whole of this can be tried without a
robot. The demo loses the robot in the map for six seconds of every minute,
which shows the stop above.

## E-stop and re-arm

The header E-STOP sends the CAN E-stop from the panel's own CAN socket first,
so it reaches the drives even with no launch and no ROS; then, at the same
time, through the E-stop node and by deactivating every controller. L2 + R2
deactivates every controller and sends the CAN E-stop through the E-stop
node. The drives latch `ESTOP_REQUESTED`, the hardware drops out, and the
Stack check reads *E-stopped*. To continue, *Recover* (Drive or Run page:
it clears the latch, arms and starts the robot as it lies), or Run → *Re-arm and restart*
(one confirmation: it arms the drives and starts the controller that ran
last), or *Re-arm only*, or hold Create + Options twice on the pad. Software
stops ride on the same bus and computer that just misbehaved: the physical
cut-off is the real E-stop.

A controller that fell or latched (a policy's fall cut-off or oscillation
watchdog, a balancer's fall latch) shows *fallen* in red on the Run page and
in the Controller check. *Start* or *Recover* stops it and gets the robot up
again. Or put the robot back, then *Restart* it: one
confirmation, it is deactivated and activated again (or one hold of
Create + Options on the pad).

## When something is off

| Symptom | What to check |
|---|---|
| A drive is silent | Its heartbeat age grows in the Drives table. Check that drive's CAN cable and power; arming refuses while any drive is missing. |
| CAN bus-off or error-passive | Bit rate or sample point, a missing terminator, or a drive powered down mid-run. `can0.service` sets 1 Mbit/s at boot; the bus error counters are in the CAN check. |
| IMU stale, `IMU FAULT` in the log | Run the IMU check (Run → Advanced) with the drives off. SPI6: INT on GPIO25, RST on GPIO24, P0 and P1 tied high (`deploy/pi/README.md`). |
| The stack stays *starting* | The Run page lists what it still waits for. *controller manager died* means `ros2_control_node` exited (the Run log says why, usually a drive that refused to configure): Stop, then Start again. |
| Arm refused | The message names each drive, its axis error and whether it is clearable. The E-stop and watchdog bits clear on arming, or with *Clear drive errors*; any other bit is a drive fault, named in the message: *Recover* reads it, clears it and reboots the drive if needed, so the motor supply stays on. It leaves a hot drive and an encoder fault alone, and silent drives mean the supply is off (Start and Recover). A MIT frame bias above 0.2 rad means a drive zero is off. |
| A controller shows *fallen* | It cut the drives after a fall or an oscillation and stays latched. *Start* or *Recover* stops it and starts the robot again as it lies. Or put the robot upright (lying for `rl_stand_up`) and Restart it on the Run page. |
| The drives faulted after a hop | *Recover*: it names the fault (usually the supply over its limit on landing), clears it and starts again. Only if it says a drive keeps its fault after a clear and a reboot, switch the motor supply off and on. |
| Gamepad does not connect | Gamepad page: unblock the radio if rfkill blocks it, scan, and pair while the scan still runs. Once paired, PS reconnects it. |
| A policy oscillates | The RL controllers cut the drives on a 5-15 Hz oscillation (`RL_OSCILLATION` in the log) and show *fallen*. Restart the controller from a calmer pose; check the leg zeros if it repeats. |

Every launch's output is kept on the Pi in `~/sandro/gui_runs/run-*.log`
(Run → Log → Past runs), the last 30 runs and at most 200 MB, so a run can be
read after the fact. Its first lines name the commit it ran.

## Camera preview

The Overview's **Camera** panel shows the Pi camera on the robot (the one on
the camera connector, not the depth camera): **Show** starts it, **Rotate**
turns the picture a quarter for a camera mounted on its side. Both are
remembered by the browser. It is a small picture on purpose, 640x480 at
10 pictures a second, and it costs the robot nothing while it is off: the
sensor runs only while the preview is on screen (the Overview shown, the tab
visible) and stops a few seconds after. It needs no stack. "No picture" names
the reason; usually `sandro-camera.service` is not installed on the Pi
(`deploy/pi/pi camera install`, see `deploy/pi/README.md`).

### Recognising you, and following only you

The Camera panel's second row is the robot's recognition service
(`deploy/pi/who`; `deploy/pi/pi who` shows whether it runs). It also serves the
preview, and draws into it what it sees.

1. Aim the camera so that a person standing 1 to 3 m away is in the picture.
2. Stand in view, alone, press **Enrol me** and turn around once: the next
   four seconds of the largest person in the picture are "me". It is kept
   until **Forget**.
3. **Recognise me** switches the search on: every person gets a box and a
   score, and the one that is clearly you a green box. It costs about one
   processor core on the robot while it is on; a panel that goes away lets it
   run out by itself.
4. **Follow: only me** (the stack running): follow (L1 + R1, or **Follow** held
   on the Drive page) still drives after what the depth camera tracks, but
   stands unless the recognition has seen you within the last two seconds.
   It does not steer towards you: it only keeps the robot from following
   somebody else once you are out of the picture.

The scores tell whether it can tell you apart: yours should stay well above
the line the status names, a stranger's below. Different clothes are a
different person; enrol again.

## Perception

Odometry, the map of what the camera sees and the free distance ahead start
with the stack only when **Depth camera** is ticked on the Run page
(`camera:=true`). Nothing in the control path reads them yet, and the terrain
profile for the policies is no longer made: `rl_agile_step` drives blind.

The Overview's **Perception** panel shows all of it from above:

- **The map.** Green is floor the camera has seen, red an obstacle (a height
  change of more than 5 cm between neighbouring 4 cm cells), black not seen.
  It is a 2.5 m window that travels with the robot and forgets after 8 s.
- **The robot**, with the camera's view as a faint wedge, and ahead of it the
  corridor its track sweeps: green while nothing is in it, amber with a bar
  and the distance where the first obstacle is, red under 0.5 m. The tile to
  the right has the same number, **Free straight ahead**.
- **The path driven**, a blue line from the odometry. **Robot** keeps the
  robot still with its heading up; **Path** keeps the odometry's frame still
  and shows the whole path, which is where a drifting heading or a slipping
  wheel shows. **Clear path** forgets the line.
- **World** shows the map that stays: the walls the perception node has
  mapped since it started (or loaded from its file), light grey on faint blue
  floor, whole and fitted to the panel, in 5 cm cells. The robot is the blue
  disc with a pointer for its heading, where the node finds it among the
  walls; an amber ring around it is how far off that position may be, drawn
  from 5 cm up. The path and the local map, drops in violet as elsewhere, are
  laid over it at their place. While the node still looks for the robot in a
  map loaded from file the view says *finding the robot in the map*, and what
  is laid over the walls may sit beside them. With an older perception node,
  or `world.enable` false, it says *no world map available*. The panel reads
  the map only while this view is on screen.
- **Save map** writes the world map to the node's file (`world.file`) now;
  the node also saves by itself. **Clear map** forgets it, after a
  confirmation, and mapping starts again from where the robot stands. Both
  show only when the node keeps a world map.
- The readings: position and heading in the odometry's frame, speed, and the
  camera's rate and timing. On a flat floor, floor pitch, roll and offset are
  the mount's error and should be near zero.

**Drive assist**, in the same panel, is what `joy_teleop` does to the command
of the gamepad or the Drive page's sticks for what the camera has seen:

- **Off / Slow down / Avoid** (also L1 + square). Slow down limits the forward
  speed so the robot stops **Stop distance** short of an obstacle in its
  track; Avoid also steers to the freer side while you push forward, for an
  obstacle nearer than **Steer from**.
- **Cliff guard**, a switch of its own that works in every mode: the robot
  stops **Cliff stop** short of the edge of a drop, a stair down, a kerb or a
  table's edge. Drops are violet on the map.
- **Follow**: hold L1 + R1 and the robot drives after what the camera tracks,
  keeping **Follow distance** to it. The camera sees legs, not people: it
  takes whatever stands 0.35 to 1.6 m straight ahead of the robot when
  nothing is tracked, so step in front of it first. Then:
  - it keeps your pace (your walking speed is added to its own), up to 0.8 m/s
    or the running controller's limit, and turns to face you;
  - walk towards it and it backs away, up to 0.35 m/s. It stops short of
    anything the map still remembers behind it; where the map knows nothing
    it backs blind, so mind what is behind the robot;
  - step out of its view and it turns to where it last saw you and waits
    there; the tracker looks for you around that place, wider as time passes,
    for 3 s, then drops you. Something standing straight ahead is then taken;
  - the map shows the target as a ring with a stroke for the way it walks,
    dashed while it is out of view, whether or not the buttons are held.

The sliders act at once and last until the stack is restarted; the values it
starts with are in `teleop.yaml`. All of it is an aid, not a safety function:
with no fresh data from the camera the command goes out untouched, and the
camera sees nothing behind or beside the robot or nearer than 0.35 m.

The 3D view at the top lays the same map on the floor under the robot, with a
block on every obstacle cell; **Map** above it hides it.

To check it, put a box 1 m ahead: it appears in red at that distance, the
corridor ends at it, and it stays in place as you drive up to it or turn.

## Updating the robot

Software page, with the stack stopped: pick the branch (pushed from the laptop
with `deploy/pi/pi push`, or *Fetch from GitHub* when the robot has internet)
and *Deploy* a commit. The panel writes it, builds what changed, restarts and
the page reloads; the Versions table and the SW chip then read the new commit.
A yellow SW chip says what is out of step: source not built, panel or stack
started from an older build.

## Measurements (Sysid page)

Three runs, each one button. A greyed Start says next to it what is missing.

**Yaw response to 45 Hz** (about 75 s): what the RL training holds a policy's
yaw loop against.

1. Run page: start the stack with `whole_body_controller`, Arm and start.
2. Flat floor, a metre of room, hands off the sticks.
3. Sysid page: Start, tick the box. The wheels twitch against each other,
   faster and faster, twice (0.2 and 0.4 Nm).
4. In Results the run should read *good*. Download **Plant table**
   (`yaw_plant_<time>.json`), put it in `sandro_rl/data/` on the training
   machine and set `train.loop_margin.plant` to its name.
5. Optional, each its own run: crouch to the lowest height with the pad and
   repeat, then the highest.

**Roll and yaw response, wheels and legs** (about 3 min 20 s): the plant
behind both buzzes, the 9 Hz yaw one through the wheels and the 14 Hz roll one
through the legs. It needs the software with the leg sweeps on the robot
(Software page: deploy, then start the stack again).

1. Run page: start the stack with `whole_body_controller`, Arm and start.
2. Flat floor, a metre of room, the default standing height, hands off the
   sticks.
3. Sysid page: Start, tick the box. Six sweeps follow, named in the large
   line: the wheels twitch (twice), the body rocks side to side by up to
   about 2 degrees (twice), the legs scissor fore-aft (twice).
4. Results should read *good* with how far each of yaw, roll and fore-aft
   answered cleanly. Download **Opposed plant** (`opposed_plant_<time>.json`),
   put it in `sandro_rl/data/` on the training machine and set
   `train.loop_margin.plant` to its name. **Recording** downloads the whole
   run as a `.tar` for `recordings/`.

If Start answers that this whole_body_controller cannot sweep the legs, the
running stack is older than the page: stop it, deploy, start it again.

**Record a controller's buzz** (about 95 s): where a buzz is.

1. Run page: start the controller under test (for example
   `rl_flat_level_sysid`) and let it stand.
2. Sysid page: Start, tick the box, then do what the large line says: stand
   still 30 s, drive and turn gently 30 s, stand still 30 s.
3. Results gives the verdict (quiet, or the mode, its size and frequency);
   **Recording** downloads the whole run as a `.tar` for `recordings/`.

**Record a policy trial** (open, 15 minutes at most): which policy did what.

1. Start the stack. Sysid page: Start, tick the box. Then start the first
   controller, so that its start is recorded too.
2. Try the policies as you like, from the Run page or the gamepad. The large
   line names the controller being recorded and changes with every switch.
   For a fair comparison give each one 20 s standing still and some driving.
3. **Stop measurement** ends the recording. The E-stop does not: a fall and
   what followed belong to the trial.
4. Results has one line per stay of a controller: how long, quiet or buzzing
   while standing (size, axis, frequency), how far it drove, how long it lay
   on the floor. **Recording** downloads the run as a `.tar`: untar it under
   `recordings/policy_trials/` (its README says what is inside) and add what
   you saw and heard to `notes.md` beside it.

Stop measurement ends a run cleanly at any time; so does the E-stop. A run
that ends early keeps what it recorded.
