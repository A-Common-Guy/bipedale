#!/bin/bash
# Screen the checkpoints of an agile training run the way docs/DESIGN.md 26-29 and 33 chose
# theirs: each checkpoint_000NN.msgpack becomes a policy folder RUN_ckNN (exported), then the
# plank course at 0.5 m/s (27 runs; and again with an operator steering, --hold 2), the shoves at full stick under the wheel speed limiter
# (18 runs) and the yaw-loop gate (the two yaw tables without the wheel filter, the whole
# left-against-right loop without it and behind the 3 Hz filter).
#
#     cd sandro_rl && scripts/screen_checkpoints.sh runs/agile_v9_a 200 300 400 500 600
#     ... a folder that already is a policy (policies/agile_terrain_v6) is screened as it is
#
# One line per checkpoint on stdout; the full output of the tools in runs/screen/NAME.screen.
set -u
cd "$(dirname "$0")/.."
run=$1; shift
screen() {
    local dir=$1 log=runs/screen/$(basename "$1").screen; mkdir -p runs/screen
    {
        python ../recordings/sysid_2026-11-12/course_runs.py "$dir"
        echo "== held"; python ../recordings/sysid_2026-11-12/course_runs.py --hold 2 "$dir"
        MUJOCO_GL=egl python scripts/fast_runs.py "$dir" --ask 1.0
        echo "== gate 11-16"; python ../recordings/yaw_loop_margin.py "$dir"
        echo "== gate 11-12"; python ../recordings/yaw_loop_margin.py "$dir" --opposed none --plant data/yaw_plant_2026-11-12.json
        echo "== gate filter 3"; python ../recordings/yaw_loop_margin.py "$dir" --filter 3
    } > "$log" 2>&1
    python - "$dir" "$log" <<'PY'
import re, sys
name, text = sys.argv[1], open(sys.argv[2]).read()
course = re.search(r"(\d+) of 27\s+(.*)", text)
falls = re.search(r"falls (\d+) of 18", text)
tilt = re.search(r"tilt up to ([\d.]+)", text)
cruise = re.search(r"cruise ([\d.]+) \.\. ([\d.]+) \.\. ([\d.]+)", text)
held = re.search(r"== held\n\S+\s+(\d+) of 27\s+mjcf (\d)/9, fitted (\d)/9, heavy legs (\d)/9\s+over the last plank (\d+)", text)
held = f"{held.group(1)} ({held.group(2)}/{held.group(3)}/{held.group(4)}; plank {held.group(5)})" if held else "?"
parts = re.split(r"== gate [^\n]*\n", text)[1:]
def worst(part, which):
    block = part.split(which)[1] if which in part else ""
    m = re.search(r"^\s+\S+\s+([\d.]+)\s+(\S+)", block, re.M)
    return m.group(1) if m else "?"
yaw, loop = "worst standing |L|", "worst standing crossing of the whole loop"
def crossings(part):
    block = part.split("the whole left-against-right loop")[1] if "the whole left-against-right loop" in part else ""
    return "; ".join(f"{m.group(1).strip()}: {m.group(2).strip()}" for m in re.finditer(r"^\s+(standing\s*\w*)\s+max Re.*?all: (.*?)\s{2,}", block, re.M))
cells = re.search(r"mjcf (\d)/9, fitted (\d)/9, heavy legs (\d)/9", course.group(2)) if course else None
print(f"{name:28s} course {course.group(1) if course else '?':>2s} ({'/'.join(cells.groups()) if cells else ''}), steered {held} | "
      f"shoves {falls.group(1) if falls else '?'}/18 tilt {tilt.group(1) if tilt else '?'} cruise {cruise.group(2) if cruise else '?'} | "
      f"yaw tables {worst(parts[0], yaw)} / {worst(parts[1], yaw)}, whole loop {worst(parts[0], loop)} [{crossings(parts[0])}] | "
      f"3 Hz: {worst(parts[2], yaw)}, {worst(parts[2], loop)}")
PY
}
if [ $# -eq 0 ]; then
    screen "$run"
    exit
fi
for it in "$@"; do
    dir=${run}_ck${it}
    src=$(printf '%s/checkpoint_%05d.msgpack' "$run" "$it")
    [ -f "$src" ] || { echo "$src missing"; continue; }
    mkdir -p "$dir"
    cp "$src" "$dir/checkpoint.msgpack"
    cp "$run/meta.json" "$dir/meta.json"
    python -m sandro_rl.export "$dir" > "runs/screen/$(basename "$dir").export.log" 2>&1 || { echo "$dir: export failed"; continue; }
    screen "$dir"
done
