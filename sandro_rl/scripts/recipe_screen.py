"""Is a training recipe a recipe? Every checkpoint given goes through the rows that decide an
everyday policy with the edge reflex (docs/DESIGN.md 37), and the count of those that meet all
of them is printed:

  course   the plank course steered (course_runs.py --hold 2) under the 19.5 rad/s limiter at
           0.5 and at 0.7 m/s: upright in 27 of 27 at both, with both tyres over the 2.5 cm
           plank in 25 at least (a policy that stops in front of the plank stays upright too);
  shoves   fast_runs.py --ask 1.0 under the limiter: no fall of 18 (the falls with the limit at
           17.5 rad/s are printed, and are not a criterion);
  gate     both yaw tables without the wheel filter at agile_terrain_v6's or under (0.22 on the
           plant of 2026-11-16, 0.25 on that of 2026-11-12) and no crossing of the whole
           left-against-right loop without the filter (behind 3 Hz: printed);
  creep    8 s straight at 0.5 m/s on the fitted plant with nobody steering (manners_runs.py's
           `straight`): the mean yaw rate within 0.010 rad/s in each latency profile.

Printed and not judged: the shoves with the limit at 17.5 rad/s, the gate behind the 3 Hz wheel
filter, and the course with the reflex's side turned (the left axle ahead, where the evaluator
puts the right one): a policy that needs its side is half a policy.

    cd sandro_rl && uv run python scripts/recipe_screen.py runs/agile_v11_a 300 400 500 600
    ... runs/agile_v10cs_b_ck600 policies/agile_terrain_v9s        folders that already are policies

RUN followed by iterations: each checkpoint_000NN.msgpack becomes the policy folder RUN_ckNN
(exported), as scripts/screen_checkpoints.sh does. One line per checkpoint; the tools' output in
runs/recipe_screen/NAME.log, the numbers in runs/recipe_screen/NAME.json (a checkpoint that has
one is not run again; --again runs it).
"""
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs" / "recipe_screen"
COURSE = str(ROOT.parent / "recordings" / "sysid_2026-11-12" / "course_runs.py")
GATE = str(ROOT.parent / "recordings" / "yaw_loop_margin.py")
LIMIT = 19.5
# agile_terrain_v6's yaw tables on the model of 2026-12-17 (docs/DESIGN.md 33).
CRITERIA = {"course": 27, "plank": 25, "shove_falls": 0, "yaw_table_16": 0.22, "yaw_table_12": 0.25, "creep_rad_s": 0.010}


def parse_course(text: str) -> dict:
    """course_runs.py --hold: upright of 27, and the runs with both tyres over the 2.5 cm plank."""
    m = re.search(r"(\d+) of 27\s+mjcf (\d)/9, fitted (\d)/9, heavy legs (\d)/9(?:\s+over the last plank (\d+))?", text)
    if not m:
        return {"upright": None, "plank": None}
    return {"upright": int(m.group(1)), "cells": [int(m.group(i)) for i in (2, 3, 4)],
            "plank": int(m.group(5)) if m.group(5) else None}


def parse_shoves(text: str) -> dict:
    """fast_runs.py: falls of 18, the median cruise, the largest tilt."""
    falls = re.search(r"falls (\d+) of 18", text)
    cruise = re.search(r"cruise ([\d.]+) \.\. ([\d.]+) \.\. ([\d.]+)", text)
    tilt = re.search(r"tilt up to ([\d.]+)", text)
    return {"falls": int(falls.group(1)) if falls else None,
            "cruise": float(cruise.group(2)) if cruise else None,
            "tilt": float(tilt.group(1)) if tilt else None}


def parse_gate(text: str) -> dict:
    """yaw_loop_margin.py: the worst standing |L| of the yaw table, the worst standing crossing
    of the whole loop (0: none) and where the crossings are."""
    def worst(title):
        block = text.split(title)[1] if title in text else ""
        m = re.search(r"^\s+\S+\s+([\d.]+)\s+\S+", block, re.M)
        return float(m.group(1)) if m else None
    block = text.split("the whole left-against-right loop")[1] if "the whole left-against-right loop" in text else ""
    crossings = [f"{m.group(1).strip()}: {m.group(2).strip()}"
                 for m in re.finditer(r"^\s+(standing\s*\w*)\s+max Re.*?all: (.*?)\s{2,}", block, re.M)
                 if m.group(2).strip() != "no crossing"]
    return {"yaw_table": worst("worst standing |L|"), "whole_loop": worst("worst standing crossing of the whole loop"),
            "crossings": crossings}


def verdict(r: dict) -> dict:
    """The four criteria for one checkpoint's numbers, each True, False or None (not measured)."""
    def both(*values):
        return None if any(v is None for v in values) else all(values)
    le = lambda v, limit: None if v is None else v <= limit
    course = both(*(None if r[k]["upright"] is None or r[k]["plank"] is None
                    else r[k]["upright"] >= CRITERIA["course"] and r[k]["plank"] >= CRITERIA["plank"]
                    for k in ("course_0.5", "course_0.7")))
    shoves = None if r["shoves"]["falls"] is None else r["shoves"]["falls"] <= CRITERIA["shove_falls"]
    gate = both(le(r["gate_16"]["yaw_table"], CRITERIA["yaw_table_16"]),
                le(r["gate_12"]["yaw_table"], CRITERIA["yaw_table_12"]),
                None if r["gate_16"]["whole_loop"] is None else r["gate_16"]["whole_loop"] == 0.0)
    creep = None if not r["creep"] else max(abs(v) for v in r["creep"]) <= CRITERIA["creep_rad_s"]
    out = {"course": course, "shoves": shoves, "gate": gate, "creep": creep}
    out["all"] = all(v is True for v in out.values())
    return out


def line(name: str, r: dict) -> str:
    v = r["verdict"]
    mark = lambda ok: "?" if ok is None else ("ok" if ok else "NO")
    c5, c7, s, s17 = r["course_0.5"], r["course_0.7"], r["shoves"], r["shoves_17.5"]
    creep = ", ".join(f"{x:+.3f}" for x in r["creep"]) if r["creep"] else "?"
    loop = f"{r['gate_16']['whole_loop']}" + (f" [{'; '.join(r['gate_16']['crossings'])}]" if r["gate_16"]["crossings"] else "")
    return (f"{name:26s} {'PASS' if v['all'] else 'fail'} | course 0.5: {c5['upright']} ({c5['plank']}), 0.7: {c7['upright']} "
            f"({c7['plank']}) {mark(v['course'])} | shoves {s['falls']}/18 cruise {s['cruise']} {mark(v['shoves'])}, at 17.5: "
            f"{s17['falls']}/18 | yaw tables {r['gate_16']['yaw_table']} / {r['gate_12']['yaw_table']}, whole loop {loop} "
            f"{mark(v['gate'])}; 3 Hz: {r['gate_3hz']['yaw_table']}, {r['gate_3hz']['whole_loop']} | creep {creep} {mark(v['creep'])}"
            + (f" | left axle ahead 0.5: {r['other_0.5']['upright']}, 0.7: {r['other_0.7']['upright']}" if "other_0.5" in r else ""))


def creep(policy: str) -> list:
    """The mean yaw rate driving straight on the fitted plant, per latency profile (rad/s)."""
    sys.path.insert(0, str(Path(__file__).parent))
    import manners_runs
    from multiprocessing import Pool
    jobs = [(policy, "fitted", profile, "straight") for profile in manners_runs.PROFILES]
    with Pool(len(jobs)) as pool:
        results = pool.map(manners_runs.one, jobs)
    return [r["straight"]["yaw_rate"] for r in results if "straight" in r]


def turned_reflex(policy: str) -> str | None:
    """The policy's own reflex with the other axle ahead, as SANDRO_REFLEX takes it; None without one."""
    config = json.loads((ROOT / policy / "meta.json").read_text())["config"]
    reflex = (config["env"]["commands"].get("split") or {}).get("reflex")
    if not reflex or not reflex.get("enabled", True):
        return None
    return json.dumps({**{k: v for k, v in reflex.items() if k != "probability"}, "side": -1})


def tools(policy: str, mode: str = "w", **extra_env):
    """(tool, spec): tool(title, *args) runs one of the scripts and returns what it printed."""
    log = open(OUT / f"{Path(policy).name}.log", mode)
    env = {**os.environ, "MUJOCO_GL": "egl", **extra_env}

    def tool(title, *args):
        text = subprocess.run([sys.executable, *args], cwd=ROOT, env=env, capture_output=True, text=True).stdout
        log.write(f"== {title}\n{text}\n")
        log.flush()
        return text
    return tool, f"{policy}:wheel_speed_limit={LIMIT:g}"


def measure_other(policy: str) -> dict:
    """The two course rows with the left axle ahead; {} for a policy without a reflex."""
    turned = turned_reflex(policy)
    if turned is None:
        return {}
    tool, spec = tools(policy, "a", SANDRO_REFLEX=turned)
    return {"other_0.5": parse_course(tool("course 0.5, the left axle ahead", COURSE, "--hold", "2", spec)),
            "other_0.7": parse_course(tool("course 0.7, the left axle ahead", COURSE, "--hold", "2", "--speed", "0.7", spec))}


def measure(policy: str) -> dict:
    tool, spec = tools(policy)
    r = {"course_0.5": parse_course(tool("course 0.5", COURSE, "--hold", "2", spec)),
         "course_0.7": parse_course(tool("course 0.7", COURSE, "--hold", "2", "--speed", "0.7", spec)),
         "shoves": parse_shoves(tool("shoves 19.5", "scripts/fast_runs.py", policy, "--ask", "1.0")),
         "shoves_17.5": parse_shoves(tool("shoves 17.5", "scripts/fast_runs.py", policy, "--ask", "1.0", "--limit", "17.5")),
         "gate_16": parse_gate(tool("gate 11-16", GATE, policy)),
         "gate_12": parse_gate(tool("gate 11-12", GATE, policy, "--opposed", "none", "--plant", "data/yaw_plant_2026-11-12.json")),
         "gate_3hz": parse_gate(tool("gate filter 3", GATE, policy, "--filter", "3")),
         "creep": creep(policy)}
    r.update(measure_other(policy))
    r["verdict"] = verdict(r)
    return r


def policy_folder(run: str, iteration: int) -> str | None:
    """RUN's checkpoint of that iteration as the exported policy folder RUN_ckNN."""
    src = ROOT / run / f"checkpoint_{iteration:05d}.msgpack"
    dst = ROOT / f"{run}_ck{iteration}"
    if not src.exists():
        print(f"{src} missing")
        return None
    if not (dst / "policy.onnx").exists():
        dst.mkdir(parents=True, exist_ok=True)
        shutil.copy(src, dst / "checkpoint.msgpack")
        shutil.copy(ROOT / run / "meta.json", dst / "meta.json")
        done = subprocess.run([sys.executable, "-m", "sandro_rl.export", str(dst.relative_to(ROOT))], cwd=ROOT,
                              capture_output=True, text=True)
        if done.returncode:
            print(f"{dst}: export failed\n{done.stderr[-2000:]}")
            return None
    return str(dst.relative_to(ROOT))


def targets(args: list) -> list:
    """Policy folders from the arguments: a folder followed by iterations is a run."""
    out, i = [], 0
    while i < len(args):
        run, its = args[i].rstrip("/"), []
        i += 1
        while i < len(args) and args[i].isdigit():
            its.append(int(args[i]))
            i += 1
        out += [(run, it) for it in its] if its else [(run, None)]
    return out


def main():
    args = sys.argv[1:]
    again = "--again" in args
    args = [a for a in args if a != "--again"]
    OUT.mkdir(parents=True, exist_ok=True)
    passed, total = 0, 0
    for run, it in targets(args):
        policy = run if it is None else policy_folder(run, it)
        if policy is None:
            continue
        store = OUT / f"{Path(policy).name}.json"
        if store.exists() and not again:
            r = json.loads(store.read_text())
            if "other_0.5" not in r and (extra := measure_other(policy)):      # a store from before that row
                r.update(extra)
                store.write_text(json.dumps(r, indent=1))
            r["verdict"] = verdict(r)
        else:
            r = measure(policy)
            store.write_text(json.dumps(r, indent=1))
        total += 1
        passed += r["verdict"]["all"]
        print(line(Path(policy).name, r), flush=True)
    print(f"{passed} of {total} meet all four")


if __name__ == "__main__":
    main()
