#!/usr/bin/python3
"""Run matched simulation-only safety ablations, or regenerate ICEE Table I."""
import argparse
import hashlib
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
from xml.etree import ElementTree as ET

from build_jungle_arena import build_arena_xml
from table1_metrics import METHODS, arrival, measure, report, save_json

ROOT = Path(__file__).resolve().parents[1]
# World spawn; goal relative to the map initialized at the spawn (zero yaw).
CASES = {'crossing': ((-14., 3.), (26., 5.)), 'narrow_turn': ((-14., -4.), (4., 3.5))}


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def scene_text(case, seed):
    text = build_arena_xml(seed)
    if case == 'crossing':
        return text
    tree = ET.fromstring(text)
    world = tree.find('worldbody')
    # Reserve the fixture + a buffer. Remove trees with their canopies; capsule
    # logs are authored by endpoints. Do not touch floor or boundary walls.
    for g in world.findall('geom'):
        if g.get('name') == 'floor' or g.get('name').startswith('jungle_boundary_'):
            continue
        coords = list(map(float, (g.get('fromto') or g.get('pos')).split()))
        x,y = coords[:2] if len(coords)==3 else [(a+b)/2 for a,b in zip(coords[:2],coords[3:5])]
        if -17 < x < -7 and -8 < y < 3:
            world.remove(g)
    # Closed L corridor, 1.54 m inside width; the goal cannot be reached by
    # bypassing the corner. Asymmetric footprint sees different gaps while yawing.
    for i,(x0,x1,y0,y1) in enumerate([
            (-14.97,-14.77,-5.3,.47), (-14.77,-8.8,.27,.47),
            (-13.23,-13.03,-5.3,-1.27), (-13.23,-8.8,-1.47,-1.27),
            (-14.77,-13.23,-5.3,-5.1), (-9.,-8.8,-1.27,.27)]):
        ET.SubElement(world,'geom',name=f'turn_wall_{i}',type='box',
                      pos=f'{(x0+x1)/2} {(y0+y1)/2} .5',size=f'{(x1-x0)/2} {(y1-y0)/2} .5',material='jungle_bark')
    return ET.tostring(tree, encoding='unicode') + '\n'


def prepare(out, args):
    out.mkdir(parents=True, exist_ok=False)
    assets = out/'inputs'; shutil.copytree(ROOT/'robot', assets)
    base = (ROOT/'config/params.yaml').read_text()
    for method in METHODS:
        config, n = re.subn(r'^filter:[ \t]*\w+', 'filter: '+method, base, flags=re.M)
        if n != 1:
            raise ValueError('expected exactly one top-level filter in base configuration')
        (assets/f'{method}.yaml').write_text(config)
    trials = []
    for case in args.scenarios:
        for seed in args.seeds:
            (assets/f'{case}-{seed}.xml').write_text(scene_text(case, seed))
            for rep in range(1, args.repeats+1):
                methods = list(METHODS); i = (len(trials)//len(methods)) % len(methods)
                for method in methods[i:]+methods[:i]:  # rotate order across matched blocks
                    trials.append(dict(id=f'{case}-{seed}-{rep}-{method}', method=method,
                                       scenario=case, seed=seed, repeat=rep))
    plan = dict(version=1, trials=trials, scenarios=CASES, start_frame='world', goal_frame='map',
                sim_seconds=args.sim_seconds,
                wall_seconds=args.wall_seconds, domain=args.domain, display=os.getenv('DISPLAY'),
                sim_binary=str(args.sim_binary), binary_sha256=digest(args.sim_binary),
                input_sha256={str(p.relative_to(assets)): digest(p) for p in sorted(assets.rglob('*')) if p.is_file()},
                stack_sha256={p.name: digest(p) for p in sorted((ROOT/'ros2').glob('*')) if p.is_file()},
                evaluation_sha256={p: digest(ROOT/'tools'/p) for p in
                                   ('table1.py', 'table1_metrics.py', 'observe_arrival.py', 'build_jungle_arena.py')})
    save_json(out/'plan.json', plan)
    return plan


def stop(proc):
    if proc is None:
        return
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)  # let ros2 launch shut down and reap its own children
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()


def execute(out, entry, args):
    d = out/entry['id']; d.mkdir()
    result = dict(entry, outcome='interrupted'); save_json(d/'trial.json', result)
    start, goal = CASES[entry['scenario']]
    scene = out/'inputs'/f"{entry['scenario']}-{entry['seed']}.xml"
    trace = d/'physics.csv'; witness = d/'arrival.jsonl'
    launch_cmd = ['ros2', 'launch', str(ROOT/'ros2/jungle_mission.launch.py'),
                  f'sim_binary:={args.sim_binary}', f'scene:={scene}', f'task_dir:={d}',
                  f"config:={out/'inputs'/(entry['method']+'.yaml')}", f'evaluation_csv:={trace}',
                  'console:=true', 'rviz:=false', 'startup_delay:=0',
                  f'start_x:={start[0]}', f'start_y:={start[1]}', f'goal_x:={goal[0]}', f'goal_y:={goal[1]}']
    watch_cmd = [sys.executable, str(ROOT/'tools/observe_arrival.py'), '--goal', *map(str, goal),
                 '--seconds', str(args.wall_seconds), '--sim-seconds', str(args.sim_seconds)]
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=str(d/'roslogs'))
    save_json(d/'commands.json', dict(launch=launch_cmd, observer=watch_cmd))
    deadline = time.monotonic()+args.wall_seconds+5
    watch = launch = None
    try:
        with witness.open('w') as w, (d/'observer.stderr').open('w') as e, (d/'launch.log').open('w') as log:
            try:
                watch = subprocess.Popen(watch_cmd, stdout=w, stderr=e, env=env, start_new_session=True)
                launch = subprocess.Popen(launch_cmd, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
                while watch.poll() is None:
                    if launch.poll() is not None:
                        raise RuntimeError(f'launch exited before endpoint: {launch.returncode}')
                    if time.monotonic() >= deadline:
                        raise RuntimeError('observer wall watchdog expired')
                    time.sleep(.1)
            finally:
                stop(launch); stop(watch)
        result.update(observer_rc=watch.returncode, launch_rc=launch.returncode)
        if watch.returncode not in (0, 3):
            raise RuntimeError(f'no complete observation before watchdog (observer rc={watch.returncode})')
        saw = arrival(witness, goal) if watch.returncode == 0 else None
        if watch.returncode == 0 and saw is None:
            raise ValueError('observer exited without qualifying map-frame arrival')
        end = saw['observed_sim_s'] if saw else args.sim_seconds
        if end > args.sim_seconds:
            raise ValueError('arrival after trial deadline')
        metrics = measure(trace, entry['method'], round(end*1e9))
        result.update(metrics, outcome='arrived' if saw else 'sim_timeout', arrival=saw)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError) as exc:
        result.update(outcome='invalid', error=str(exc))
    finally:
        save_json(d/'trial.json', result)
    print(entry['id'], result['outcome'], result.get('error',''), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    cmds = p.add_subparsers(dest='command', required=True)
    r = cmds.add_parser('run'); r.add_argument('directory', type=Path)
    r.add_argument('--sim-binary', type=Path, default=ROOT/'build-ros2/omninav_sim')
    r.add_argument('--seeds', nargs='+', type=int, default=[700, 701, 702])
    r.add_argument('--scenarios', nargs='+', choices=CASES, default=list(CASES))
    r.add_argument('--repeats', type=int, default=1)
    r.add_argument('--sim-seconds', type=float, default=300)
    r.add_argument('--wall-seconds', type=float, default=600)
    r.add_argument('--domain', type=int, default=77, help='unused private localhost ROS domain')
    cmds.add_parser('report').add_argument('directory', type=Path)
    a = p.parse_args(); out = a.directory.expanduser().resolve()
    if a.command == 'run':
        a.sim_binary = a.sim_binary.expanduser().resolve()
        if (a.repeats < 1 or len(set(a.seeds)) != len(a.seeds) or len(set(a.scenarios)) != len(a.scenarios)
                or not 0 <= a.domain <= 101 or not all(v > 0 and math.isfinite(v) for v in (a.sim_seconds,a.wall_seconds))):
            p.error('invalid trial settings or duplicate blocks')
        if out.exists() or not os.access(a.sim_binary, os.X_OK) or not a.sim_binary.is_file() or not shutil.which('ros2'):
            p.error('need a NEW directory, executable ROS build, and sourced ROS 2 environment')
        plan = prepare(out, a)
        # Ensure a terminated campaign follows the same child-reaping path as Ctrl-C.
        def interrupted(signum, frame):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, interrupted)
        try:
            for entry in plan['trials']:
                execute(out, entry, a)
        except KeyboardInterrupt:
            report(out)
            return 130
    ok = report(out)
    print((out/'table1.md').read_text()); return 0 if ok else 2


if __name__ == '__main__':
    sys.exit(main())