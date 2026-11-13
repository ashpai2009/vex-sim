#!/usr/bin/env python3
"""Step 8 Pin and Cup trial matrix: run `vex-sim-headless PROFILE piece-trial` over
standing release angles, a tilt board, knocks at several heights (with a bisected
toppling threshold), rolling and spinning decay, drops, nesting seats, the Cup
with four Pins, stacks on every Goal type and releases above each Goal, then write
results.json and report.md.

    python3 tools/piece-trials.py PROFILE --out DIR [--headless BIN] [--quick] [--jobs N]

Everything is a simulator output for the profile's own (unmeasured) piece masses,
friction and contact settings, not a measurement (docs/PIECE_TRIALS.md). The
checks block of every run is aggregated: any force on a piece touching nothing,
any energy gained after a disturbance, field-assist work, penetration, sinking
through a Goal, and pieces settling at an implausible lean.
"""
import argparse
import concurrent.futures
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def trial(binary, profile, test, options):
    text = ','.join(f'{k}={v}' for k, v in options.items())
    done = subprocess.run([str(binary), str(profile), 'piece-trial', test, text], capture_output=True, text=True, timeout=600)
    if done.returncode != 0:
        raise SystemExit(f'piece-trial {test} {text} failed: {done.stderr.strip()}')
    return json.loads(done.stdout.strip().splitlines()[-1])


def matrix(quick):
    """(group, test, options) for every run; thresholds are bisected separately."""
    runs = []
    tilts = {'pin': [0, 6, 11, 12.5, 15, 30], 'cup': [0, 10, 20, 24, 28, 40]}
    if quick:
        tilts = {'pin': [11, 12.5], 'cup': [24, 28]}
    for piece, angles in tilts.items():
        for a in angles:
            runs.append(('stand', 'stand', {'piece': piece, 'tilt_deg': a}))
    for piece, pose in [('pin', 'stand'), ('pin', 'flip'), ('cup', 'stand'), ('pin', 'side'), ('cup', 'side'), ('pair', 'stand')]:
        if quick and pose in ('flip', 'side'):
            continue
        runs.append(('tilt', 'tilt', {'piece': piece, 'pose': pose}))
    if not quick:
        for piece, pose in [('pin', 'stand'), ('cup', 'stand'), ('cup', 'side')]:
            runs.append(('creep', 'tilt', {'piece': piece, 'pose': pose, 'rate_deg_s': 20, 'max_deg': 8 if piece == 'pin' else 15, 'hold_s': 3}))
    for piece in ['pin', 'cup']:
        for v in ([1, 2] if quick else [0.5, 1, 2]):
            runs.append(('roll', 'roll', {'piece': piece, 'pose': 'side', 'speed': v, 'duration': 8}))
        for pose in (['stand'] if quick else ['stand', 'side']):
            runs.append(('spin', 'spin', {'piece': piece, 'pose': pose, 'spin': 6, 'duration': 8}))
        for pose, h in ([('stand', .25)] if quick else [('stand', .10), ('stand', .25), ('stand', .50), ('flip', .25), ('side', .25), ('tilt', .25)]):
            o = {'piece': piece, 'pose': pose, 'height_m': h}
            if pose == 'tilt':
                o['tilt_deg'] = 30
            runs.append(('drop', 'drop', o))
        runs.append(('knock', 'knock', {'piece': piece, 'speed': 1.0, 'second': 1.0}))
    runs.append(('drop', 'drop', {'piece': 'pair', 'height_m': .25}))
    for combo in ['pin_in_cup', 'cup_on_pin', 'pin_on_pin', 'cup_on_cup']:
        runs.append(('nest', 'nest', {'combo': combo}))
    for pull, o in [('up', {}), ('slide', {'speed': 1.5}), ('knock', {'speed': .5}), ('knock', {'speed': 1.0})]:
        runs.append(('pair', 'stack', dict({'stack': 'pair', 'pull': pull}, **o)))
        if pull != 'slide' and not quick:
            runs.append(('pair', 'stack', dict({'stack': 'pair', 'pull': pull, 'weld': 0}, **o)))
    for v in ([1.5] if quick else [0.5, 1.5, 3]):
        runs.append(('cluster', 'cluster', {'speed': v}))
    for goal in ['low', 'high', 'centre']:
        for stack in (['pairs4'] if quick else ['pin', 'cup', 'pairs1', 'pairs2', 'pairs4']):
            runs.append(('stack', 'stack', {'goal': goal, 'stack': stack, 'duration': 4}))
        for v in ([2.0] if quick else [0.5, 2.0]):
            runs.append(('collapse', 'stack', {'goal': goal, 'stack': 'pairs4', 'pull': 'knock', 'level': 1, 'speed': v}))
        for piece in ['pin', 'cup', 'pair']:
            for off in ([0, .02] if quick else [0, .01, .02, .03]):
                runs.append(('release', 'release', {'piece': piece, 'goal': goal, 'height_m': .05, 'offset_m': off}))
        if not quick:
            # Released leaning, as a claw with tilted flex axles delivers them (base centred).
            for piece in ['pin', 'cup']:
                for lean in [10, 20]:
                    runs.append(('release', 'release', {'piece': piece, 'goal': goal, 'height_m': .01, 'tilt_deg': lean}))
    return runs


def threshold(binary, profile, piece, height):
    """Smallest knock speed (to 0.01 m/s) at `height` that leaves the piece lying.

    Toppling is not monotonic in speed (a hard enough knock tumbles a Cup end over
    end back onto its other rim), so scan up in 0.1 m/s steps for the first
    toppling speed, then bisect below it."""
    def down(v):
        return trial(binary, profile, 'knock', {'piece': piece, 'speed': v, 'height_m': height})['toppled']
    lo = 0.0
    for k in range(1, 31):
        v = round(.1 * k, 2)
        if down(v):
            hi = v
            break
        lo = v
    else:
        return None
    while hi - lo > .01:
        mid = round((lo + hi) / 2, 3)
        if down(mid):
            hi = mid
        else:
            lo = mid
    return round(hi, 3)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('profile', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--headless', type=Path, default=ROOT / 'build' / 'vex-sim-headless')
    parser.add_argument('--quick', action='store_true', help='a small subset (CTest)')
    parser.add_argument('--jobs', type=int, default=4)
    args = parser.parse_args()
    runs = matrix(args.quick)
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        results = list(pool.map(lambda r: (r[0], trial(args.headless, args.profile, r[1], r[2])), runs))
        heights = {'pin': [.165, .124, .0825, .041], 'cup': [.1645, .123, .08225, .041]}
        if args.quick:
            heights = {'pin': [.165], 'cup': [.1645]}
        jobs = {(p, h): pool.submit(threshold, args.headless, args.profile, p, h) for p, hs in heights.items() for h in hs}
        thresholds = {f'{p}@{h}': f.result() for (p, h), f in jobs.items()}
    args.out.mkdir(parents=True, exist_ok=True)
    data = {'profile': str(args.profile), 'quick': args.quick, 'runs': [{'group': g, **r} for g, r in results], 'knock_thresholds_m_s': thresholds}
    (args.out / 'results.json').write_text(json.dumps(data, indent=1) + '\n')
    report = render(data)
    (args.out / 'report.md').write_text(report)
    print(report)
    return 0


def fmt(v, digits=3):
    if v is None:
        return '—'
    if isinstance(v, bool):
        return 'yes' if v else 'no'
    if isinstance(v, float):
        return f'{v:.{digits}f}'
    return str(v)


def opts(r):
    return r['options'].replace(',', ', ')


def render(data):
    runs = data['runs']
    first = runs[0]
    L = [f'# Pin and Cup trials: {first["profile"]}', '',
         'Simulator outputs for unmeasured piece parameters (docs/PIECE_TRIALS.md); not real-world accuracy.',
         f'Pin {first["mass_kg"]["pin"]} kg, Cup {first["mass_kg"]["cup"]} kg; friction {json.dumps(first["friction"])}; '
         f'geometric balance angles Pin {first["balance_deg"]["pin"]:.1f}°, Cup {first["balance_deg"]["cup"]:.1f}°.', '']

    def group(name):
        return [r for g, r in ((r['group'], r) for r in runs) if g == name]

    L += ['## Released at a lean', '', '| piece | start tilt ° | final tilt ° | fell | settle s |', '| --- | --- | --- | --- | --- |']
    for r in group('stand'):
        L.append(f'| {r["pieces"][0]} | {fmt(r["start_tilt_deg"], 1)} | {fmt(r["final_tilt_deg"], 2)} | {fmt(r["fell"])} | {fmt(r["settle_s"], 2)} |')
    L += ['', '## Tilt board (1°/s, sleep off)', '', '| options | tips at ° | base slides at ° | rolls at ° |', '| --- | --- | --- | --- |']
    for r in group('tilt'):
        L.append(f'| {opts(r)} | {fmt(r["tip_deg"], 1)} | {fmt(r["slide_deg"], 1)} | {fmt(r["roll_deg"], 1)} |')
    if group('creep'):
        L += ['', 'Friction creep with the board held (MuJoCo soft friction; real static friction would hold):', '',
              '| options | creep mm/s |', '| --- | --- |']
        for r in group('creep'):
            L.append(f'| {opts(r)} | {fmt(r["creep_m_s"] * 1000 if r["creep_m_s"] is not None else None, 3)} |')
    L += ['', '## Knocks', '', 'Smallest knock (speed given to a free piece, m/s) that leaves it lying, by strike height above its base:', '',
          '| piece @ height m | threshold m/s |', '| --- | --- |']
    for k, v in data['knock_thresholds_m_s'].items():
        L.append(f'| {k} | {fmt(v, 2)} |')
    L += ['', '| options | toppled | travel m | second strike travel m |', '| --- | --- | --- | --- |']
    for r in group('knock'):
        L.append(f'| {opts(r)} | {fmt(r["toppled"])} | {fmt(r["travel_m"])} | {fmt(r.get("second_travel_m"))} |')
    L += ['', '## Rolling and spinning decay', '', '| options | travel m | stops after s | half speed after s |', '| --- | --- | --- | --- |']
    for r in group('roll') + group('spin'):
        L.append(f'| {r["test"]} {opts(r)} | {fmt(r["travel_m"])} | {fmt(r["stop_s"], 2)} | {fmt(r["half_speed_s"], 3)} |')
    L += ['', '## Drops', '', '| options | impact m/s | rebound ratio | rebound rise mm | bounces | ends | max penetration mm |',
          '| --- | --- | --- | --- | --- | --- | --- |']
    for r in group('drop'):
        L.append(f'| {r["pieces"]} {opts(r)} | {fmt(r["impact_speed_m_s"], 2)} | {fmt(r["restitution"], 2)} | {fmt(r["rebound_rise_m"] * 1000, 1)} | '
                 f'{r["bounces"]} | {r["final_up"]} | {fmt(r["checks"]["max_penetration_m"] * 1000, 1)} |')
    L += ['', '## Nesting seats (contact only)', '', '| combination | seat above lower centre m | radial mm | upright |', '| --- | --- | --- | --- |']
    for r in group('nest'):
        top = r['members'][-1]
        L.append(f'| {opts(r)} | {fmt(top["seat_above_lower_m"], 4)} | {fmt(top["radial_m"] * 1000, 2)} | {fmt(top["tilt_deg"] < 2)} |')
    L += ['', '## Nested pair: pull, slide, knock', '', '| options | weld broke after s | members toppled | Cup rise m |', '| --- | --- | --- | --- |']
    for r in group('pair'):
        L.append(f'| {opts(r)} | {fmt(r["weld_broke_s"])} | {r["members_toppled"]} | {fmt(r["lower_member_rise_m"])} |')
    L += ['', '## Cup with four Pins', '', '| options | travel per member (Cup, Pins 1-4) m | Cup tilt ° | Cup-only strike travel m |', '| --- | --- | --- | --- |']
    for r in group('cluster'):
        L.append(f'| {opts(r)} | {", ".join(fmt(t) for t in r["travel_m"])} | {fmt(r["cup_tilt_deg"], 1)} | {", ".join(fmt(t) for t in r["second_travel_m"])} |')
    L += ['', '## Stacks on Goals (undisturbed, 4 s)', '', '| options | top m | worst tilt ° | welds |', '| --- | --- | --- | --- |']
    for r in group('stack'):
        L.append(f'| {opts(r)} | {fmt(r["top_m"])} | {fmt(max(m["tilt_deg"] for m in r["members"]), 2)} | {r["welds"]} |')
    L += ['', '| collapse: options | members toppled | welds after |', '| --- | --- | --- |']
    for r in group('collapse'):
        L.append(f'| {opts(r)} | {r["members_toppled"]} of {len(r["members"])} | {r["welds_after"]} |')
    L += ['', '## Releases above a Goal (from rest; offset and lean of the base)', '',
          '| piece | goal | height above rim m | base offset m | lean ° | outcome | final tilt ° | radial mm |', '| --- | --- | --- | --- | --- | --- | --- | --- |']
    for r in group('release'):
        o = dict(kv.split('=') for kv in r['options'].split(','))
        L.append(f'| {o["piece"]} | {o["goal"]} | {o["height_m"]} | {o.get("offset_m", "0")} | {o.get("tilt_deg", "0")} | {r["outcome"]} | '
                 f'{fmt(r["final_tilt_deg"], 1)} | {fmt(r["radial_m"] * 1000, 1)} |')
    worst = lambda key: max((r['checks'][key] or 0) for r in runs)
    hangs = [f'{r["test"]} {opts(r)}: {r["checks"]["implausible_lean"]} at {r["checks"]["implausible_lean_deg"]:.1f}°' for r in runs if r['checks']['implausible_lean'] != 'none']
    sunk = max((r['checks']['sunk_below_goal_seat_m'] or 0) for r in runs)
    L += ['', '## Checks over every run', '',
          f'- Largest force on a piece touching nothing, beyond gravity: {worst("unexplained_force_n"):.3g} N; torque {worst("unexplained_torque_nm"):.3g} N m '
          '(free-flight angular momentum drift of the implicit integrator is about 1e-3 N m on a fast-spinning Pin).',
          f'- Field-assist positive work: {worst("field_assist_positive_work_j"):.3g} J.',
          f'- Largest energy gain after a disturbance (excluding imposed pulls): {max((r["checks"]["energy_excess_j"] or 0) for r in runs if r.get("pull") != "up"):.3g} J.',
          f'- Deepest penetration: {worst("max_penetration_m") * 1000:.1f} mm; deepest sink below a Goal seat: {sunk * 1000:.1f} mm.',
          '- Implausible leans: ' + ('; '.join(hangs) if hangs else 'none') + '.', '']
    return '\n'.join(L)


if __name__ == '__main__':
    sys.exit(main())
