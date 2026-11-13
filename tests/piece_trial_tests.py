#!/usr/bin/env python3
"""Step 8 regressions (docs/PIECE_TRIALS.md): Pin and Cup trials on the public
fixture and the fit/validate workflow on synthetic data.

    python3 tests/piece_trial_tests.py HEADLESS PROFILE [--quick]

Every number here is a simulator output for unmeasured piece parameters; these
tests pin the model's behaviour and its checks, not real-world accuracy.
"""
import csv
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
failures = 0


def check(ok, what):
    global failures
    print(('PASS ' if ok else 'FAIL ') + what)
    failures += not ok


def trial(test, options, expect_error=False):
    text = ','.join(f'{k}={v}' for k, v in options.items())
    done = subprocess.run([HEADLESS, PROFILE, 'piece-trial', test, text], capture_output=True, text=True, timeout=600)
    if expect_error:
        return done.returncode != 0, done.stderr
    if done.returncode != 0:
        raise SystemExit(f'piece-trial {test} {text} failed: {done.stderr.strip()}')
    result = json.loads(done.stdout.strip().splitlines()[-1])
    RUNS.append(result)
    return result


RUNS = []


def main():
    global HEADLESS, PROFILE
    HEADLESS, PROFILE = sys.argv[1], sys.argv[2]
    quick = '--quick' in sys.argv

    # Leaning release: contact alone gives the drawn balance angles.
    pin = {a: trial('stand', {'piece': 'pin', 'tilt_deg': a}) for a in (11, 12.5)}
    cup = {a: trial('stand', {'piece': 'cup', 'tilt_deg': a}) for a in (24, 28)}
    check(pin[11]['final_tilt_deg'] < .5 and pin[12.5]['final_tilt_deg'] > 60,
          f'a Pin released at 11 deg stands back up and at 12.5 deg falls (balance 11.8 deg on its tip edge): '
          f'{pin[11]["final_tilt_deg"]:.2f}, {pin[12.5]["final_tilt_deg"]:.1f}')
    check(cup[24]['final_tilt_deg'] < .5 and cup[28]['final_tilt_deg'] > 80,
          f'a Cup released at 24 deg stands back up and at 28 deg falls (balance 26.0 deg): {cup[24]["final_tilt_deg"]:.2f}, {cup[28]["final_tilt_deg"]:.1f}')
    unguarded = trial('stand', {'piece': 'pin', 'tilt_deg': 11, 'guard': 0})
    check(unguarded['final_tilt_deg'] > 9 and unguarded['checks']['all_asleep'],
          f'cause: without the lean sleep guard MuJoCo sleeps that Pin at {unguarded["final_tilt_deg"]:.1f} deg')
    held = trial('stand', {'piece': 'cup', 'tilt_deg': 20, 'rolling': .03, 'guard': 1, 'duration': 3})
    check(held['final_tilt_deg'] > 15,
          f'cause: 0.03 m Cup rolling friction holds a Cup leaning at {held["final_tilt_deg"]:.1f} deg (now refused by field validation)')
    with tempfile.TemporaryDirectory() as tmp:
        field = json.loads((ROOT / 'tests/profiles/impact_field.json').read_text())
        field['piece_types']['cup']['rolling_friction'] = .03
        path = Path(tmp) / 'field.json'
        path.write_text(json.dumps(field))
        refused, why = trial('stand', {'piece': 'cup', 'field': path}, expect_error=True)
        check(refused and 'rolling_friction above 0.005' in why, 'field validation refuses Cup rolling friction that would hold a lean')

    # Tilt board (gravity rotated slowly; sleep off as on a real board).
    board = {p: trial('tilt', {'piece': p, 'rate_deg_s': 2}) for p in ('pin', 'cup')}
    check(11 < board['pin']['tip_deg'] < 13 and 25 < board['cup']['tip_deg'] < 28,
          f'tilt board tips a Pin at {board["pin"]["tip_deg"]:.1f} deg and a Cup at {board["cup"]["tip_deg"]:.1f} deg')

    # Knock, then strike again: a free piece topples, then rolls.
    for p in ('pin', 'cup'):
        k = trial('knock', {'piece': p, 'speed': 1.0, 'second': 1.0})
        check(k['toppled'] and k['second_travel_m'] > .05, f'a 1 m/s knock at the top lays a {p} down and a second strike moves it {k["second_travel_m"]:.2f} m')
        soft = trial('knock', {'piece': p, 'speed': .05})
        check(not soft['toppled'] and soft['final_tilt_deg'] < 1, f'a 0.05 m/s knock leaves a {p} standing upright')
    # The Pin's toppling threshold is energy, not a tuned number: an impulse J at the
    # tip (82.5 mm above the centre of mass, transverse inertia I) delivers
    # J^2 (1/2m + h^2/2I); clearing the 11.8 deg tip edge lifts the centre of mass
    # 0.0825 (1/cos - 1) m. That predicts J/m = 0.085 m/s.
    first = trial('stand', {'piece': 'pin'})
    m, I, h = first['mass_kg']['pin'], 1.0068e-4, .0825
    lift = h / math.cos(math.atan(.0178 * math.cos(math.pi / 12) / h)) - h
    predicted = math.sqrt(m * 9.81 * lift / (1 / (2 * m) + h * h / (2 * I))) / m
    below, above = trial('knock', {'piece': 'pin', 'speed': round(predicted * .85, 3)}), trial('knock', {'piece': 'pin', 'speed': round(predicted * 1.3, 3)})
    check(not below['toppled'] and above['toppled'],
          f'a top knock topples a Pin between 0.85 and 1.3 times the {predicted:.3f} m/s its balance energy predicts')

    # Drops lose energy.
    d = trial('drop', {'piece': 'pin', 'height_m': .5})
    check(d['restitution'] < .5 and d['rebound_rise_m'] < .05 and d['checks']['energy_excess_j'] < 1e-3,
          f'a 0.5 m Pin drop rebounds {d["rebound_rise_m"] * 1000:.0f} mm (ratio {d["restitution"]:.2f}) and gains no energy')

    # Nested pair: together while seated, apart when drawn apart or tipped.
    up = trial('stack', {'stack': 'pair', 'pull': 'up'})
    check(up['welds_after'] == 0 and abs(up['lower_member_rise_m']) < .01,
          f'lifting the Pin out of an ungripped pair separates it (weld broke after {up["weld_broke_s"]} s); the Cup stays on the floor')
    nudge = trial('stack', {'stack': 'pair', 'pull': 'knock', 'speed': .5})
    check(nudge['welds_after'] == 1 and nudge['members_toppled'] == 0, 'a gentle knock leaves the seated pair together and upright')
    hit = trial('stack', {'stack': 'pair', 'pull': 'knock', 'speed': 1.0})
    check(hit['welds_after'] == 0 and hit['members_toppled'] == 2, 'a hard knock tips the pair and leaves two free pieces')

    # Cup with four Pins: move together only through contact; independent after knockdown.
    c = trial('cluster', {'speed': 3})
    check(c['travel_m'][3] < .001 and c['travel_m'][4] < .001 and c['welds'] == 0,
          f'striking one Pin moves only what it touches (Pins 3 and 4: {c["travel_m"][3]:.4f}, {c["travel_m"][4]:.4f} m)')
    check(c['second_travel_m'][0] > .05 and max(c['second_travel_m'][1:]) < .005,
          f'after the knockdown a strike on the Cup moves it {c["second_travel_m"][0]:.2f} m and no Pin with it')

    # Goal stacks: undisturbed stay up, a hard hit collapses them; nothing sinks through.
    for goal in (['centre'] if quick else ['low', 'high', 'centre']):
        s = trial('stack', {'goal': goal, 'stack': 'pairs4', 'duration': 4})
        check(max(m['tilt_deg'] for m in s['members']) < 1 and s['checks']['sunk_below_goal_seat_m'] < .002,
              f'four pairs stand undisturbed on the {goal} Goal (top {s["top_m"]:.3f} m)')
        hard = trial('stack', {'goal': goal, 'stack': 'pairs4', 'pull': 'knock', 'level': 1, 'speed': 2})
        check(hard['members_toppled'] >= 4 and hard['welds_after'] == 0, f'a 2 m/s hit collapses the {goal} Goal stack ({hard["members_toppled"]} of 8 down)')
        for p in ('pin', 'cup', 'pair'):
            r = trial('release', {'piece': p, 'goal': goal, 'height_m': .05})
            check(r['outcome'] == 'seated' and (r['checks']['sunk_below_goal_seat_m'] or 0) < .002, f'a centred {p} released 5 cm above the {goal} Goal seats')

    # Checks over every run above.
    worst = lambda k: max((r['checks'][k] or 0) for r in RUNS)
    check(worst('unexplained_force_n') < 1e-6, f'no force on a piece that touches nothing ({worst("unexplained_force_n"):.2g} N)')
    check(worst('field_assist_positive_work_j') == 0, 'no field assist does positive work on a piece')
    check(max((r['checks']['energy_excess_j'] or 0) for r in RUNS if 'pull=up' not in r['options']) < 1e-3, 'no run gains more than 1 mJ after its disturbance')
    check(all(r['checks']['implausible_lean'] == 'none' for r in RUNS if 'rolling=' not in r['options']), 'no piece settles at an implausible lean')

    # Fit and validate on SYNTHETIC data.
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        tool = [sys.executable, str(ROOT / 'tools/piece-eval.py')]
        common = ['--headless', HEADLESS, '--jobs', '4']
        sheet = tmp / 'synthetic.csv'
        # Which trials and outputs to synthesise (values are filled in by synth).
        template = tmp / 'rows.csv'
        template.write_text('id,split,source,test,options,quantity,value,sigma,notes\n'
            'cup-tip,train,synthetic,tilt,piece=cup;pose=stand;rate_deg_s=2,tip_deg,0,0.3,\n'
            'cup-roll-1,train,synthetic,roll,piece=cup;pose=side;speed=1;duration=6,travel_m,0,0.02,\n'
            'pin-tip,train,synthetic,tilt,piece=pin;pose=stand;rate_deg_s=2,tip_deg,0,0.3,\n'
            'cup-tip-turned,holdout,synthetic,tilt,piece=cup;pose=stand;rate_deg_s=2;heading_deg=22.5,tip_deg,0,0.5,\n'
            'cup-roll-half,holdout,synthetic,roll,piece=cup;pose=side;speed=0.5;duration=6,travel_m,0,0.02,\n'
            'cup-release-27,holdout,synthetic,stand,piece=cup;tilt_deg=27,final_tilt_deg,0,3,\n')
        subprocess.run(tool + ['synth', PROFILE, '--set', 'cup.com_fraction=0.46', '--set', 'cup.rolling_friction=0.002',
                               '--rows', str(template), '--out', str(sheet)] + common, check=True, capture_output=True)
        rows = list(csv.DictReader(sheet.open()))
        check(all(r['source'] == 'synthetic' and 'SYNTHETIC' in r['notes'] for r in rows), 'synthesised rows are labelled synthetic')
        subprocess.run(tool + ['fit', PROFILE, str(sheet), '--params', 'cup.com_fraction,cup.rolling_friction,cup.mass_kg', '--out', str(tmp / 'fit')] + common,
                       check=True, capture_output=True)
        fit = json.loads((tmp / 'fit/fit.json').read_text())
        p = fit['parameters']
        check(fit['synthetic'] and abs(p['cup.com_fraction'] - .46) < .01 and abs(p['cup.rolling_friction'] - .002) < .001,
              f'fit recovers the synthetic Cup COM fraction {p["cup.com_fraction"]:.4f} (0.46) and rolling friction {p["cup.rolling_friction"]:.4f} (0.002)')
        check(fit['reach_sigma']['cup.mass_kg'] < 1 and 'cup.mass_kg' not in fit['sigma'],
              'fit reports Cup mass as unidentifiable from tilt and roll trials')
        check('Not applied' in json.loads((tmp / 'fit/patch.json').read_text())['_note'], 'the patch is written beside the fit, not applied')
        ok = subprocess.run(tool + ['validate', PROFILE, str(sheet), '--patch', str(tmp / 'fit/patch.json')] + common, capture_output=True, text=True)
        bad = subprocess.run(tool + ['validate', PROFILE, str(sheet)] + common, capture_output=True, text=True)
        check(ok.returncode == 0 and 'SYNTHETIC' in ok.stdout, 'the fitted patch passes the held-out synthetic rows')
        check(bad.returncode != 0, 'the unfitted model fails the same held-out rows')
        leak = tmp / 'leak.csv'
        leak_rows = rows + [dict(rows[3], id='leak', split='train')]
        with leak.open('w', newline='') as f:
            w = csv.DictWriter(f, list(rows[0].keys()))
            w.writeheader()
            w.writerows(leak_rows)
        refused = subprocess.run(tool + ['fit', PROFILE, str(leak), '--params', 'cup.com_fraction', '--out', str(tmp / 'leak')] + common, capture_output=True, text=True)
        check(refused.returncode != 0 and 'leakage' in refused.stderr, 'fit refuses a train row that repeats a holdout trial')
        mixed = tmp / 'mixed.csv'
        with mixed.open('w', newline='') as f:
            w = csv.DictWriter(f, list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows + [dict(rows[0], id='real', source='real')])
        refused = subprocess.run(tool + ['fit', PROFILE, str(mixed), '--params', 'cup.com_fraction', '--out', str(tmp / 'mixed')] + common, capture_output=True, text=True)
        check(refused.returncode != 0 and 'mixes real and synthetic' in refused.stderr, 'fit refuses a sheet mixing real and synthetic rows')

    print(f'{failures} failure(s)')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
