#!/usr/bin/env python3
"""CTest `impact-eval`: the Step 5 comparison tooling, on synthetic data only.

Checks that one metric definition reads known answers off a constructed series,
that simulator-made trials replayed through `compare` pass while exaggerated ones
fail, that only tracked, scaled, >= 120 fps footage can PASS, and that malformed
manifests and a profile mass that disagrees with the weighed robot are refused.
"""
import importlib.util
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / 'tools/impact-eval.py'
FIXTURE = ROOT / 'tests/profiles/impact_tank.json'
failures = []


def check(condition, message):
    print(('PASS ' if condition else 'FAIL ') + message)
    if not condition:
        failures.append(message)


def tool(*args, env):
    return subprocess.run([sys.executable, str(TOOL), *map(str, args)], capture_output=True, text=True, env=env, timeout=900)


def main():
    env = dict(os.environ, VEXSIM_HEADLESS=sys.argv[1])
    spec = importlib.util.spec_from_file_location('impact_eval', TOOL)
    ie = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ie)

    with tempfile.TemporaryDirectory() as scratch:
        scratch = Path(scratch)
        # Known answers: approach 0.8 m/s, contact at t = 1 s, retreat at 0.1 m/s, a 4 mm
        # rise and 2 degree pitch spike, sampled at 240 fps.
        series = scratch / 'known.csv'
        rows = ['time_s,along_m,rise_m,pitch_deg,roll_deg,max_wheel_lift_m']
        for i in range(480):
            t = i / 240
            along = .8 * (t - 1) if t < 1 else -.1 * (t - 1)
            bump = .004 if 1.05 <= t <= 1.1 else 0
            rows.append(f'{t},{along},{bump},{bump * 500},{0},{bump * 2}')
        series.write_text('\n'.join(rows) + '\n')
        m = ie.metrics(ie.read_series(series, 1.0))
        check(abs(m['pre_impact_speed_m_s'] - .8) < 1e-6, f'approach speed read off the series ({m["pre_impact_speed_m_s"]:.4f})')
        check(abs(m['rebound_speed_m_s'] - .1) < 1e-6, f'rebound speed read off the series ({m["rebound_speed_m_s"]:.4f})')
        check(abs(m['peak_rise_m'] - .004) < 1e-9 and abs(m['peak_pitch_deg'] - 2) < 1e-9 and abs(m['peak_wheel_lift_m'] - .008) < 1e-9,
              'peak rise, pitch and wheel lift read off the series')
        check(abs(m['restitution'] - .125) < 1e-6, 'restitution is rebound over approach')

        # The simulator's own trace goes through the same code and agrees with the harness.
        trace = scratch / 'sim.csv'
        out = subprocess.run([sys.argv[1], str(FIXTURE), 'impact', 'wall', f'speed=0.8,lift=1,trace_file={trace}'],
                             capture_output=True, text=True, timeout=300)
        harness = json.loads(out.stdout)
        sm = ie.metrics(ie.read_series(trace))
        check(abs(sm['pre_impact_speed_m_s'] - harness['pre_impact_speed_m_s']) < .02,
              f'trace approach speed matches the harness ({sm["pre_impact_speed_m_s"]:.3f} vs {harness["pre_impact_speed_m_s"]:.3f})')
        check(abs(sm['peak_rise_m'] - harness['peak_rise_m']) < .0005 and abs(sm['peak_wheel_lift_m'] - harness['peak_wheel_lift_m']) < .0005,
              'trace rise and wheel lift match the harness')

        # Synthetic trials made by the simulator itself pass; exaggerated ones fail.
        same, worse = scratch / 'same', scratch / 'worse'
        check(tool('synth', FIXTURE, same, env=env).returncode == 0, 'synth writes simulator-made trials')
        result = tool('compare', same / 'impact-trials.json', FIXTURE, same / 'out', env=env)
        report = json.loads((same / 'out/impact-report.json').read_text())
        check(result.returncode == 0 and all(t['verdict'] == 'PASS' for t in report['trials']),
              'trials the simulator made itself PASS, through tracking noise')
        tool('synth', FIXTURE, worse, '--scale', '3', env=env)
        result = tool('compare', worse / 'impact-trials.json', FIXTURE, worse / 'out', env=env)
        report = json.loads((worse / 'out/impact-report.json').read_text())
        failed = sum(t['verdict'] == 'FAIL' for t in report['trials'])
        check(result.returncode == 1 and failed >= 2, f'a real response three times the simulator\'s FAILs ({failed} of 3)')

        # Only tracked, scaled, high-rate footage can PASS.
        manifest = json.loads((same / 'impact-trials.json').read_text())
        low = dict(manifest, video={'fps': 60, 'scale': 'stated'})
        (same / 'low.json').write_text(json.dumps(low))
        tool('compare', same / 'low.json', FIXTURE, same / 'low', env=env)
        verdicts = {t['verdict'] for t in json.loads((same / 'low/impact-report.json').read_text())['trials']}
        check(verdicts <= {'INDICATIVE', 'INDICATIVE FAIL'}, f'60 fps footage is only indicative ({sorted(verdicts)})')
        first = {k: v for k, v in manifest['trials'][0].items() if k not in ('tracked', 'contact_time_s')}
        stated = dict(manifest, trials=[dict(first, measured={'rebound_speed_m_s': .05, 'peak_rise_m': .001})])
        (same / 'stated.json').write_text(json.dumps(stated))
        tool('compare', same / 'stated.json', FIXTURE, same / 'stated', env=env)
        verdicts = {t['verdict'] for t in json.loads((same / 'stated/impact-report.json').read_text())['trials']}
        check(verdicts <= {'INDICATIVE', 'INDICATIVE FAIL'}, 'stated values without a tracking CSV are only indicative')

        # Refusals.
        for change, why in [({'mass_kg': 9.0}, 'a profile mass more than 2% from the weighed robot'),
                            ({'format': 'something-else'}, 'a manifest of the wrong format')]:
            (same / 'bad.json').write_text(json.dumps(dict(manifest, **change)))
            r = tool('compare', same / 'bad.json', FIXTURE, same / 'bad', env=env)
            check(r.returncode == 2, f'refuses {why}')
        for trial_change, why in [({'scenario': 'cliff'}, 'an unknown scenario'), ({'options': {'speed': 2}}, 'speed as an option'),
                                  ({'approach_speed_m_s': 0}, 'a missing approach speed'), ({'id': manifest['trials'][1]['id']}, 'duplicate ids')]:
            trials = [dict(manifest['trials'][0], **trial_change)] + manifest['trials'][1:]
            (same / 'bad.json').write_text(json.dumps(dict(manifest, trials=trials)))
            r = tool('compare', same / 'bad.json', FIXTURE, same / 'bad', env=env)
            check(r.returncode == 2, f'refuses {why}')
        check(tool('template', scratch / 'template', env=env).returncode == 0 and (scratch / 'template/impact-trials.json').is_file(),
              'template writes an example manifest and tracking CSV')
        # The template itself is a valid manifest.
        ie.load_trials(scratch / 'template/impact-trials.json')
        check(True, 'the template manifest validates')

    if failures:
        print(f'{len(failures)} impact-eval check(s) failed')
        return 1
    print('all impact-eval checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
