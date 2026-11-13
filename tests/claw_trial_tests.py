#!/usr/bin/env python3
"""Step 6 claw trial regressions on the public synthetic fixture.

    python3 tests/claw_trial_tests.py build/vex-sim-headless

Runs `claw-trial` on tests/profiles/claw_trial_tank.json (no private CAD): pick-up,
carry, release and scoring of a Pin, a Cup and a nested pair; failed approaches;
the one-Pin-one-Cup capacity; and the cause test for retained grip (a rigid jaw
drops what a flex-wheel-compliant jaw carries). Every trial must also keep the
Step 5 guarantees: nothing moves before it is touched, nothing is launched.
These pass/fail lines describe the simulator, not the real robot.
"""
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / 'tests' / 'profiles' / 'claw_trial_tank.json'
failures = 0


def check(ok, what):
    global failures
    print(('PASS ' if ok else 'FAIL ') + what)
    if not ok:
        failures += 1


def trial(binary, piece, profile=FIXTURE, **options):
    options.setdefault('pivot', 'min')
    text = ','.join(f'{k}={v}' for k, v in options.items())
    done = subprocess.run([str(binary), str(profile), 'claw-trial', piece, text], capture_output=True, text=True, timeout=300)
    if done.returncode != 0:
        raise SystemExit(f'claw-trial {piece} {text} failed: {done.stderr.strip()}')
    result = json.loads(done.stdout.strip().splitlines()[-1])
    # Step 5 guarantees on every trial.
    check(result['moved_before_contact_m'] <= .005 and result['reason'] not in ('phantom_contact', 'launched'),
          f'{piece} {text}: no phantom contact or launch ({result["moved_before_contact_m"] * 1000:.1f} mm before contact)')
    return result


def main():
    binary = Path(sys.argv[1])

    # Pick-up and carry of each piece, entering between the flex wheels.
    # The flange band is chaotic on this fixture: across grip 0.06-0.075 m, two speeds and a
    # 5 mm offset the Pin carries in 3-4 of 12 trials with or without the posture torque
    # Step 8 removed (docs/PIECE_TRIALS.md). 0.075 m (still below the 82.5 mm flange)
    # carries in both, so the check is not a coin toss.
    pin = trial(binary, 'pin', task='carry', grip_z=.075)
    check(pin['success'], f'a Pin gripped just below its flange is picked up, carried and released ({pin["reason"]})')
    check(pin['first_contact'].startswith('flex'), 'the Pin is first touched by a flex wheel, through the opening')
    check(pin.get('held_axis_tilt_deg', 90) < 10, 'and is carried upright')
    cup = trial(binary, 'cup', task='carry', grip_z=.065)
    check(cup['success'] and cup['carry_shift_m'] < .03, f'a Cup carries through drive, turn and hard stops ({cup["reason"]})')
    check(cup['dragged_on_release_m'] < .02, 'and releases cleanly, not dragged by the opening claw')
    pair = trial(binary, 'pair', task='carry', grip_z=.10)
    check(pair['success'] and pair.get('pair_nested_after_release') == 1,
          f'a nested Pin-in-Cup pair is carried and released still nested ({pair["reason"]})')

    # Scoring: released over a Goal, it rests on the Goal, upright and centred.
    for goal in ('low', 'high'):
        scored = trial(binary, 'cup', task='score', goal=goal, grip_z=.065)
        check(scored['success'] and scored['goal_centre_error_m'] < .02,
              f'a Cup is scored on the {goal} Goal ({scored["reason"]})')
        check('blocked_by_detail' in scored,
              'every trial reports which proxies blocked a Goal approach (empty when none did)')
        check('touched_after_release' in scored and (scored['reason'] != 'dragged_on_release'
                                                     or scored['touched_after_release'] == 1),
              'a drag on release is only called one when the robot touched the piece while backing off')

    # Geometry decides failures; nothing pulls a piece in from outside the mouth.
    far = trial(binary, 'pin', task='pickup', grip_z=.065, offset=.07)
    check(not far['success'] and far['held_pins'] == 0, f'a Pin 7 cm off the mouth is not captured ({far["reason"]})')
    closed = trial(binary, 'cup', task='pickup', grip_z=.065, jaws='closed')
    check(not closed['success'], f'driving in with the jaws closed captures nothing ({closed["reason"]})')
    cone = trial(binary, 'pin', task='pickup', grip_z=.10)
    check(not cone['success'], 'a Pin squeezed above its flange, where it narrows upward, slides out (no forced hold)')
    retrieve = trial(binary, 'pin', task='retrieve', goal='low', grip_z=.065)
    check(not retrieve['success'], 'a Pin seated deep in a low Goal socket is not pulled out through the Goal')

    # Capacity: one Pin and one Cup at most.
    for second in ('pin', 'cup'):
        two = trial(binary, 'pin', task='capacity', second=second, grip_z=.065)
        check(two['held_pins'] <= 1 and two['held_cups'] <= 1, f'two pieces side by side: at most one Pin and one Cup held (pin+{second})')

    # Cause test: the grip a jaw keeps after the close button is let go lives in the
    # flex wheels' compression (series_stiffness). With a rigid jaw it is lost.
    with tempfile.TemporaryDirectory() as tmp:
        shutil.copy(ROOT / 'tests' / 'profiles' / 'impact_field.json', tmp)
        profile = json.loads(FIXTURE.read_text())
        for body in profile['bodies']:
            if body['name'] == 'jaw':
                body.pop('series_stiffness'); body.pop('_series_stiffness', None)
        rigid = Path(tmp) / 'rigid.json'
        rigid.write_text(json.dumps(profile))
        lost = trial(binary, 'pin', profile=rigid, task='carry', grip_z=.065)
        check(not lost['success'], f'with a rigid jaw the released Pin is not carried ({lost["reason"]})')
        kept = trial(binary, 'pin', profile=rigid, task='carry', grip_z=.065, squeeze='hold')
        check(kept['success'], 'while keeping the close button pressed still carries it')

    if failures:
        print(f'{failures} claw trial check(s) failed', file=sys.stderr)
        return 1
    print('all claw trial checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
