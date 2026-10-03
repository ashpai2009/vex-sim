"""What an imported robot still has not proven, checked on the synthetic Onshape fixtures.

The mated-assembly import (tools/import-onshape.py) ends with "imported. Drive it",
and the robot does drive. This suite asks the other question: which of the
numbers and wirings in that drivable profile were stated by an input a person can
check, and which were guessed without saying so.

Two kinds of assertion:

  check  an honesty guarantee the importer keeps today. Failing means a
         regression: something unverified now looks verified.
  gap    a known place where an unverified value is NOT flagged. It is listed in
         docs/IMPORT_YOUR_ROBOT.md under "Known review gaps". When a gap closes,
         this suite fails on purpose so the fix also turns it into a check and the
         documentation stops warning about it.

No physics is run (the importer is pointed at a missing simulator), so the suite
takes seconds.

    python3 tests/import_review_gaps_tests.py
"""
import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tests'))
import onshape_fixture  # noqa: E402

failures = []
open_gaps = []


def check(condition, why):
    if not condition:
        failures.append(why)
    print(('PASS ' if condition else 'FAIL ') + why)
    return condition


GAPS_DOC = ROOT / 'docs/IMPORT_YOUR_ROBOT.md'
GAPS_TABLE = GAPS_DOC.read_text().split('## Known review gaps', 1)[-1].split('\n## ', 1)[0]


def gap(still_open, why, row, exercised=True):
    """A documented gap. Open is expected; closed means docs and tests need updating.

    `row` is the bold text of its row in docs/IMPORT_YOUR_ROBOT.md "Known review
    gaps", which must exist while the gap is open, so the test and the table
    change together. `exercised` is False when the fixture no longer reaches
    the case at all, which is not evidence that the importer was fixed.
    """
    if not exercised:
        failures.append('gap not exercised: ' + why)
        print('FAIL the fixture no longer exercises this gap; fix the fixture, not the gap: ' + why)
        return
    documented = f'**{row}' in GAPS_TABLE
    if still_open:
        open_gaps.append(why)
        print('GAP  ' + why)
        if not documented:
            failures.append('undocumented gap: ' + row)
            print(f'FAIL open gap has no "Known review gaps" row starting **{row}')
    else:
        failures.append('gap closed: ' + why)
        print('FAIL gap closed -- turn this into a check() and remove its row **' + row + '** from '
              'docs/IMPORT_YOUR_ROBOT.md "Known review gaps": ' + why)


def import_tank(work, edit=None):
    """Import the tank-lift fixture, optionally editing its program first."""
    onshape_fixture.tank_robot(work / 'onshape')
    program = work / 'onshape' / 'program.cpp'
    if edit:
        program.write_text(edit(program.read_text()))
    command = [sys.executable, ROOT / 'tools/import-onshape.py', work / 'pkg', '--fetched', work / 'onshape',
               '--program', program, '--simulator', work / 'no-simulator']
    result = subprocess.run([str(c) for c in command], capture_output=True, text=True)
    package = work / 'pkg'
    profile = json.loads((package / 'robot.json').read_text()) if (package / 'robot.json').exists() else None
    report = (package / 'IMPORT_REPORT.md').read_text() if (package / 'IMPORT_REPORT.md').exists() else ''
    return result, package, profile, report


def check_these(report):
    return report.split('## Check these', 1)[1] if '## Check these' in report else ''


def motor(profile, assignment):
    return next((m for m in profile['motors'] if m['assignment'] == assignment), {})


def baseline(work):
    result, package, profile, report = import_tank(work)
    if not check(result.returncode == 0 and profile, 'the unedited tank-lift fixture imports'):
        print(result.stdout[-2000:] + result.stderr[-2000:])
        return
    provisional = set(profile.get('provisional', []))

    # Guarantees kept today.
    check('drivetrain.reversed' in provisional,
          'the program\'s drive reversal flags are not copied and are marked provisional')
    controls = json.loads((package / 'controls.json').read_text())
    check(controls.get('reviewed') is False, 'controls read from the program are recorded as unreviewed')
    check({'drive_friction', 'efficiency', 'rolling_resistance', 'height_m'} <= provisional,
          'friction, efficiency, rolling resistance and base height are marked provisional')
    check(all(f'bodies.{b["name"]}.reflected_inertia' in provisional for b in profile['bodies']
              if b.get('output_per_motor_rev')),
          'every motor-driven body\'s reflected inertia is marked provisional')
    check('faces +Y' in check_these(report), 'the guessed forward direction is listed under "Check these"')
    check('rack relation' in check_these(report),
          'a lift ratio read from a rack relation is listed under "Check these"')
    check('shared by part volume' in check_these(report),
          'per-mechanism mass shared by part volume is listed under "Check these"')

    # Closed review gaps: each was once a value taken from CAD or code without a flag.
    bodies = {b['name']: b for b in profile['bodies']}
    limited = [n for n, b in bodies.items() if b.get('hold', True) and 'min' in b]
    check(bool(limited) and all(f'bodies.{n}.travel' in provisional for n in limited),
          'joint travel copied from Onshape mate limits is marked provisional (bodies.NAME.travel); it is the '
          'CAD designer\'s stop, not a measured one')
    check('mate limits' in check_these(report) and all(n in check_these(report) for n in limited),
          'and every joint whose travel came from mate limits is named under "Check these"')
    headless = (ROOT / 'apps/simulator/headless.cpp').read_text()
    check('measured limits' not in headless,
          'the mechanisms check no longer calls travel from the profile "measured limits"')
    direct = [n for n, b in bodies.items() if b.get('output_per_motor_rev') == 1.0]
    check(bool(direct) and all(n in check_these(report) and f'bodies.{n}.output_per_motor_rev' in provisional
                               for n in direct),
          'a motor coaxial with its joint (taken as 1:1) is under "Check these" and its ratio is provisional')
    check({'motors.port', 'motors.cartridge_rpm'} <= provisional,
          'motor ports and cartridges read from an unreviewed program are in the profile\'s provisional list')
    # Keyed on the profile, not the report's wording: rewording alone is not a fix.
    check('mass_kg' in provisional and 'right in total' not in report and '--mass-kg' in check_these(report),
          'Onshape\'s total mass is provisional, not called "right in total", and the report says to weigh '
          'the robot and pass --mass-kg')
    check('Pin/Cup' in check_these(report) and 'not inferred' in check_these(report),
          'the report says game-piece handling of an imported intake or claw is not inferred from mates')
    setup = json.loads((package / 'setup.json').read_text())
    check(set(setup.get('provisional', [])) <= provisional,
          'setup.json lists the provisional values it handed on, so a person can remove one once measured')
    check(len(profile['provisional']) <= 32, 'the provisional list fits the simulator\'s 32-entry limit')

    # The package manifest: an import can be verified and its review recorded.
    manifest_path = package / 'package.json'
    if check(manifest_path.exists(), 'import-onshape.py writes a package.json'):
        manifest = json.loads(manifest_path.read_text())
        unreviewed = manifest['review'].get('unreviewed', [])
        check(manifest['review']['state'] == 'unreviewed' and set(profile['provisional']) <= set(unreviewed)
              and any('controls.json' in item for item in unreviewed),
              'package.json starts unreviewed and lists every provisional value and the unreviewed controls')
        check(all(not Path(entry['path']).is_absolute() for entry in manifest['source'].values())
              and any(kind.startswith('program') for kind in manifest['source']),
              'package.json records the program and CAD it came from by relative path')
        tool = [sys.executable, str(ROOT / 'tools/robot-package.py')]
        verified = subprocess.run(tool + ['verify', str(package)], capture_output=True, text=True)
        check(verified.returncode == 0, 'robot-package.py verify accepts the imported package')
        if verified.returncode:
            print(verified.stdout[-2000:])
        refused = subprocess.run(tool + ['seal', str(package), '--reviewed-by', 'test'],
                                 capture_output=True, text=True)
        check(refused.returncode == 1 and 'without a measurement' in refused.stdout,
              'seal refuses while imported values are unreviewed, and says which')
        sealed = subprocess.run(tool + ['seal', str(package), '--reviewed-by', 'test', '--accept-review'],
                                capture_output=True, text=True)
        manifest = json.loads(manifest_path.read_text())
        check(sealed.returncode == 0 and manifest['review']['state'] == 'reviewed'
              and manifest['review'].get('accepted_unverified') == unreviewed,
              'seal --accept-review records the review and which values were accepted unmeasured')

    # A weighing replaces Onshape's sum, and the review starts again for the new profile.
    weighed = subprocess.run([sys.executable, str(ROOT / 'tools/import-onshape.py'), str(package), '--rebuild',
                              '--mass-kg', '6.4', '--simulator', str(work / 'no-simulator')],
                             capture_output=True, text=True)
    if check(weighed.returncode == 0, 'a --rebuild with --mass-kg completes'):
        reweighed = json.loads((package / 'robot.json').read_text())
        check(reweighed['mass_kg'] == 6.4 and 'mass_kg' not in reweighed['provisional'],
              '--mass-kg takes the total mass off the provisional list')
        check(json.loads(manifest_path.read_text())['review']['state'] == 'unreviewed',
              'and a re-import resets the recorded review, since the profile changed')
    else:
        print(weighed.stdout[-2000:] + weighed.stderr[-2000:])


def anonymous_motors(work):
    """Two mechanism motors whose names say nothing, declared in the opposite order.

    The claw motor is on port 8 and bound to L1/L2; the intake is on port 9 and bound
    to Y/B. Neither name nor cartridge distinguishes them, so the importer has no
    evidence for either pairing.
    """
    def edit(text):
        text = text.replace('claw(8, pros::MotorGearset::red)', 'm9(8, pros::MotorGearset::green)')
        text = text.replace('intake(9, pros::MotorGearset::blue)', 'm8(9, pros::MotorGearset::green)')
        return text.replace('claw.move', 'm9.move').replace('intake.move', 'm8.move')
    result, package, profile, report = import_tank(work, edit)
    if not check(result.returncode == 0 and profile, 'a program with anonymous mechanism motors still imports'):
        print(result.stdout[-2000:] + result.stderr[-2000:])
        return
    claw, intake = motor(profile, 'claw_pivot'), motor(profile, 'intake_roller')
    provisional = set(profile.get('provisional', []))
    listed = check_these(report)
    # A tie-break that happens to pick right is still a guess, so it must be flagged
    # whichever way it went.
    check(bool(claw and intake) and 'tie-break' in listed and 'claw_pivot' in listed and 'intake_roller' in listed,
          'mechanism motors with uninformative names paired by tie-break are listed under "Check these"')
    check({'bodies.claw_pivot.motor', 'bodies.intake_roller.motor'} <= provisional,
          'and both pairings are provisional in the profile')
    check('(unconfirmed)' in report.split('## Bodies', 1)[-1].split('##', 1)[0],
          'and the report\'s body table marks the pairing unconfirmed')
    if not (claw.get('port') == 9 and intake.get('port') == 8):
        print('note: the tie-break paired the anonymous motors correctly this time')

    check(re.search(r'claw_pivot: the CAD motor part is a 100 rpm \(red\) cartridge but the program declares '
                    r'"m\d" as 200 rpm', listed) is not None and 'bodies.claw_pivot.cartridge_rpm' in provisional,
          'a CAD motor cartridge that disagrees with the program is reported, not silently overridden, '
          'and marked provisional')


def matching_cartridges(work):
    """The unedited program agrees with the CAD's cartridges; nothing is reported.

    Guards the cartridge reading: "36:1" must not be read as "6:1".
    """
    result, package, profile, report = import_tank(work)
    if not check(result.returncode == 0 and profile, 'the unedited fixture imports for the cartridge check'):
        return
    check('cartridge but the program' not in check_these(report)
          and not any(entry.endswith('.cartridge_rpm') and entry.startswith('bodies.')
                      for entry in profile['provisional']),
          'a red 36:1 CAD motor matches a red program motor: no cartridge disagreement is reported')
    check('tie-break' not in check_these(report),
          'motors whose names match their mechanisms are not reported as tie-breaks')


def missing_program(work):
    onshape_fixture.tank_robot(work / 'onshape')
    command = [sys.executable, ROOT / 'tools/import-onshape.py', work / 'pkg', '--fetched', work / 'onshape',
               '--simulator', work / 'no-simulator']
    result = subprocess.run([str(c) for c in command], capture_output=True, text=True)
    text = result.stdout + result.stderr
    check(result.returncode != 0 and 'no button reaches it' in text,
          'without a program the import refuses and names each mechanism no button reaches')
    check(not (work / 'pkg' / 'robot.json').exists() or 'no button' in text,
          'and does not present an unbound robot as imported')


def main():
    work = Path(tempfile.mkdtemp(prefix='vexsim-review-gaps-'))
    try:
        for name, case in (('baseline', baseline), ('anonymous', anonymous_motors), ('cartridges', matching_cartridges),
                           ('noprogram', missing_program)):
            print(f'\n--- {name} ---')
            (work / name).mkdir()
            case(work / name)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print(f'\n{len(open_gaps)} known review gap(s) still open (see docs/IMPORT_YOUR_ROBOT.md)')
    if failures:
        print(f'{len(failures)} check(s) failed')
        return 1
    print('PASS the import flags what it guessed, apart from the known gaps')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
