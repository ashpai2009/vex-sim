#!/usr/bin/env python3
"""Read motor ports, cartridges and button bindings out of a PROS or VEXcode program.

The program is the only place that states which port drives which mechanism and which
button moves it; CAD cannot know either. This reads those facts out of the source and
emits a proposal for review. It never decides which motor is "the lift" -- it reports
that a motor named `lift` on port 11 moves positive on R1 -- because a name is not a
mechanism. Assigning meaning is the setup form's job.

Handles the shapes real team code is written in:
    pros::Motor lift(11, pros::E_MOTOR_GEARSET_18, true);
    pros::Motor claw(-8, pros::MotorGears::green);
    pros::MotorGroup left({1, 2, 3});
    motor Lift = motor(PORT11, ratio18_1, true);
    if (master.get_digital(DIGITAL_R1)) lift.move(127);
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) lift.move(-127);
    Controller1.ButtonL1.pressing()

Anything it cannot read is reported rather than guessed at.
"""
import argparse
import json
import re
from pathlib import Path

VERSION = 'vexsim parse-opcontrol.py v1'

# Cartridge free speed at the output shaft, and the colour teams say out loud.
CARTRIDGES = {'red': 100, 'green': 200, 'blue': 600}
GEARSETS = [
    (re.compile(r'GEARSET_0?6\b|GEAR_BLUE|Motor(?:Gears|Gearset)\s*::\s*(?:blue|ratio_0?6_to_1|rpm_600)|ratio6_1', re.I), 'blue'),
    (re.compile(r'GEARSET_18\b|GEAR_GREEN|Motor(?:Gears|Gearset)\s*::\s*(?:green|ratio_18_to_1|rpm_200)|ratio18_1', re.I), 'green'),
    (re.compile(r'GEARSET_36\b|GEAR_RED|Motor(?:Gears|Gearset)\s*::\s*(?:red|ratio_36_to_1|rpm_100)|ratio36_1', re.I), 'red'),
]
# Buttons as the simulator's controls block names them.
BUTTONS = ('l1', 'l2', 'r1', 'r2', 'a', 'b', 'x', 'y', 'up', 'down', 'left', 'right',
           'start', 'back')
BUTTON_PATTERN = re.compile(
    r'(?:DIGITAL_|Button)(L1|L2|R1|R2|A|B|X|Y|UP|DOWN|LEFT|RIGHT|START|BACK)\b', re.I)
# Stick axes. PROS names them by side and letter; VEXcode numbers them.
AXES = {'left_y': re.compile(r'ANALOG_LEFT_Y|\bAxis3\b', re.I),
        'left_x': re.compile(r'ANALOG_LEFT_X|\bAxis4\b', re.I),
        'right_y': re.compile(r'ANALOG_RIGHT_Y|\bAxis2\b', re.I),
        'right_x': re.compile(r'ANALOG_RIGHT_X|\bAxis1\b', re.I)}

MOTOR_DECL = re.compile(
    r'(?:pros\s*::\s*)?Motor\s+(\w+)\s*(?:=\s*motor\s*)?\(\s*(-?\s*(?:PORT)?\d+)([^;]*)\)', re.I)
MOTOR_GROUP = re.compile(
    r'(?:pros\s*::\s*)?MotorGroup\s+(\w+)\s*\(\s*\{([^}]*)\}([^;]*)\)', re.I)
MOVE = re.compile(r'\b(\w+)\s*(?:\.|->)\s*(?:move(?:_velocity|_voltage|_absolute)?'
                  r'|spin|setVelocity)\s*\(([^;]*)\)')
STOP = re.compile(r'\b(\w+)\s*(?:\.|->)\s*(?:brake|stop)\s*\(')
# A group of motors declared one by one: VEXcode `motor_group lift = motor_group(a, b);`
# or `motor_group lift(a, b);`. A button that moves the group moves every member.
NAMED_GROUP = re.compile(r'(?:vex\s*::\s*)?motor_group\s+(\w+)\s*(?:=\s*(?:vex\s*::\s*)?motor_group\s*)?'
                         r'\(([^;]*)\)\s*;')
# A variable that holds a button's state, e.g. `bool aPressed = Controller1.ButtonA.pressing();`
BUTTON_ALIAS = re.compile(r'(?:\b(?:bool|auto|int|const\s+bool)\s+)?\b(\w+)\s*=\s*([^;=][^;]*);')


def strip_comments(text):
    text = re.sub(r'/\*.*?\*/', ' ', text, flags=re.S)
    return re.sub(r'//[^\n]*', ' ', text)


def cartridge_of(tail):
    for pattern, colour in GEARSETS:
        if pattern.search(tail):
            return colour
    return None


def parse_motors(text, problems):
    motors = {}
    for match in MOTOR_GROUP.finditer(text):
        name, ports, tail = match.group(1), match.group(2), match.group(3)
        numbers = [int(p) for p in re.findall(r'-?\d+', ports)]
        if not numbers:
            problems.append(f'motor group {name} lists no ports')
            continue
        motors[name] = {'name': name, 'ports': [abs(p) for p in numbers],
                        'reversed_ports': [abs(p) for p in numbers if p < 0],
                        'cartridge': cartridge_of(tail),
                        'reversed': 'true' in tail.lower() or any(p < 0 for p in numbers),
                        'group': True}
    for match in MOTOR_DECL.finditer(text):
        name, port, tail = match.group(1), match.group(2), match.group(3)
        if name in motors:
            continue
        value = int(re.sub(r'[^\-\d]', '', port))
        motors[name] = {'name': name, 'ports': [abs(value)], 'reversed_ports': [],
                        'cartridge': cartridge_of(tail),
                        'reversed': value < 0 or 'true' in tail.lower(),
                        'group': False}
    for motor in motors.values():
        motor['free_rpm'] = CARTRIDGES.get(motor['cartridge'])
        if motor['cartridge'] is None:
            problems.append(f"motor {motor['name']} on port {motor['ports']} does not state a "
                            f"cartridge; give its colour (red 100, green 200, blue 600 rpm)")
    return motors


def clauses(text):
    """Every `if`/`else if` condition paired with the statement or block it guards."""
    result = []
    for match in re.finditer(r'\bif\s*\(', text):
        depth, i = 0, match.end()-1
        while i < len(text):
            if text[i] == '(':
                depth += 1
            elif text[i] == ')':
                depth -= 1
                if depth == 0:
                    break
            i += 1
        condition = text[match.end():i]
        rest = text[i+1:].lstrip()
        if rest.startswith('{'):
            depth, j = 0, 0
            while j < len(rest):
                if rest[j] == '{':
                    depth += 1
                elif rest[j] == '}':
                    depth -= 1
                    if depth == 0:
                        break
                j += 1
            body = rest[1:j]
        else:
            body = rest.split(';')[0]
        result.append((condition, body))
    return result


def named_groups(text, motors):
    """Group name -> member motor names, for groups of separately declared motors."""
    groups = {}
    for match in NAMED_GROUP.finditer(text):
        members = [name for name in re.findall(r'\b\w+\b', match.group(2)) if name in motors]
        if members:
            groups[match.group(1)] = members
    return groups


def button_aliases(text):
    """Variables that hold a button's state, so a condition written with them
    (`if (aPressed && !aWasPressed)`, the usual hand-written edge detector) is
    credited to that button. One copy deep (`aWasPressed = aPressed;`) is followed."""
    aliases = {}
    for _ in range(2):
        for match in BUTTON_ALIAS.finditer(text):
            name, value = match.group(1), match.group(2)
            if BUTTON_PATTERN.search(name):
                continue
            found = [b.group(1).lower() for b in BUTTON_PATTERN.finditer(value)]
            found += [b for word in re.findall(r'\b\w+\b', value) for b in aliases.get(word, [])
                      if word != name]
            if found:
                aliases[name] = sorted(set(aliases.get(name, [])) | set(found))
    return aliases


def condition_buttons(condition, aliases):
    buttons = [b.group(1).lower() for b in BUTTON_PATTERN.finditer(condition)]
    buttons += [b for word in re.findall(r'\b\w+\b', condition) for b in aliases.get(word, [])]
    return list(dict.fromkeys(buttons))


def signed_value(arguments):
    numbers = re.findall(r'-?\d+\.?\d*', arguments)
    for number in numbers:
        value = float(number)
        if value:
            return value
    return 0.


def parse_bindings(text, motors, problems, groups=None, aliases=None):
    bindings = []
    groups, aliases = groups or {}, aliases or {}
    for condition, body in clauses(text):
        buttons = condition_buttons(condition, aliases)
        if not buttons:
            continue
        for move in MOVE.finditer(body):
            name, arguments = move.group(1), move.group(2)
            value = signed_value(arguments)
            if not value:
                continue
            # VEXcode states direction as a word: spin(reverse, 100, percent).
            if re.search(r'\breverse\b', arguments):
                value = -value
            if name not in motors and name not in groups:
                problems.append(f'button {"+".join(buttons)} moves "{name}", which is not a '
                                f'declared motor in this file')
                continue
            for member in groups.get(name, [name]):
                for button in buttons:
                    bindings.append({'button': button, 'motor': member,
                                     'direction': 1 if value > 0 else -1,
                                     'magnitude': abs(value),
                                     'held': True,
                                     'combination': buttons if len(buttons) > 1 else None,
                                     **({'via_group': name} if name in groups else {})})
    seen, unique = set(), []
    for binding in bindings:
        key = (binding['button'], binding['motor'], binding['direction'])
        if key in seen:
            continue
        seen.add(key)
        unique.append(binding)
    return unique


def parse_axes(text, problems):
    """Which stick axis feeds which drive term, read from the arithmetic around it."""
    found = {}
    for name, pattern in AXES.items():
        if pattern.search(text):
            inverted = bool(re.search(r'-\s*\w*\s*\.?\s*get_analog\s*\(\s*\w*' + name.upper(),
                                      text, re.I))
            found[name] = {'present': True, 'negated_at_read': inverted}
    if not found:
        problems.append('no stick axes found; state which axis drives forward, strafe and turn')
    return found


# Drivetrain declarations name the left side first, in LemLib and in VEXcode alike.
LEMLIB_DRIVETRAIN = re.compile(r'lemlib\s*::\s*Drivetrain\s+\w+\s*\(\s*&?\s*(\w+)\s*,\s*&?\s*(\w+)\s*,'
                               r'\s*([-\d.]+)\s*,\s*([^,]+),\s*([-\d.]+)', re.I)
VEXCODE_DRIVETRAIN = re.compile(r'(?:smart)?drive(?:train)?\s+\w+\s*=\s*(?:smart)?drive(?:train)?\s*\(\s*(\w+)\s*,\s*(\w+)', re.I)
LEMLIB_WHEELS = {'325': 3.25, '275': 2.75, '4': 4.0, '2': 2.0, '125': 1.25, '2_75': 2.75, '3_25': 3.25}
# Pistons: a solenoid on a three-wire port.
PISTON_DECL = re.compile(r'(?:pros\s*::\s*)?(?:adi\s*::\s*|ADI)(?:DigitalOut|Pneumatics)\s+(\w+)\s*\(\s*\'?\"?([A-Ha-h])\'?\"?'
                         r'|digital_out\s+(\w+)\s*=\s*digital_out\s*\([^)]*\.([A-H])\s*\)|pneumatics\s+(\w+)\s*=\s*pneumatics\s*\([^)]*\.([A-H])\s*\)',
                         re.I)
PISTON_SET = re.compile(r'\b(\w+)\s*\.\s*(set_value|set|toggle|extend|retract|open|close)\s*\(([^;]*)\)')
NEW_PRESS = re.compile(r'new_press|pressed\s*\(\s*\)|PRESSED', re.I)


def parse_drive(text, motors):
    """Which motors the sticks drive, which side each is on, and what LemLib states."""
    facts = {}
    match = LEMLIB_DRIVETRAIN.search(text) or None
    sides = None
    if match:
        sides = (match.group(1), match.group(2))
        wheel = re.search(r'(?:Omniwheel|Wheel)\s*::\s*(?:NEW_|OLD_)?(\d+(?:_\d+)?)', match.group(4))
        facts = {'source': 'lemlib::Drivetrain', 'track_width_m': round(float(match.group(3)) * .0254, 5),
                 'wheel_rpm': float(match.group(5))}
        if wheel and wheel.group(1) in LEMLIB_WHEELS:
            facts['wheel_diameter_m'] = round(LEMLIB_WHEELS[wheel.group(1)] * .0254, 5)
    else:
        match = VEXCODE_DRIVETRAIN.search(text)
        if match and match.group(1) in motors and match.group(2) in motors:
            sides = (match.group(1), match.group(2))
            facts = {'source': 'VEXcode drivetrain'}
    if sides:
        for name, side in zip(sides, ('left', 'right')):
            if name in motors:
                motors[name]['drive_side'] = side
    # A motor moved by stick arithmetic is a drive motor even without a declaration:
    # the stick read directly, or through a variable that holds a stick reading.
    stick = r'get_analog|Axis\d\s*\.\s*(?:position|value)'
    held = set(re.findall(r'\b(\w+)\s*=\s*[^;]*(?:' + stick + r')', text))
    for move in MOVE.finditer(text):
        name, arguments = move.group(1), move.group(2)
        if name not in motors or 'drive_side' in motors[name]:
            continue
        if re.search(stick, arguments) or any(re.search(r'\b' + re.escape(v) + r'\b', arguments) for v in held):
            side = 'left' if re.search(r'left|^l', name, re.I) else 'right' if re.search(r'right|^r', name, re.I) else None
            motors[name]['drive_side'] = side or 'unknown'
    return facts


def parse_pistons(text, problems, aliases=None):
    pistons, bindings = {}, []
    aliases = aliases or {}
    for match in PISTON_DECL.finditer(text):
        name = match.group(1) or match.group(3) or match.group(5)
        port = (match.group(2) or match.group(4) or match.group(6)).upper()
        pistons[name] = {'name': name, 'port': port}
    for condition, body in clauses(text):
        buttons = condition_buttons(condition, aliases)
        if not buttons:
            continue
        for move in PISTON_SET.finditer(body):
            name, verb, arguments = move.group(1), move.group(2).lower(), move.group(3)
            if name not in pistons:
                continue
            variable = re.fullmatch(r'\s*(\w+)\s*', arguments)
            flipped_here = variable and re.search(r'\b' + re.escape(variable.group(1)) + r'\s*=\s*!\s*'
                                                  + re.escape(variable.group(1)) + r'\b', body)
            if verb == 'toggle' or '!' in arguments or re.search(r'\bnot\b', arguments) or flipped_here:
                # set(clamped) right after clamped = !clamped is a toggle, not a retract.
                action = 'toggle'
            elif verb in ('extend', 'open') or re.search(r'true|\b1\b|HIGH', arguments, re.I):
                action = 'extend'
            else:
                action = 'retract'
            for button in buttons:
                bindings.append({'button': button, 'piston': name, 'action': action,
                                 'on_press': bool(NEW_PRESS.search(condition))})
    # A toggle variable flipped on a press and written to the piston elsewhere.
    for condition, body in clauses(text):
        buttons = condition_buttons(condition, aliases)
        flipped = re.search(r'(\w+)\s*=\s*!\s*\1', body)
        if buttons and flipped:
            for name in pistons:
                if re.search(r'\b' + re.escape(name) + r'\s*\.\s*set(?:_value)?\s*\(\s*' + re.escape(flipped.group(1)), text):
                    for button in buttons:
                        if not any(b['piston'] == name and b['button'] == button for b in bindings):
                            bindings.append({'button': button, 'piston': name, 'action': 'toggle', 'on_press': True})
    for piston in pistons.values():
        if not any(b['piston'] == piston['name'] for b in bindings):
            problems.append(f"piston {piston['name']} on port {piston['port']} has no button that fires it")
    return list(pistons.values()), bindings


def parse(text):
    problems = []
    text = strip_comments(text)
    motors = parse_motors(text, problems)
    if not motors:
        problems.append('no motor declarations found; paste the file that declares your motors')
    groups = named_groups(text, motors)
    aliases = button_aliases(text)
    bindings = parse_bindings(text, motors, problems, groups, aliases)
    axes = parse_axes(text, problems)
    drivetrain = parse_drive(text, motors)
    pistons, piston_bindings = parse_pistons(text, problems, aliases)
    bound = {b['motor'] for b in bindings}
    for motor in motors.values():
        if motor['name'] not in bound and not motor.get('drive_side'):
            # A drivetrain motor is driven by sticks, not buttons, so this is a note.
            problems.append(f"motor {motor['name']} on port {motor['ports']} has no button "
                            f"binding; say whether it is a drivetrain motor or which button "
                            f"moves it")
    return {'schema_version': 1, 'tool': VERSION, 'reviewed': False,
            'motors': sorted(motors.values(), key=lambda m: m['ports']),
            'bindings': bindings, 'axes': axes, 'drivetrain': drivetrain,
            'pistons': pistons, 'piston_bindings': piston_bindings, 'problems': problems,
            **({'groups': groups} if groups else {})}


def report(result):
    lines = [VERSION, '']
    lines.append('Motors declared in the program:')
    for motor in result['motors']:
        ports = ', '.join(str(p) for p in motor['ports'])
        cartridge = (f"{motor['cartridge']} ({motor['free_rpm']} rpm)" if motor['cartridge']
                     else 'cartridge NOT STATED')
        lines.append(f"  {motor['name']:<16} port {ports:<12} {cartridge}"
                     + ('  reversed' if motor['reversed'] else ''))
    lines.append('')
    if result['bindings']:
        lines.append('Button bindings:')
        for binding in result['bindings']:
            way = 'forward/up' if binding['direction'] > 0 else 'reverse/down'
            combo = ('  (with ' + '+'.join(binding['combination']) + ')'
                     if binding['combination'] else '')
            lines.append(f"  {binding['button'].upper():<6} -> {binding['motor']:<16} "
                         f"{way} at {binding['magnitude']:g}{combo}")
    else:
        lines.append('No button bindings found.')
    lines.append('')
    sides = {m['name']: m['drive_side'] for m in result['motors'] if m.get('drive_side')}
    if sides:
        lines.append('Drive motors: ' + ', '.join(f'{n} ({s})' for n, s in sides.items()))
    if result.get('drivetrain'):
        lines.append('Drivetrain as the program states it: ' + json.dumps(result['drivetrain']))
    for piston in result.get('pistons', []):
        fired = [f"{b['button'].upper()} {b['action']}" for b in result['piston_bindings'] if b['piston'] == piston['name']]
        lines.append(f"Piston {piston['name']} on port {piston['port']}: " + (', '.join(fired) or 'no button'))
    lines.append('Stick axes referenced: ' + (', '.join(sorted(result['axes'])) or 'none'))
    lines.append('')
    lines.append('This tool does not decide which motor is the lift, the claw or the intake.')
    lines.append('Name them in the setup form; a variable name is a hint, not a mechanism.')
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('source', type=Path, nargs='+',
                        help='opcontrol source, and any other files that declare motors (read together)')
    parser.add_argument('--out', type=Path, help='write the proposal as JSON')
    args = parser.parse_args()
    result = parse('\n'.join(path.read_text(errors='replace') for path in args.source))
    print(report(result))
    if result['problems']:
        print('\nchecks that did not pass:')
        for problem in result['problems']:
            print(f'  - {problem}')
    if args.out:
        args.out.write_text(json.dumps(result, indent=2) + '\n')
        print(f'\nproposal written to {args.out} (reviewed: false)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
