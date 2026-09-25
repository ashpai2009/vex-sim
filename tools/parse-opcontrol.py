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
    (re.compile(r'GEARSET_0?6\b|GEAR_BLUE|MotorGears\s*::\s*blue|ratio6_1', re.I), 'blue'),
    (re.compile(r'GEARSET_18\b|GEAR_GREEN|MotorGears\s*::\s*green|ratio18_1', re.I), 'green'),
    (re.compile(r'GEARSET_36\b|GEAR_RED|MotorGears\s*::\s*red|ratio36_1', re.I), 'red'),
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


def signed_value(arguments):
    numbers = re.findall(r'-?\d+\.?\d*', arguments)
    for number in numbers:
        value = float(number)
        if value:
            return value
    return 0.


def parse_bindings(text, motors, problems):
    bindings = []
    for condition, body in clauses(text):
        buttons = [b.group(1).lower() for b in BUTTON_PATTERN.finditer(condition)]
        if not buttons:
            continue
        for move in MOVE.finditer(body):
            name, arguments = move.group(1), move.group(2)
            value = signed_value(arguments)
            if not value:
                continue
            if name not in motors:
                problems.append(f'button {"+".join(buttons)} moves "{name}", which is not a '
                                f'declared motor in this file')
                continue
            for button in buttons:
                bindings.append({'button': button, 'motor': name,
                                 'direction': 1 if value > 0 else -1,
                                 'magnitude': abs(value),
                                 'held': True,
                                 'combination': buttons if len(buttons) > 1 else None})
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


def parse(text):
    problems = []
    text = strip_comments(text)
    motors = parse_motors(text, problems)
    if not motors:
        problems.append('no motor declarations found; paste the file that declares your motors')
    bindings = parse_bindings(text, motors, problems)
    axes = parse_axes(text, problems)
    bound = {b['motor'] for b in bindings}
    for motor in motors.values():
        if motor['name'] not in bound:
            # A drivetrain motor is driven by sticks, not buttons, so this is a note.
            problems.append(f"motor {motor['name']} on port {motor['ports']} has no button "
                            f"binding; say whether it is a drivetrain motor or which button "
                            f"moves it")
    return {'schema_version': 1, 'tool': VERSION, 'reviewed': False,
            'motors': sorted(motors.values(), key=lambda m: m['ports']),
            'bindings': bindings, 'axes': axes, 'problems': problems}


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
    lines.append('Stick axes referenced: ' + (', '.join(sorted(result['axes'])) or 'none'))
    lines.append('')
    lines.append('This tool does not decide which motor is the lift, the claw or the intake.')
    lines.append('Name them in the setup form; a variable name is a hint, not a mechanism.')
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('source', type=Path, help='opcontrol source, or any file declaring motors')
    parser.add_argument('--out', type=Path, help='write the proposal as JSON')
    args = parser.parse_args()
    result = parse(args.source.read_text(errors='replace'))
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
