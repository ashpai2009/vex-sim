#!/usr/bin/env python3
"""Download everything an import needs from one Onshape assembly, in as few API calls
as it can be done in.

    fetch-onshape.py https://cad.onshape.com/documents/<did>/w/<wid>/e/<eid> robots/myteam/onshape

A free or student Onshape account has 2,500 API calls a year, so every call here is
counted, estimated before any is spent, and capped (--max-calls, default 40). A whole
robot normally costs 8 to 15:

  1   the assembly: parts, placements, mates. A live workspace needs this on re-fetch
      to see whether the CAD changed. A version or microversion is immutable, so a
      complete local snapshot of the same source is reused with zero calls.
  1+  the assembly's feature list (mate limits, gear and rack relations), plus one for
      each sub-assembly that has moving mates of its own
  1   where each mate currently sits, which limits are measured from
  0-1 assembly variables, only if a limit is written in terms of one
  1   the whole robot's mass
  3+  one glTF export of the whole assembly -- every part's mesh and colour -- as
      start, a few status checks while Onshape builds it, and the download

If the glTF route fails, --per-part fetches one mesh per distinct part instead. That
is the old way, and a VEX robot has hundreds of distinct parts, so it is never done
without being asked for, and the estimate is printed first.

For a robot whose STEP assembly is already local, --mates-only fetches only the
assembly and mate metadata. It does not create a drivable profile or fetch geometry.
The separate STEP pipeline must supply the meshes and reviewed body assignments.

Writes raw responses only; tools/onshape-assembly.py interprets them offline.
Needs ONSHAPE_ACCESS_KEY and ONSHAPE_SECRET_KEY in the environment.
"""
import argparse
import datetime
import hashlib
import io
import json
import shutil
import re
import sys
import tempfile
import time
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from onshape_client import BudgetExceeded, Client, OnshapeError, parse_document_url  # noqa: E402

VERSION = 'vexsim fetch-onshape.py v4'
MOVING = ('REVOLUTE', 'SLIDER', 'CYLINDRICAL')
UNIT_WORDS = {'mm', 'millimeter', 'millimeters', 'cm', 'centimeter', 'm', 'meter', 'meters', 'in', 'inch',
              'inches', 'ft', 'foot', 'feet', 'yd', 'yard', 'deg', 'degree', 'degrees', 'rad', 'radian',
              'radians', 'pi', 'PI', 'sin', 'cos', 'tan', 'sqrt', 'abs', 'asin', 'acos', 'atan', 'floor',
              'ceil', 'round', 'min', 'max'}


def part_key(instance):
    """One key per distinct part geometry, shared by every instance of it."""
    text = '|'.join(str(instance.get(k) or '') for k in
                    ('documentId', 'documentVersion', 'documentMicroversion', 'elementId', 'partId', 'configuration'))
    return hashlib.sha256(text.encode('utf-8')).hexdigest()[:20]


def assembly_key(entry):
    return '|'.join(str(entry.get(k) or '') for k in ('documentId', 'documentMicroversion', 'elementId', 'configuration'))


def file_digest(path):
    digest = hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda: source.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def walk_instances(assembly):
    """Every Part instance in the tree, and every distinct sub-assembly definition in use."""
    definitions = {assembly_key(s): s for s in assembly.get('subAssemblies', [])}
    parts, subassemblies = {}, {}
    stack, seen = [assembly['rootAssembly']['instances']], set()
    while stack:
        for instance in stack.pop():
            if instance.get('suppressed'):
                continue
            if instance.get('type') == 'Part':
                parts.setdefault(part_key(instance), instance)
            elif instance.get('type') == 'Assembly':
                key = assembly_key(instance)
                definition = definitions.get(key)
                if definition is None:
                    raise OnshapeError(f'sub-assembly "{instance.get("name")}" is missing from the response')
                subassemblies[key] = (instance, definition)
                if key not in seen:
                    seen.add(key)
                    stack.append(definition.get('instances', []))
    return parts, subassemblies


def moving_mates(definition):
    return [f for f in definition.get('features', [])
            if f.get('featureType') == 'mate' and not f.get('suppressed')
            and str(f.get('featureData', {}).get('mateType', '')).upper() in MOVING]


def needs_variables(feature_lists, configured_names=()):
    """Fetch variables only for names not supplied by an assembly configuration."""
    configured_names = set(configured_names)
    for features in feature_lists:
        for feature in features:
            for parameter in feature.get('message', {}).get('parameters', []):
                expression = parameter.get('message', {}).get('expression')
                if expression and any(word.lstrip('#') not in UNIT_WORDS | configured_names
                                      for word in re.findall(r'#?[A-Za-z_]\w*', expression)):
                    return True
    return False


def save_export(data, directory):
    """Stage a complete export before replacing the last usable offline snapshot."""
    directory.parent.mkdir(parents=True, exist_ok=True)
    staged = Path(tempfile.mkdtemp(prefix='.onshape-export-', dir=directory.parent))
    backup = directory.with_name(directory.name + '.previous')
    try:
        if data[:4] == b'glTF':
            (staged / 'assembly.glb').write_bytes(data)
        elif data[:2] == b'PK':
            try:
                with zipfile.ZipFile(io.BytesIO(data)) as archive:
                    if len(archive.infolist()) > 10_000 or \
                            sum(item.file_size for item in archive.infolist()) > 2_000_000_000:
                        raise OnshapeError('Onshape geometry archive is too large to extract safely')
                    seen = set()
                    for member in archive.infolist():
                        if member.is_dir():
                            continue
                        path = Path(member.filename)
                        if path.is_absolute() or '..' in path.parts or path in seen:
                            raise OnshapeError(f'unsafe or duplicate file in Onshape export: {member.filename}')
                        seen.add(path)
                        output = staged / path
                        output.parent.mkdir(parents=True, exist_ok=True)
                        output.write_bytes(archive.read(member))
            except zipfile.BadZipFile as error:
                raise OnshapeError(f'Onshape returned a damaged export archive: {error}')
        else:
            try:
                document = json.loads(data)
                if document.get('asset', {}).get('version') != '2.0':
                    raise ValueError('missing glTF 2.0 asset header')
            except (ValueError, TypeError) as error:
                raise OnshapeError(f'Onshape returned an unrecognized geometry export: {error}')
            (staged / 'assembly.gltf').write_bytes(data)
        models = [p for p in staged.rglob('*') if p.is_file() and p.suffix.lower() in ('.glb', '.gltf')]
        if not models:
            raise OnshapeError('Onshape export archive has no glTF geometry')
        for model in models:
            if model.suffix.lower() == '.glb':
                header = model.read_bytes()[:12]
                if len(header) != 12 or header[:4] != b'glTF' or \
                        int.from_bytes(header[4:8], 'little') != 2 or \
                        int.from_bytes(header[8:12], 'little') != model.stat().st_size:
                    raise OnshapeError(f'Onshape returned an invalid glTF binary: {model.name}')
            else:
                try:
                    document = json.loads(model.read_text())
                    if document.get('asset', {}).get('version') != '2.0':
                        raise ValueError('missing glTF 2.0 asset header')
                except (ValueError, TypeError) as error:
                    raise OnshapeError(f'Onshape returned invalid glTF JSON in {model.name}: {error}')
        if backup.exists():
            raise OnshapeError(f'prior export backup still exists at {backup}; preserve or remove it first')
        if directory.exists():
            directory.rename(backup)
        try:
            staged.rename(directory)
        except OSError:
            if backup.exists():
                backup.rename(directory)
            raise
        if backup.exists():
            shutil.rmtree(backup)
    finally:
        if staged.exists():
            shutil.rmtree(staged)


def reusable_snapshot(record, target, configuration, geometry, out):
    """Only the exact source and a complete on-disk snapshot may skip a fetch."""
    if not (record.get('complete') and record.get('document') == target
            and record.get('configuration') == configuration and record.get('geometry') == geometry):
        return False
    if not (out / 'assembly.json').is_file():
        return False
    features = record.get('features') or {}
    if 'root' not in features or any(not (out / path).is_file() for path in features.values()):
        return False
    hashes = record.get('snapshot_sha256')
    if hashes:
        for name, expected in hashes.items():
            path = Path(name)
            if path.is_absolute() or '..' in path.parts or (out / path).is_symlink() \
                    or not (out / path).is_file() \
                    or file_digest(out / path) != expected:
                return False
        folder = out / ('export' if geometry == 'gltf' else 'parts')
        actual = {str(path.relative_to(out)) for path in folder.rglob('*') if path.is_file()}
        recorded = {name for name in hashes if name.startswith(folder.name + '/')}
        if actual != recorded:
            return False
    if geometry == 'none':
        return True
    if geometry == 'gltf':
        export = out / 'export'
        return export.is_dir() and any(p.suffix.lower() in ('.glb', '.gltf')
                                       for p in export.rglob('*') if p.is_file())
    parts = out / 'parts'
    return parts.is_dir() and len(list(parts.glob('*.stl'))) >= record.get('distinct_parts', 1)


def fetch(url, out, configuration='default', client=None, log=print, max_calls=40,
          per_part=False, mates_only=False):
    if per_part and mates_only:
        raise ValueError('--mates-only cannot be combined with --per-part')
    target = parse_document_url(url)
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    client = client or Client(stack=target['stack'], cache_dir=out / 'cache', log=log, budget=max_calls)
    did, wvm, wvmid, eid = target['did'], target['wvm'], target['wvmid'], target['eid']
    previous = json.loads((out / 'fetch.json').read_text()) if (out / 'fetch.json').exists() else {}

    geometry = 'none' if mates_only else ('per-part' if per_part else 'gltf')
    snapshot_ready = reusable_snapshot(previous, target, configuration, geometry, out)
    if wvm in ('v', 'm') and snapshot_ready and previous.get('document', {}).get('wvmid') == wvmid:
        log(f'using the complete immutable {wvm} snapshot ({wvmid[:8]}); 0 API calls')
        return previous

    assembly = client.assembly(did, wvm, wvmid, eid, configuration)
    version = assembly['rootAssembly'].get('documentMicroversion') or wvmid
    if previous.get('microversion') == version and snapshot_ready:
        log(f'the CAD is unchanged since the last fetch ({version[:8]}); nothing else was downloaded (1 API call)')
        return previous
    # Optional responses from the previous CAD revision must not silently stand
    # in for a mass or limit response that the new revision could not provide.
    for name in ('matevalues.json', 'variables.json', 'mass.json'):
        (out / name).unlink(missing_ok=True)
    (out / 'assembly.json').write_text(json.dumps(assembly, indent=1))
    parts, subassemblies = walk_instances(assembly)
    moving_subs = {k: v for k, v in subassemblies.items() if moving_mates(v[1])}
    occurrences = len(assembly['rootAssembly'].get('occurrences', []))

    estimate = 1 + 1 + len(moving_subs) + (1 if wvm == 'w' else 0)
    if not mates_only:
        estimate += 2 + (len(parts) if per_part else 5)
    log(f'{occurrences} placed parts ({len(parts)} distinct), {len(subassemblies)} sub-assembly definitions '
        f'({len(moving_subs)} with moving mates)')
    log(f'this fetch needs at least {estimate} API call(s)' +
        (' plus one if a mate limit uses an assembly variable' if mates_only else
         ' plus export status checks and any variable lookup' if not per_part else
         ' plus any variable lookup')
        + f'; the cap is {max_calls}')
    if estimate > max_calls:
        raise BudgetExceeded(f'about {estimate} calls are needed and the cap is {max_calls}; nothing more was '
                             'sent. Pass a larger --max-calls if you mean to spend them')

    features_dir = out / 'features'
    features_dir.mkdir(exist_ok=True)
    root_features = client.assembly_features(did, wvm, wvmid, eid, configuration, version=version)
    (features_dir / 'root.json').write_text(json.dumps(root_features, indent=1))
    feature_index = {'root': 'features/root.json'}
    feature_lists = [root_features.get('features', [])]
    for key, (instance, _) in moving_subs.items():
        name = hashlib.sha256(key.encode('utf-8')).hexdigest()[:20]
        try:
            data = client.assembly_features(instance['documentId'], 'm', instance['documentMicroversion'],
                                            instance['elementId'], instance.get('configuration') or 'default',
                                            link=did if instance['documentId'] != did else None)
        except BudgetExceeded:
            raise
        except OnshapeError as error:
            log(f'  warning: could not read the features of sub-assembly "{instance.get("name")}": '
                f'{str(error).splitlines()[0]}; its mates load without their limits')
            continue
        (features_dir / f'{name}.json').write_text(json.dumps(data, indent=1))
        feature_index[key] = f'features/{name}.json'
        feature_lists.append(data.get('features', []))

    if wvm == 'w':
        try:
            (out / 'matevalues.json').write_text(json.dumps(
                client.mate_values(did, wvm, wvmid, eid, configuration, version=version), indent=1))
        except BudgetExceeded:
            raise
        except OnshapeError as error:
            log(f'  warning: mate positions unavailable ({str(error).splitlines()[0]}); limits are read as stated')
    configured_names = set()
    for config in [configuration, assembly['rootAssembly'].get('fullConfiguration', '')] + [
            instance.get('configuration', '') for instance, _ in moving_subs.values()]:
        configured_names.update(part.split('=', 1)[0] for part in str(config).split(';') if '=' in part)
    if needs_variables(feature_lists, configured_names):
        try:
            (out / 'variables.json').write_text(json.dumps(
                client.variables(did, wvm, wvmid, eid, configuration, version=version), indent=1))
        except BudgetExceeded:
            raise
        except OnshapeError:
            log('  warning: a limit names an assembly variable, but the variables could not be read')
    if not mates_only:
        try:
            (out / 'mass.json').write_text(json.dumps(
                client.assembly_mass(did, wvm, wvmid, eid, configuration, version=version), indent=1))
        except BudgetExceeded:
            raise
        except OnshapeError as error:
            log(f'  warning: the robot\'s mass could not be read ({str(error).splitlines()[0]})')

    problems = []
    if mates_only:
        log('mate metadata saved; local STEP conversion supplies geometry separately')
    elif per_part:
        parts_dir = out / 'parts'
        parts_dir.mkdir(exist_ok=True)
        for number, (key, instance) in enumerate(sorted(parts.items()), 1):
            if number % 25 == 0 or number == len(parts):
                log(f'  part {number}/{len(parts)}')
            path = parts_dir / (key + '.stl')
            if path.exists():
                continue
            try:
                path.write_bytes(client.part_stl(instance, did))
            except BudgetExceeded:
                raise
            except OnshapeError as error:
                problems.append(f'{instance.get("name")}: mesh unavailable ({str(error).splitlines()[0]})')
    else:
        log('asking Onshape for one glTF export of the whole robot...')
        started = client.export_gltf(did, wvm, wvmid, eid, configuration)
        translation = started
        # A large robot's translation can take minutes. Poll with backoff:
        # status checks spend annual API calls but do not make the export faster.
        delays = [3, 10, 20, 40, 60, 60, 60]
        for delay in delays:
            if translation.get('requestState') in ('DONE', 'FAILED'):
                break
            time.sleep(delay)
            translation = client.translation(started['id'])
        state = translation.get('requestState')
        if state != 'DONE':
            raise OnshapeError(f'the glTF export ended {state or "unfinished"}'
                               + (f': {translation.get("failureReason")}' if translation.get('failureReason') else '')
                               + '. Try again later, or fetch with --per-part (one call per distinct part)')
        ids = translation.get('resultExternalDataIds') or []
        if not ids:
            raise OnshapeError('the glTF export finished but returned no file')
        save_export(client.external_data(did, ids[0]), out / 'export')

    record = {'tool': VERSION, 'url': url, 'document': target, 'configuration': configuration,
              'microversion': version, 'geometry': geometry,
              'fetched_utc': datetime.datetime.utcnow().isoformat(timespec='seconds') + 'Z',
              'distinct_parts': len(parts), 'features': feature_index,
              'api_calls': client.calls, 'problems': problems, 'complete': not problems}
    snapshot = [out / 'assembly.json'] + [out / path for path in feature_index.values()]
    snapshot += [out / name for name in ('matevalues.json', 'variables.json', 'mass.json')
                 if (out / name).is_file()]
    if not mates_only:
        folder = out / ('parts' if per_part else 'export')
        snapshot += [path for path in folder.rglob('*') if path.is_file()]
    record['snapshot_sha256'] = {str(path.relative_to(out)): file_digest(path) for path in snapshot}
    (out / 'fetch.json').write_text(json.dumps(record, indent=1))
    log(f'fetched into {out} with {client.calls} API call(s)')
    for problem in problems:
        log('  warning: ' + problem)
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('url', help='the Onshape assembly tab link, copied from the address bar')
    parser.add_argument('out', type=Path, help='folder to write into (created if needed)')
    parser.add_argument('--configuration', default='default')
    parser.add_argument('--max-calls', type=int, default=40,
                        help='refuse to spend more API calls than this (default 40)')
    parser.add_argument('--per-part', action='store_true',
                        help='one mesh call per distinct part instead of one glTF export (hundreds of calls)')
    parser.add_argument('--mates-only', action='store_true',
                        help='fetch assembly and mates without a geometry export (use with a local STEP)')
    args = parser.parse_args()
    if args.mates_only and args.per_part:
        parser.error('--mates-only cannot be combined with --per-part')
    try:
        fetch(args.url, args.out, args.configuration, max_calls=args.max_calls,
              per_part=args.per_part, mates_only=args.mates_only)
    except OnshapeError as error:
        raise SystemExit(f'fetch-onshape: {error}')


if __name__ == '__main__':
    main()
