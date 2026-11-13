#!/usr/bin/env python3
"""Repeat the simulator's smoke route and compare variants honestly.

A single smoke run cannot resolve a difference of one or two milliseconds: the
same build varies by more than that between runs. This repeats each variant,
reports the spread as well as the centre, and refuses to call a difference an
improvement when it is smaller than the noise it was measured against.

  tools/benchmark.py                          measure the current build
  tools/benchmark.py --runs 7                 more repeats, tighter bounds
  tools/benchmark.py --variant= --variant=--serial-physics       compare flag sets

Use `--variant=` with an equals sign: a variant is usually itself a flag, and a
space-separated value would be claimed as one.
"""
import argparse
import re
import shlex
import statistics
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
METRICS = ('frame', 'graphics (render+swap)', 'physics', 'copy', 'input age (read to first step)',
           'input to present (read to swap return)')
ROW = re.compile(r'^\s{2,}(.+?):\s*median=([\d.]+)\s+p95=([\d.]+)\s+p99=([\d.]+)\s+max=([\d.]+)')



def one_run(profile, flags, binary=ROOT/"build"/"vex-sim"):
    """Run the smoke route once and return its per-metric percentiles."""
    result = subprocess.run([str(binary), str(profile), '--smoke', *flags],
                            cwd=ROOT, capture_output=True, text=True)
    if result.returncode != 0 or 'PASS' not in result.stdout:
        raise RuntimeError(f'smoke run failed: {(result.stdout+result.stderr).strip().splitlines()[-1:]}')
    sample_count = re.search(r'Warm frame percentiles over (\d+) frames', result.stdout)
    if not sample_count or int(sample_count.group(1)) < 30:
        raise RuntimeError('too few warm frames for a useful timing result; use balanced graphics and close other applications')
    measured = {}
    for line in result.stdout.splitlines():
        found = ROW.match(line)
        if found and found.group(1).strip() in METRICS:
            name, median, p95, p99, _ = found.groups()
            measured[name.strip()] = {'median': float(median), 'p95': float(p95), 'p99': float(p99)}
    geoms = re.search(r'Scene submitted (\d+) geoms', result.stdout)
    if geoms:
        measured['geoms'] = int(geoms.group(1))
    return measured


def measure(profile, flags, runs, binary=ROOT/"build"/"vex-sim"):
    samples = [one_run(profile, flags, binary) for _ in range(runs)]
    summary = {}
    for metric in METRICS:
        values = [s[metric]['median'] for s in samples if metric in s]
        tails = [s[metric]['p95'] for s in samples if metric in s]
        if not values:
            continue
        summary[metric] = {'median': statistics.median(values), 'low': min(values), 'high': max(values),
                           'spread': max(values)-min(values), 'p95': statistics.median(tails)}
    if 'geoms' in samples[0]:
        summary['geoms'] = samples[0]['geoms']
    return summary


def report(label, summary):
    print(f'\n{label}')
    if 'geoms' in summary:
        print(f'  scene geoms: {summary["geoms"]}')
    print(f'  {"metric":<24}{"median":>9}{"range":>18}{"p95":>9}')
    for metric, value in summary.items():
        if metric == 'geoms':
            continue
        print(f'  {metric:<24}{value["median"]:>9.2f}{value["low"]:>9.2f}-{value["high"]:<8.2f}{value["p95"]:>9.2f}')


def compare(baseline, variant, labels):
    print(f'\nComparison, {labels[1]} against {labels[0]}')
    for metric in METRICS:
        if metric not in baseline or metric not in variant:
            continue
        before, after = baseline[metric], variant[metric]
        change = after['median']-before['median']
        # The honest bar: a change is only credible when it is larger than the
        # run-to-run spread of the two things being compared.
        noise = max(before['spread'], variant[metric]['spread'])
        if abs(change) <= noise:
            verdict = f'not resolvable (spread {noise:.2f} ms)'
        else:
            verdict = f'{"faster" if change < 0 else "SLOWER"} by {abs(change):.2f} ms'
        print(f'  {metric:<24}{before["median"]:>8.2f} -> {after["median"]:<8.2f}  {verdict}')


if __name__ == '__main__':
    # Line buffering, so an interrupted run still leaves the results it had
    # already measured rather than an empty file.
    sys.stdout.reconfigure(line_buffering=True)
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--profile', type=Path, default=ROOT/'robots/1516X/robot.json')
    parser.add_argument('--runs', type=int, default=5)
    parser.add_argument('--binary',type=Path,default=ROOT/'build'/'vex-sim',help='compare an archived build against the current build')
    # Variants are taken as option values rather than positionals, because a
    # variant is usually itself a flag and argparse would claim it.
    parser.add_argument('--variant', action='append', default=[], dest='variants',
                        help='flag string to measure; repeat it, and the first is the baseline')
    args = parser.parse_args()
    if args.runs < 2:
        sys.exit('at least two runs are needed to see any spread at all')
    variants = args.variants or ['']
    print(f'{args.runs} runs per variant on {args.profile.name}. Close other windows; do not run anything else.')
    results = []
    for variant in variants:
        flags = shlex.split(variant)
        label = f'[{variant or "current build"}]'
        results.append((label, measure(args.profile, flags, args.runs,args.binary)))
        report(label, results[-1][1])
    if len(results) > 1:
        for other in results[1:]:
            compare(results[0][1], other[1], (results[0][0], other[0]))
