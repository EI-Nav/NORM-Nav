"""Run the trials one after another and compare with Table III of the paper.

Environment: TRIALS="F1 A1 A2 T1 C1", VARIANTS="0" (up to "0 1 2"), OUT_DIR, RTF (real-time factor limit).
FIXES=1: only the trials with the constraint, with extra_trials.patch applied to a copy of the authors' files.

Two end lines: INSTALLATION (every trial ran to its end and the authors' chain built a box for every object) and
COMPARISON (our criterion, fixed before the first scored run, needs all 15 trials with and without the constraint).
"""
import json
import os
import subprocess
import sys
import tempfile

import numpy as np

import tasks

PAPER = {'Region following': (90, 65.77, 2.14, 89), 'Region avoidance': (90, 58.92, 2.16, 87),
         'Traversable obstacle': (80, 67.26, 1.35, 84), 'Combined': (90, 54.87, 3.01, 85)}
FULL_SET = 15  # five tasks with three start positions
HERE = os.path.dirname(os.path.abspath(__file__))


def mean(records, key):
    """Mean over the records that have the key."""
    values = [r[key] for r in records if key in r]
    return float(np.mean(values)) if values else float('nan')


def main():
    """Run, summarise, decide."""
    out = os.environ.get('OUT_DIR', tempfile.gettempdir())
    names = os.environ.get('TRIALS', 'F1 A1 A2 T1 C1').split()
    variants = [int(v) for v in os.environ.get('VARIANTS', '0').split()]
    fixes = os.environ.get('FIXES', '0') == '1'
    records = []
    for name in names:
        for variant in variants:
            for flag in ([['--fixes']] if fixes else [[], ['--no-constraint']]):
                label = f"{name}_v{variant}_{'without' if '--no-constraint' in flag else 'with'}{'_fixed' * fixes}"
                target = os.path.join(out, label + '.json')
                if not os.path.exists(target):
                    subprocess.run([sys.executable, os.path.join(HERE, 'run_task.py'), name, '--variant',
                                    str(variant), '--out', out, *flag], check=False, timeout=1500)
                if os.path.exists(target):
                    with open(target, encoding='utf-8') as handle:
                        records.append(json.load(handle))
                else:
                    records.append({'task': name, 'constraint': '--no-constraint' not in flag, 'success': False})
    print('[demo] category              constraint  n  SR%   SPL%   FD    BFA%   | paper SR SPL FD BFA')
    for category, paper in PAPER.items():
        for used in (True, False):
            group = [r for r in records if tasks.TASKS[r['task']]['category'] == category and r['constraint'] == used]
            if not group:
                continue
            done = [r for r in group if r.get('reached')]
            tail = '| ' + ' '.join(str(v) for v in paper) if used else '|'
            print(f"[demo] {category:21s} {'with' if used else 'without':10s} {len(group):2d} "
                  f"{100 * np.mean([r.get('success', False) for r in group]):4.0f} {100 * mean(group, 'SPL'):6.1f} "
                  f"{mean(done, 'FD'):5.2f} {100 * mean(done, 'BFA'):6.1f}   {tail}")
    used = [r for r in records if r['constraint']]
    plain = [r for r in records if not r['constraint']]
    for record in used:
        print(f"[demo] {record['task']} start {record.get('variant', '?')} with constraint: "
              f"{'success' if record.get('success', False) else 'no success'}")
    installed = all('length' in r for r in records) and all(
        {o['name'] for o in tasks.TASKS[r['task']]['objects']} <= set(r.get('boxes_map', {})) for r in used)
    print('[demo] INSTALLATION:', 'PASS' if installed else 'FAIL',
          f"({sum('length' in r for r in records)} of {len(records)} trials ran to their end)")
    sr_with = np.mean([r.get('success', False) for r in used])
    bfa = mean([r for r in used if r.get('reached')], 'BFA')
    if fixes:
        print(f'[demo] with extra_trials.patch: success {sum(r.get("success", False) for r in used)} of {len(used)}, '
              f'mean BFA {bfa:.3f}')
        print('[demo] COMPARISON: not scored (our criterion is for the released files)')
        return 0 if installed else 1
    sr_without = np.mean([r.get('success', False) for r in plain])
    checks = {f'success rate with constraint {sr_with:.2f} >= 0.80': sr_with >= 0.8,
              f'mean BFA {bfa:.3f} >= 0.84': bfa >= 0.84,
              f'success rate with constraint > without ({sr_without:.2f})': sr_with > sr_without}
    for text, good in checks.items():
        print(f"[demo] {'ok  ' if good else 'FAIL'} {text}")
    if len(used) < FULL_SET:
        print(f'[demo] COMPARISON: not decided, {len(used)} of {FULL_SET} trials with the constraint and only the easiest '
              'start; VARIANTS="0 1 2" runs all (our full run: 8 of 15, FAIL)')
        return 0 if installed and sr_with > sr_without else 1
    passed = all(checks.values())
    print('[demo] COMPARISON:', 'PASS' if passed else 'FAIL')
    return 0 if installed and passed else 1


if __name__ == '__main__':
    sys.exit(main())
