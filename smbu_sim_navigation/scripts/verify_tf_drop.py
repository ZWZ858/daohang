#!/usr/bin/env python3
"""Compare two TF snapshots and check them against the task-2 drop list in the config.

Expected result for task 2:
  before_edges - after_edges == configured drop edges   (exactly, nothing else disappears)
  after_edges  - before_edges == {}                     (no new edges appear)
"""

import argparse
import json
import sys
from pathlib import Path

import yaml


def load_edges(path):
    with open(path, 'r', encoding='utf-8') as fh:
        data = json.load(fh)
    return {(e['parent'], e['child']) for e in data['edges']}


def fmt(edge):
    return '%s -> %s' % edge


def main():
    parser = argparse.ArgumentParser(description='Verify TF drop list against two snapshots')
    parser.add_argument('--before', required=True)
    parser.add_argument('--after', required=True)
    parser.add_argument('--config', default=str(Path(__file__).resolve().parent.parent / 'config' / 'nav_tasks.yaml'))
    args = parser.parse_args()

    with open(args.config, 'r', encoding='utf-8') as fh:
        cfg = yaml.safe_load(fh)
    drop = {tuple(e.split('->')) for e in cfg.get('task2', {}).get('drop_edges', [])}

    before = load_edges(args.before)
    after = load_edges(args.after)

    removed = before - after
    added = after - before
    ok = True
    print('before edges: %d, after edges: %d, configured drop list: %d' % (len(before), len(after), len(drop)))

    if removed == drop:
        print('[ok] removed edges match the drop list exactly')
    else:
        ok = False
        only_removed = removed - drop
        only_configured = drop - removed
        if only_configured:
            print('[FAIL] configured to drop but still present:')
            for e in sorted(only_configured):
                print('   ', fmt(e))
        if only_removed:
            print('[FAIL] disappeared but not on the drop list:')
            for e in sorted(only_removed):
                print('   ', fmt(e))

    if added:
        ok = False
        print('[FAIL] new edges appeared in the reduced tree:')
        for e in sorted(added):
            print('   ', fmt(e))
    else:
        print('[ok] no new edges appeared')

    print('removed edges:')
    for e in sorted(removed):
        print('   ', fmt(e))

    if not ok:
        sys.exit(1)


if __name__ == '__main__':
    main()
