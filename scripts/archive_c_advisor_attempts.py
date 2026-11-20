"""Inventory C-only advisor attempts without altering any frozen run."""
import argparse
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inventory(root):
    attempts = []
    for recipe in sorted((root / 'exploration').rglob('RECIPE.json')):
        folder = recipe.parent
        item = {'path': str(folder.relative_to(root)), 'recipe_sha256': sha(recipe),
                'recipe': json.loads(recipe.read_text()), 'status': 'PARTIAL_OR_RUNNING'}
        result = folder / 'engine_result.json'
        if result.exists():
            value = json.loads(result.read_text())
            item.update(status='CLOSED_OBSERVATION', result_sha256=sha(result),
                        result={key: value.get(key) for key in
                                ['first_failure', 'prefix_verified', 'duration_s', 'end_time_s',
                                 'final_mode', 'recoveries', 'strong_human_guard_time_s']})
        for filename in ['STOP.json', 'OBSERVATIONAL_STOP.json', 'RESUMED_SOURCE.json']:
            path = folder / filename
            if path.exists():
                item[filename] = {'sha256': sha(path), 'value': json.loads(path.read_text())}
        item['raw_hashes'] = {name: sha(folder / 'run' / name) for name in
                              ['physical_log.npz', 'ticks.json', 'inputs.json', 'config.json',
                               'summary.json'] if (folder / 'run' / name).exists()}
        attempts.append(item)
    return {'created_utc': datetime.now(timezone.utc).isoformat(),
            'scope': 'Inventory only; CLOSED_OBSERVATION does not imply demo success. '
                     'Live checkpoints can lag actual execution; source runs unchanged.',
            'attempts': attempts}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if args.out.exists():
        raise FileExistsError(args.out)
    report = inventory(args.root)
    args.out.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({'attempts': len(report['attempts']), 'output': str(args.out)}))
