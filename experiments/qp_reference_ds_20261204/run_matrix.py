"""Run the pre-registered 72-run matrix (skips finished runs).

    python run_matrix.py --out <results dir> --jobs 6
"""
import argparse, itertools, json, os, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
PY = '/Users/carl/code/contactPassivity/.venv/bin/python'


def matrix():
    for law, d, k, v, q in itertools.product(('measured', 'reference'), (150, 400), (26600, 38000, 49400), (10, 15, 20), ('on', 'off')):
        yield dict(law=law, d=d, k=k, v=v, qp=q, tag=f'{law}_D{d}_k{k}_v{v}_qp{q}')


def run(c, out):
    run_dir = out / c['tag']
    if (run_dir / 'RESULT.json').exists():
        return c['tag'], 'present', 0.
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', VECLIB_MAXIMUM_THREADS='1')
    cmd = [PY, '-B', str(HERE / 'run_qp.py'), '--law', c['law'], '--d', str(c['d']), '--plant-k', str(c['k']),
           '--speed-mm-s', str(c['v']), '--qp', c['qp'], '--checkpoint', str(HERE / 'checkpoints' / f"{c['law']}_D{c['d']}_k{c['k']}.json"),
           '--settings', str(HERE / 'settings.toml'), '--duration', '11', '--alpha-h', '.005', '--human-cbf-r2', '0', '--out', str(run_dir)]
    t = time.time()
    with open(out / f"{c['tag']}.log", 'w') as log:
        code = subprocess.call(cmd, cwd=HERE, env=env, stdout=log, stderr=subprocess.STDOUT)
    (out / f"{c['tag']}.exit").write_text(f'{code}\n')
    return c['tag'], code, time.time() - t


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--out', type=Path, required=True); ap.add_argument('--jobs', type=int, default=6)
    a = ap.parse_args(); a.out.mkdir(parents=True, exist_ok=True)
    conds = list(matrix()); (a.out / 'MATRIX.json').write_text(json.dumps(conds, indent=1))
    with ThreadPoolExecutor(a.jobs) as ex:
        for i, (tag, code, dt) in enumerate(ex.map(lambda c: run(c, a.out), conds), 1):
            print(f'[{i}/{len(conds)}] {tag} exit={code} {dt:.0f}s', flush=True)


if __name__ == '__main__':
    main()
