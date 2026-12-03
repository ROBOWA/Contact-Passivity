"""Explicit future reproduction in NEW owned output/report directories only.

Uses the frozen runtime unchanged; changes only the plan's output path. The
three 50% references are reused by exact hash, never re-simulated silently.
Not invoked by the completed scientific evaluation.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
from kuka_table_sim import rss_stage1_comparison as run
from scripts import analyze_rss_stage1_comparison as analyze


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--report-dir', type=Path, required=True)
    a = p.parse_args(); out = a.out.resolve(); report = a.report_dir.resolve()
    if not out.is_relative_to(run.ROOT/'results/track-compliance/outputs'):
        raise ValueError('new C-owned output required')
    if not report.is_relative_to(run.ROOT/'docs') or out.exists() or report.exists():
        raise ValueError('new owned report/output only; preserve archived evidence')
    plan = json.loads(run.PLAN.read_text()); plan['new_output'] = str(out.relative_to(run.ROOT))
    report.mkdir(parents=True)
    planpath = report/'REPRODUCTION_PLAN.json'
    run.runtime.write(planpath, plan)
    run.runtime.write(report/'REPRODUCTION_INTENT.json', dict(
        wrapper_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        original_plan_sha256=run.runtime.sha(run.PLAN), only_plan_change='new_output',
        reuse='three same original frozen 50% trajectories, preflight hashes mandatory'))
    run.PLAN = planpath
    sys.argv = [str(Path(run.__file__)), '--out', str(out)]; run.main()
    analyze.DOC = report
    sys.argv = [str(Path(analyze.__file__)), '--out', str(out)]; analyze.main()


if __name__ == '__main__': main()
