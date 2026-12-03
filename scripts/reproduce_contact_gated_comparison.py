"""Future explicit reproduction, scientific parameters unchanged, fresh C paths."""
import argparse,json,sys
from pathlib import Path
from kuka_table_sim import contact_gated_comparison as run
from scripts import analyze_contact_gated_comparison as analyze


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);p.add_argument('--report-dir',type=Path,required=True);a=p.parse_args()
    out=a.out.resolve();report=a.report_dir.resolve()
    if not out.is_relative_to(run.ROOT/'results/track-compliance/outputs') or out.exists():raise ValueError('new owned output only')
    if not report.is_relative_to(run.ROOT/'docs') or report.exists():raise ValueError('new owned report only')
    report.mkdir(parents=True);plan=json.loads(run.PLAN.read_text());plan['output_relative']=str(out.relative_to(run.ROOT))
    path=report/'REPRODUCTION_PLAN.json';run.runtime.write(path,plan)
    run.runtime.write(report/'REPRODUCTION_INTENT.json',dict(original_plan_sha256=run.runtime.sha(run.PLAN),wrapper_sha256=run.runtime.sha(__file__),only_plan_change='output_relative',actual_physics_requested='3 cold baselines; same preregistered auxiliary condition, never alter controls/limits'))
    run.PLAN=path;sys.argv=[str(Path(run.__file__)),'--out',str(out)];run.main()
    sys.argv=[str(Path(analyze.__file__)),'--out',str(out),'--report-dir',str(report)];analyze.main()


if __name__=='__main__':main()
