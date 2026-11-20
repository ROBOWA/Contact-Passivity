"""Checkpoint-1 bounded native ON/OFF smoke, with frozen A inputs in C only.

This is a short integration/parity fixture, not a yielding effectiveness study.
"""
from dataclasses import asdict
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
from time import perf_counter
import numpy as np

from kuka_table_sim.force_field import ForceFieldConfig
from kuka_table_sim.stage13_study import GridConfig,initialize
from kuka_table_sim.stage9_study import run,write
from kuka_table_sim.full3d_input import make_episode


def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    root=Path.cwd().resolve()
    assert root.name=='track-compliance'
    assert subprocess.check_output(['git','branch','--show-current'],text=True).strip()=='track/compliance'
    parser=argparse.ArgumentParser();parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args();out=args.out.resolve();out.mkdir(parents=True,exist_ok=False)
    assert out.is_relative_to(root/'results/track-compliance/outputs/force_field_v1')
    assets=out/'inputs';assets.mkdir(exist_ok=False)
    a=Path('/Users/carl/code/contactPassivity/results/worktrees/track-failure/results/track-failure/outputs/stage13_contact_policy_fixes')
    checkpoint='7203b1475a9a3e6a68ffb0fdafaa38bc75b98b96'
    assert json.loads((a/'COMMIT.json').read_text())['commit']==checkpoint
    manifest=json.loads((a/'ARTIFACTS.json').read_text())['files'];records=[]
    source_index=a/'matched_final/sources.json'
    assert sha(source_index)==manifest['matched_final/sources.json']['sha256']
    copied_sources=json.loads(source_index.read_text())
    for name in ['native_model.mjb','sites.json','S4_D1/anchor.npz','S4_D1/source.json']:
        source=a/'matched_final/inputs'/name;target=assets/name;target.parent.mkdir(exist_ok=True)
        expected=manifest.get(str(source.relative_to(a)))
        if expected is None:
            expected=next(v for v in copied_sources.values() if isinstance(v,dict) and v.get('copy')==str(source))
        assert sha(source)==expected['sha256']
        if 'bytes' in expected:assert source.stat().st_size==expected['bytes']
        shutil.copyfile(source,target)
        assert sha(source)==sha(target)
        records.append(dict(source=str(source),copy=str(target),sha256=sha(target)))
    frozen=out/'executed_sources';frozen.mkdir(exist_ok=False)
    for source in sorted((root/'kuka_table_sim').glob('*.py')):shutil.copyfile(source,frozen/source.name)
    shutil.copyfile(__file__,out/'executed_check.py')
    write(out/'source_provenance.json',dict(original_baseline='6b62dceb57038b110c29d8154105f8b19ead8207',
        integrated_A_checkpoint=checkpoint,precommit_HEAD=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        dirty_patch_sha256=hashlib.sha256(subprocess.check_output(['git','diff','--binary','HEAD'])).hexdigest(),
        module_sha256={p.name:sha(p) for p in frozen.glob('*.py')},inputs=records))
    site=json.loads((assets/'sites.json').read_text())['sites']['S4']
    with np.load(assets/'S4_D1/anchor.npz',allow_pickle=False) as z:
        be=float(z['energy'])-float(z['E_min']);bh=float(z['B_H'])
    results={}
    for enabled in [False,True]:
        name='on' if enabled else 'off';folder=out/name
        cfg=GridConfig(force_field=ForceFieldConfig(enabled=enabled),c_full_3d=True,
            contact_governor=True,native_force_upper_advisory=True,
            tool_speed_m_s=None,Track_force_low_N=None,include_yield_followup=False,
            component_anchor_path=str(assets/'S4_D1/anchor.npz'),site_catalog_path=str(assets/'sites.json'),
            shared_native_model=str(assets/'native_model.mjb'),
            human_body=site['body'],human_local=tuple(site['local_m']),human_surface_normal_local=tuple(site['normal_local']),
            b_E0_J=be,B_H0_J=bh,maximum_s=.325,active_block_steps=2,nominal_block_steps=20,
            planar_direction_policy='world',planar_direction_world=(1.,-2.,3.),
            planar_offset_m=.003,planar_ramp_s=.005,planar_hold_s=.005)
        start=perf_counter();summary=run(folder,cfg,initialize_fn=lambda c:initialize(c,folder),episode_factory=make_episode)
        elapsed=perf_counter()-start
        with np.load(folder/'physical_log.npz',allow_pickle=False) as z:
            force=z['human_force'];velocity=z['human_velocity']
            identity=float(np.max(abs(z['p_H']+np.sum(force*velocity,axis=1))))
            banks=[float(z['b_E'].min()),float(z['B_H'].min())]
            signed_gravity=float(z['delta_U_g_J'].sum())
            assert not np.any(z['c_T']) and not np.any(z['c_R']) and identity<1e-12
            rows=len(z['t']);normal_peak=float(abs(force[:,2]).max())
        ticks=json.loads((folder/'ticks.json').read_text())
        active=[r for r in ticks if r.get('qp',{}).get('objective',{}).get('field',{}).get('active')]
        events=json.loads((folder/'events.json').read_text())
        attempts=json.loads((folder/'attempts.json').read_text())
        results[name]=dict(summary=summary,wall_s=elapsed,actual_native_rows=rows,
            field_active_ticks=len(active),peak_delta_Nm=max([r.get('qp_delta_peak_Nm',0.) for r in active],default=0.),
            primary_optima=[r['qp']['diagnostics']['level1_optimum'] for r in active],
            maximum_human_power_identity_error_W=identity,minimum_balances_J=banks,
            signed_gravity_exchange_J=signed_gravity,actual_human_force_z_peak_N=normal_peak,config=asdict(cfg),
            candidate_failure_events=[r for r in events if r['kind']=='candidate_failure'],
            rejected_proposals=[r for r in attempts if r.get('reason')=='proposal_rejected_stored_fallback'],
            actual_active_field_records=[r['qp']['objective'] for r in active])
        write(out/'smoke.json',results)
        assert summary['prefix_verified'] and summary.get('first_failure') is None,summary
        assert normal_peak>0
        if enabled:assert active,'no active field was exercised'
    with np.load(out/'on/physical_log.npz',allow_pickle=False) as on, np.load(out/'off/physical_log.npz',allow_pickle=False) as off:
        comparison={k:float(abs(on[k]-off[k]).max()) for k in ['q','qvel','human_velocity','tau_a','b_E','B_H']}
    write(out/'smoke.json',dict(results=results,ON_OFF_maximum_absolute_differences=comparison,
        timing_scope='one short ON/OFF integration fixture; no latency distribution or real-time claim',
        wall_increment_s=results['on']['wall_s']-results['off']['wall_s']))
    print(json.dumps({k:{f:v[f] for f in ['wall_s','actual_native_rows','field_active_ticks','peak_delta_Nm','minimum_balances_J']} for k,v in results.items()}))


if __name__=='__main__':main()
