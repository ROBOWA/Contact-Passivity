import json

import pytest

from kuka_table_sim.stage10_guard_figures import iter_json_array,guard_nodes


def test_stream_array_preserves_strings_nesting_and_cross_chunk(tmp_path):
    p=tmp_path/'a.json';values=[dict(a='bracket ] inside',nested=[1,dict(b='x'*100)]),dict(x=2)]
    p.write_text(json.dumps(values,indent=2))
    assert list(iter_json_array(p,chunk_size=7))==values


def test_incomplete_array_refused(tmp_path):
    p=tmp_path/'a.json';p.write_text('[{"a":2}')
    with pytest.raises(ValueError):list(iter_json_array(p,chunk_size=3))


def test_guard_selection_uses_saved_nodes_not_interpolated_crossing(tmp_path):
    p=tmp_path/'a.json';p.write_text(json.dumps([dict(t_s=t,actual_balances_J=[1,2],reserves_J=[.1,.2],raw_theta_J=[.3,.4],theta_qp_J=[.5,.6],mode='Track') for t in [0,.001,.002,.003]]))
    out=guard_nodes(p,[dict(time_s=.002)],half_window_s=.001)
    assert [r['time_s'] for r in out[0]]==[.001,.002,.003]
    assert out[0][1]['raw_J']==[.3,.4] and out[0][1]['shaped_J']==[.5,.6]
