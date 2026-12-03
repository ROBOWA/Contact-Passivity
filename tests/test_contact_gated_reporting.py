"""Hand-calculated air/reference/loaded-population checks; no physics."""
import numpy as np
from scripts.analyze_contact_gated_comparison import window


def test_no_contact_is_null_not_zero_and_air_uses_corresponding_geometric_reference():
    gap=.004*np.arctanh(2/3)
    z={'tick':np.array([0]),'gap':np.array([gap]),'Fn_true':np.array([0.])}
    r=window(z,0.,.00025,np.array([.005]),np.array([.010]),np.array([.005]))
    assert r['loaded_n']==0 and r['Fn_loaded_N'] is None and r['speed_loaded_mm_s'] is None
    assert abs(r['speed_error_air_mm_s']['RMSE']-5.)<1e-12
    assert r['geometric_speed_error_air_mm_s']['RMSE']<1e-12


def test_contact_subset_does_not_hide_air_from_whole_clock():
    gap=.004*np.arctanh(2/3)
    z={'tick':np.array([0,1]),'gap':np.array([gap,-.0002]),'Fn_true':np.array([0.,10.])}
    r=window(z,0.,.0005,np.array([.005,.010]),np.array([.010,.010]),np.array([.005,0.]))
    assert r['observed_n']==2 and r['loaded_n']==1 and r['loaded_fraction']==.5
    assert abs(r['force_error_all10_N']['RMSE']-np.sqrt(50))<1e-12
    assert r['force_error_loaded10_N']['RMSE']==0.
    assert r['geometric_speed_error_all_mm_s']['RMSE']<1e-12
