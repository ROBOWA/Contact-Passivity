"""Gravity bank labels must never be applied to total-work or shifted displays."""
import numpy as np
import pytest
from kuka_table_sim.stage11_visuals import validate_gravity_channels


def source():
    dt=.00025;pa=np.array([1.,-2.]);du=np.array([.0001,-.0002])
    u=np.array([4.,4.0001]);work=pa*dt-du
    return dict(t=np.array([1.,1.+dt]),t_end=np.array([1.+dt,1.+2*dt]),P_a=pa,
        U_g_start=u,U_g_end=u+du,delta_U_g_J=du,W_E_debit_J=work,
        P_E_residual=work/dt,P_g_instantaneous=np.array([.4,-.8]),
        controller_accounting=np.array(['gravity_settled']*2))


def test_actual_signed_native_channels_pass_without_changing_physical_Pa():
    a=source();pa=a['P_a'].copy();r=validate_gravity_channels(a,{'config':{'controller_accounting':'gravity_settled'}})
    assert r['mode']=='gravity_settled'
    np.testing.assert_array_equal(a['P_a'],pa)


def test_old_or_mixed_account_mode_cannot_receive_new_bank_label():
    with pytest.raises(ValueError):validate_gravity_channels(source(),{'config':{'controller_accounting':'actuator_work'}})
    a=source();a['controller_accounting'][1]='actuator_work'
    with pytest.raises(ValueError):validate_gravity_channels(a,{'controller_accounting':'gravity_settled'})


def test_misaligned_or_nan_gravity_channels_fail_before_render():
    a=source();a['W_E_debit_J'][0]+=.001
    with pytest.raises(ValueError):validate_gravity_channels(a,{'controller_accounting':'gravity_settled'})
    a=source();a['P_g_instantaneous'][0]=np.nan
    with pytest.raises(ValueError):validate_gravity_channels(a,{'controller_accounting':'gravity_settled'})
