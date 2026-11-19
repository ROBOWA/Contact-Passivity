import numpy as np
import pytest

from kuka_table_sim.stage10_direction_supplement import fixed_task_directions


@pytest.mark.parametrize('phase',[0.,2.925869958046914,4.4966662848493115])
def test_declared_task_basis_is_orthonormal_and_oblique_is_exact_45deg_fixed_world(phase):
    d,b=fixed_task_directions(phase)
    matrix=b['basis_radial_tangent_normal']
    np.testing.assert_allclose(matrix.T@matrix,np.eye(3),rtol=0,atol=1e-14)
    assert np.linalg.det(matrix)==pytest.approx(1.)
    for name in ('tangent','radial','normal'):
        np.testing.assert_array_equal(d[name+'_minus'],-d[name+'_plus'])
    t,r,n=b['tangent_world'],b['radial_world'],b['normal_world']
    assert np.linalg.norm(d['oblique45'])==pytest.approx(1.)
    assert d['oblique45']@t==pytest.approx(-1/np.sqrt(2.))
    assert d['oblique45']@r==pytest.approx(1/np.sqrt(2.))
    assert d['oblique45']@n==pytest.approx(0.)
    assert 'fixed world' in b['direction_definition']


def test_undefined_reference_phase_is_rejected():
    with pytest.raises(ValueError):fixed_task_directions(float('nan'))
