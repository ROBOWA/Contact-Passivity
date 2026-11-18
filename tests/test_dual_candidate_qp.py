"""Deterministic algebraic candidate tests; no physical filter acceptance claim."""
import numpy as np
import pytest

from kuka_table_sim.dual_candidate_qp import (
    solve_candidate,tracking_hessian,advance_shaping,
)


def solve(*, nominal=None, previous=None, limits=None, rates=None,
          hard_A=None,hard_upper=None,soft_A=None,soft_upper=None,
          normalizers=None,weights=None,H=None,**kw):
    nominal=np.zeros(2) if nominal is None else np.asarray(nominal,float)
    n=len(nominal)
    return solve_candidate(nominal,np.zeros(n) if previous is None else previous,
        np.full(n,10.) if limits is None else limits,
        np.full(n,100.) if rates is None else rates,.1,
        np.empty((0,n)) if hard_A is None else hard_A,
        np.empty(0) if hard_upper is None else hard_upper,
        np.empty((0,n)) if soft_A is None else soft_A,
        np.empty(0) if soft_upper is None else soft_upper,
        np.empty(0) if normalizers is None else normalizers,
        np.empty(0) if weights is None else weights,
        np.eye(n) if H is None else H,**kw)


def test_no_human_nominal_exact_zero_both_objective_levels():
    r=solve(soft_A=[[0.,0.],[1.,0.]],soft_upper=[0.,1.],
            normalizers=[1.,2.],weights=[1.,1.])
    assert r.solved and r.status=='solved_nominal'
    assert np.array_equal(r.torque,np.zeros(2))
    assert np.array_equal(r.sigma,np.zeros(2))
    assert r.level1_optimum==0 and r.normalized_slack_cost==0
    assert r.timings['total']>=0


def test_hard_prefix_correction_and_tracking_optimum():
    r=solve(hard_A=[[-1.,0.]],hard_upper=[-1.])
    assert r.solved
    np.testing.assert_allclose(r.delta,[1.,0.],atol=1e-7)
    assert r.sigma.shape==(0,) and r.diagnostics['max_hard_violation']<1e-8


def test_slack_minimum_precedes_arbitrarily_expensive_tracking():
    r=solve(soft_A=[[-1.,0.]],soft_upper=[-1.],normalizers=[1.],weights=[1.],
            H=np.diag([1e6,1.]))
    assert r.solved
    assert r.level1_optimum==0.
    assert r.delta[0]>1.-2e-7
    assert r.sigma[0]<2e-8
    assert r.diagnostics['tracking_cost']>4.9e5


def test_unavoidable_positive_slack_is_solved_not_infeasible():
    r=solve(soft_A=[[1.,0.],[-1.,0.]],soft_upper=[-2.,-2.],
            normalizers=[1.,1.],weights=[1.,1.],limits=[1.,1.])
    assert r.solved and r.status=='solved'
    np.testing.assert_allclose(r.delta,[0.,0.],atol=1e-6)
    np.testing.assert_allclose(r.sigma,[2.,2.],atol=1e-7)
    assert abs(r.level1_optimum-4.)<1e-8
    assert abs(r.normalized_slack_cost-4.)<2e-8


def test_weighted_normalized_slack_changes_first_level_priority():
    # |delta|<=1; row 0 is four times as expensive in normalized units.
    r=solve(soft_A=[[1.,0.],[-1.,0.]],soft_upper=[-2.,-2.],
            normalizers=[.5,1.],weights=[2.,1.],limits=[1.,1.])
    assert r.solved
    assert r.delta[0]<-1.+1e-6
    np.testing.assert_allclose(r.sigma,[1.,3.],atol=1e-6)
    assert abs(r.level1_optimum-7.)<1e-7


def test_injected_hard_infeasibility_is_distinct_from_soft_slack():
    r=solve(hard_A=[[1.,0.],[-1.,0.]],hard_upper=[-2.,-2.],
            soft_A=[[0.,0.]],soft_upper=[-100.],normalizers=[1.],weights=[1.])
    assert not r.solved and r.status=='hard_affine_infeasible'
    assert r.torque is None and r.delta is None and r.sigma is None


def test_constant_hard_row_infeasible_even_when_slack_is_unlimited():
    r=solve(hard_A=[[0.,0.]],hard_upper=[-1.])
    assert not r.solved and r.status=='hard_affine_infeasible'


def test_actual_torque_magnitude_and_slew_are_hard_without_clipping():
    nominal=np.array([100.,-100.]);previous=np.array([.4,-.4])
    r=solve(nominal=nominal,previous=previous,limits=[1.,1.],rates=[.5,.5])
    assert r.solved
    assert np.all(abs(r.torque)<=1.+1e-7)
    assert np.all(abs(r.torque-previous)<=.05+1e-7)
    np.testing.assert_allclose(r.torque,[.45,-.45],atol=1e-7)
    np.testing.assert_allclose(r.torque,nominal+r.delta,atol=0,rtol=0)


def test_empty_actuator_slew_intersection_returns_infeasible():
    r=solve(previous=[2.,0.],limits=[1.,1.],rates=[0.,1.])
    assert not r.solved and r.status=='hard_actuator_bounds_infeasible'


def test_mixed_physical_row_units_and_infinite_tautology():
    r=solve(hard_A=[[-1e-7,0.],[0.,1.],[0.,0.]],hard_upper=[-2e-7,1.,np.inf],
            hard_tolerances=[1e-12,1e-9,1e-9])
    assert r.solved
    assert r.delta[0]>=2.-1e-6
    assert r.diagnostics['max_hard_violation']<1e-10


def test_tracking_hessian_matches_original_quadratic_cost():
    rng=np.random.default_rng(210)
    L=rng.normal(size=(7,7))*.001;Jlin=rng.normal(size=(3,7));Jang=rng.normal(size=(3,7))
    Wtau=np.diag(np.arange(1.,8.));Wv=np.diag([2.,3.,4.]);womega=1.7
    H=tracking_hessian(Wtau,Jlin,Jang,L,Wv,womega)
    d=rng.normal(size=7);dv=Jlin@L@d;dw=Jang@L@d
    expected=.5*d@Wtau@d+.5*dv@Wv@dv+.5*womega*(dw@dw)
    assert abs(.5*d@H@d-expected)<1e-12
    assert np.linalg.eigvalsh(H).min()>0


def test_shaping_jump_is_exogenous_clipped_and_independent_of_guards():
    old=np.array([.2,.1]);raw=np.array([1.,0.]);gamma=np.array([.5,.2]);copies=[x.copy() for x in [old,raw,gamma]]
    actual_balances=np.array([.0003,.0001]);guard_raw=np.array([.0002,.00008])
    balances_before=actual_balances.copy();guard_before=guard_raw.copy()
    updated=advance_shaping(old,raw,gamma,.01)
    np.testing.assert_allclose(updated,[.205,.098],atol=1e-15)
    for x,c in zip([old,raw,gamma],copies):assert np.array_equal(x,c)
    assert np.array_equal(actual_balances,balances_before)
    assert np.array_equal(guard_raw,guard_before)
    assert not np.shares_memory(updated,raw)
    np.testing.assert_array_equal(advance_shaping(updated,raw,[0.,0.],.01),updated)


@pytest.mark.parametrize('which',['bad_normalizer','bad_H','bad_rate'])
def test_invalid_configuration_raises_not_ordinary_infeasibility(which):
    with pytest.raises(ValueError):
        if which=='bad_normalizer':
            solve(soft_A=[[1.,0.]],soft_upper=[1.],normalizers=[0.],weights=[1.])
        elif which=='bad_H':solve(H=np.diag([1.,-1.]))
        else:solve(rates=[-1.,1.])
