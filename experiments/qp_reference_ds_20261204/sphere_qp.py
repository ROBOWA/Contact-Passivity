"""Weighted torque QP with one 2 ms prediction endpoint."""

from dataclasses import dataclass
from time import perf_counter
import numpy as np
import mujoco
from scipy import sparse
from scipy.optimize import linprog
import osqp


@dataclass(frozen=True)
class QPSettings:
    alpha: float = 0.05
    weights: tuple = (1000.0, 1000.0)  # C,H; normalized squared energy slacks
    sigma_ref_J: tuple = (0.01, 0.01)
    torque_radius_Nm: float = 2.0
    q_step_rad: float = 0.01
    v_step_rad_s: float = 0.2
    hard_tol: float = 1e-12
    alpha_H: float | None = None  # Human override; absent in older configurations.
    human_cbf_r2: float = 0.0

    @property
    def account_alphas(self):
        return self.alpha, self.alpha if self.alpha_H is None else self.alpha_H

    def __post_init__(self):
        for name, value in zip(("alpha", "alpha_H"), self.account_alphas):
            if not isinstance(value, (int, float, np.integer, np.floating)) or not 0 < value < 1:
                raise ValueError(f"{name} must be a finite fraction strictly between zero and one")
        if (
            isinstance(self.human_cbf_r2, (bool, np.bool_))
            or not isinstance(self.human_cbf_r2, (int, float, np.integer, np.floating))
            or not 0 <= self.human_cbf_r2 < 1
        ):
            raise ValueError("human_cbf_r2 must be a finite fraction in [0, 1)")
        for name in ("weights", "sigma_ref_J"):
            values = np.asarray(getattr(self, name), dtype=float)
            if values.shape != (2,) or not np.all(np.isfinite(values) & (values > 0)):
                raise ValueError(
                    f"{name} must contain two finite positive account parameters"
                )


def _contact_branch_admission(model,pred,delta_tau,force_limit):
    g=pred.metadata['contact_domain']
    if not np.any(delta_tau):penetration,raw=g['nominal_endpoint']
    else:
        x=pred.xbar+pred.S@delta_tau;d=mujoco.MjData(model);d.qpos[:]=x[:7]
        mujoco.mj_kinematics(model,d);mujoco.mj_comPos(model,d)
        p=d.geom_xpos[g['tip']];v=p-g['sphere_centre'];rho=np.linalg.norm(v);n=v/rho
        if n[2]<=0:return False
        J=np.zeros((3,model.nv));mujoco.mj_jacGeom(model,d,J,None,g['tip'])
        penetration=g['sphere_radius']+g['radius']-rho
        raw=g['k']*max(0.,penetration)+g['c']*(-float(n@J@x[7:]))+g['beta']
    if pred.branch=='free':return penetration<=0
    if penetration<0 or raw>force_limit:return False
    if pred.branch=='active':return 0<=raw<=g['cap']
    if pred.branch=='saturated':return raw>=g['cap']
    return pred.branch=='clipped_release' and raw<=0


def build_rows(
    pred, model, base, nominal, previous, settings=QPSettings(), previous_human_margin_J=None
):
    c = base["physical_limits_unchanged"]
    A = []
    b = []
    names = []
    softA = []
    softb = []
    which = []

    def row(a, u, name):
        # Only +inf designates an absent upper bound for an uncapped account.
        if u == np.inf:
            return
        coefficients = np.asarray(a, dtype=float)
        if not np.isfinite(u) or not np.isfinite(coefficients).all():
            raise ValueError(f"nonfinite hard constraint: {name}")
        A.append(coefficients)
        b.append(float(u))
        names.append(name)

    alpha_C, alpha_H = settings.account_alphas
    r1 = 1 - alpha_H
    current_H = pred.current_m[1]
    target_H = r1 * current_H
    use_history = settings.human_cbf_r2 > 0 and previous_human_margin_J is not None
    if use_history:
        if not np.isfinite(previous_human_margin_J):
            raise ValueError("previous human decision margin must be finite")
        # z[k+1] >= r2*z[k], with z[k] = m[k] - r1*m[k-1].
        target_H += settings.human_cbf_r2 * (current_H - r1 * previous_human_margin_J)
    for account, target in enumerate(((1 - alpha_C) * pred.current_m[0], target_H)):
        for j, m in enumerate(pred.robust_branch_margins[account]):
            G = pred.branch_G[account, j]
            if m == np.inf:
                continue
            row(-G, m, f"{'C' if account == 0 else 'H'}_reserve_capbranch{j}")
            softA.append(-G)
            softb.append(m - target)
            which.append(account)
    bounds = np.array(c["guarded_joint_range_rad"])
    vmax = c["joint_speed_rad_s"]
    q0 = pred.metadata["q0"]
    v0 = pred.metadata["v0"]
    tcp = model.site("tcp").id
    tb = model.site_bodyid[tcp]
    tl = model.site_pos[tcp]
    S = pred.S
    q = pred.endpoint.q
    v = pred.endpoint.v
    for i in range(7):
        row(-S[i], q[i] - bounds[i, 0], f"1.0:qlo{i}")
        row(S[i], bounds[i, 1] - q[i], f"1.0:qhi{i}")
        row(S[7 + i], vmax - v[i], f"1.0:vhi{i}")
        row(-S[7 + i], vmax + v[i], f"1.0:vlo{i}")
        row(S[i], settings.q_step_rad - (q[i] - q0[i]), f"1.0:qdomain+{i}")
        row(-S[i], settings.q_step_rad + (q[i] - q0[i]), f"1.0:qdomain-{i}")
        row(
            S[7 + i],
            settings.v_step_rad_s - (v[i] - v0[i]),
            f"1.0:vdomain+{i}",
        )
        row(
            -S[7 + i],
            settings.v_step_rad_s + (v[i] - v0[i]),
            f"1.0:vdomain-{i}",
        )
    tcp_point = pred.endpoint.point(tb, tl)
    J = tcp_point.jacobian @ S[:7]
    for i in range(3):
        row(J[i], c["tcp_high_m"][i] - tcp_point.position[i], f"1.0:tcp_hi{i}")
        row(-J[i], tcp_point.position[i] - c["tcp_low_m"][i], f"1.0:tcp_lo{i}")
    # C's actual tool-only upper-sphere/contact-circle domain; no planar mu map.
    g=pred.metadata['contact_domain'];dv=tcp_point.position-g['sphere_centre'];rho=np.linalg.norm(dv);n=dv/rho
    Bgeo=np.eye(3)-g['radius']/rho*(np.eye(3)-np.outer(n,n))
    cp=tcp_point.position-g['radius']*n;CJ=Bgeo@J
    radial=cp[:2]-np.asarray(base['field']['centre_world_xy_m']);radius=np.linalg.norm(radial)
    if radius<=0:raise ValueError('undefined spherical contact azimuth')
    row(-(radial/radius)@CJ[:2],radius-base['field']['r_domain_min_m'],'sphere:DSradial')
    row(-J[2],tcp_point.position[2]-g['sphere_centre'][2],'sphere:upper_hemisphere')
    row(
        pred.normal_torque_jacobian,
        c["table_Fn_high_N"] - pred.normal_endpoint,
        "1.0:normal_upper",
    )
    # Keep the predicted endpoint on the branch used to build A_k.
    g = pred.metadata["contact_domain"]
    depth = g["delta"] + g["delta_x"] @ pred.delta
    depth_G = g["delta_x"] @ S
    raw = g["raw"] + g["raw_x"] @ pred.delta
    raw_G = g["raw_x"] @ S
    if pred.branch == "free":
        row(depth_G, -depth, "1.0:free_gap")
    else:
        row(-depth_G, depth, "1.0:engaged_depth")
        if pred.branch == "clipped_release":
            row(raw_G, -raw, "1.0:release_raw")
        elif pred.branch == "active":
            row(-raw_G, raw, "1.0:active_raw_min")
            row(raw_G, g["cap"] - raw, "1.0:active_raw_max")
        else:
            row(-raw_G, raw - g["cap"], "1.0:saturated_raw")
            # The estimator's upper clip may otherwise hide an overload.
            row(raw_G, c["table_Fn_high_N"] - raw, "1.0:raw_force_upper")
    limits = np.array(c["torque_amplitude_Nm"])
    rates = np.array(c["slew_Nm_s"])
    budget = rates * 0.002
    lo = np.maximum.reduce(
        [
            -limits - nominal,
            previous - budget - nominal,
            np.full(7, -settings.torque_radius_Nm),
        ]
    )
    hi = np.minimum.reduce(
        [
            limits - nominal,
            previous + budget - nominal,
            np.full(7, settings.torque_radius_Nm),
        ]
    )
    velocity_q = np.einsum("kij,j->ik", tcp_point.jacobian_q, pred.endpoint.v)
    task = velocity_q @ pred.S[:7] + tcp_point.jacobian @ pred.S[7:]
    Q = (
        np.diag(1 / limits**2)
        + task.T @ task
        + np.outer(pred.normal_torque_jacobian, pred.normal_torque_jacobian)
    )
    return dict(
        A=np.array(A),
        b=np.array(b),
        names=names,
        softA=np.array(softA),
        softb=np.array(softb),
        which=np.array(which),
        human_shaping=dict(
            effective_order=2 if use_history else 1,
            r2=settings.human_cbf_r2,
            previous_margin_J=previous_human_margin_J if use_history else None,
            target_J=target_H,
        ),
        lo=lo,
        hi=hi,
        Q=Q,
        contact_admission=lambda du: _contact_branch_admission(
            model, pred, du, c["table_Fn_high_N"]
        ),
    )


def solve_rows(rows, nominal, settings=QPSettings()):
    start = perf_counter()
    A, b = rows["A"], rows["b"]
    SA, Sb = rows["softA"], rows["softb"]
    lo, hi = rows["lo"], rows["hi"]
    which = rows["which"]
    if np.any(lo > hi):
        return dict(
            accepted=False, cause="ACTUATOR_BOX_EMPTY", timing_s=perf_counter() - start
        )
    if np.all(b >= 0) and np.all(Sb >= 0) and np.all(lo <= 0) and np.all(hi >= 0):
        if "contact_admission" in rows and not rows["contact_admission"](np.zeros(7)):
            return dict(
                accepted=False,
                cause="CONTACT_BRANCH_REJECT",
                solver_called=False,
                timing_s=perf_counter() - start,
            )
        return dict(
            accepted=True,
            cause="EXACT_ZERO_QP_OPTIMUM",
            torque=nominal.copy(),
            delta=np.zeros(7),
            sigma_J=np.zeros(2),
            timing_s=perf_counter() - start,
            solver_called=False,
        )
    B = np.linalg.solve(np.linalg.cholesky(rows["Q"]).T, np.eye(7))
    norm = np.array(settings.sigma_ref_J)
    w = np.array(settings.weights)
    E = np.eye(2)[which] * norm
    raw = np.vstack(
        [
            np.c_[A @ B, np.zeros((len(b), 2))],
            np.c_[SA @ B, -E],
            np.c_[B, np.zeros((7, 2))],
            np.c_[np.zeros((2, 7)), np.eye(2)],
        ]
    )
    lower = np.r_[np.full(len(b) + len(Sb), -np.inf), lo, [0.0, 0.0]]
    upper = np.r_[b, Sb, hi, [np.inf, np.inf]]
    scale = np.maximum(
        np.maximum(
            np.linalg.norm(raw, axis=1), np.where(np.isfinite(upper), abs(upper), 0)
        ),
        1e-12,
    )
    solver = osqp.OSQP()
    solver.setup(
        P=sparse.diags(np.r_[np.ones(7), w], format="csc"),
        q=np.zeros(9),
        A=sparse.csc_matrix(raw / scale[:, None]),
        l=lower / scale,
        u=upper / scale,
        eps_abs=1e-9,
        eps_rel=1e-9,
        max_iter=30000,
        polishing=True,
        warm_starting=False,
        verbose=False,
    )
    r = solver.solve(raise_error=False)
    meta = dict(
        solver_status=r.info.status,
        iterations=r.info.iter,
        solver_called=True,
        timing_s=perf_counter() - start,
    )
    if r.info.status_val not in (1, 2):
        # Independent hard-polyhedron classification: soft slacks cannot cause infeasibility.
        rs = np.maximum(np.maximum(np.linalg.norm(A, axis=1), abs(b)), 1e-12)
        phase = linprog(
            np.zeros(7),
            A_ub=A / rs[:, None],
            b_ub=b / rs,
            bounds=list(zip(lo, hi)),
            method="highs",
        )
        return dict(
            accepted=False,
            cause="HARD_INFEASIBLE" if phase.status == 2 else "NUMERICAL_REJECT",
            hard_LP_status=phase.message,
            **meta,
        )
    delta = B @ r.x[:7]
    sig = norm * r.x[7:]
    excess = float(np.max(A @ delta - b))
    soft = float(np.max(SA @ delta - Sb - sig[which]))
    box = float(max(np.max(lo - delta), np.max(delta - hi)))
    meta.update(hard_max_excess=excess, soft_max_excess_J=soft, box_max_excess_Nm=box)
    if (
        excess > settings.hard_tol
        or soft > settings.hard_tol
        or box > 1e-7
        or min(sig) < -1e-12
    ):
        return dict(accepted=False, cause="ORIGINAL_UNIT_NUMERICAL_REJECT", **meta)
    if "contact_admission" in rows and not rows["contact_admission"](delta):
        return dict(accepted=False, cause="CONTACT_BRANCH_REJECT", **meta)
    return dict(
        accepted=True,
        cause="WEIGHTED_QP",
        torque=nominal + delta,
        delta=delta,
        sigma_J=sig,
        **meta,
    )
