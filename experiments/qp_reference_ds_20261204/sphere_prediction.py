"""Manuscript-v5 Eq(8)-(10), opt-in analytic joint-state/torque prediction.

No finite differences and no nonlinear MuJoCo candidate rollouts. Registered
geometry and current/past force estimates are inputs; future realized forces
never enter this module. Rigid-body state derivatives use analytic hinge Jacobians and momentum balances.
Credit is zero. Work/prediction allowances are separate, uncalibrated inputs.
"""

from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from kuka_table_sim.v5_dynamics import AnalyticRobot


@dataclass(frozen=True)
class PredictionConfig:
    Ts: float = 0.002
    TB: float = 0.05
    D0: tuple = (20.0, 20.0, 16.0, 12.0, 6.0, 4.0, 2.0)
    rho: float = 0.30
    epsilon: tuple = (
        1e-5,
        1e-6,
    )  # C,H joules; explicit assumptions, not certified bounds
    eta_plus: tuple = (
        1e-5,
        1e-6,
    )  # C,H candidate-prediction only, separate from switch eta
    caps: tuple = (None, None)  # C,H; None means uncapped
    mu: float = 0.15
    normal_force_max_N: float = (
        15.0  # original model saturation, not the plant force limit
    )

    def validate(self):
        if self.Ts != 0.002 or self.TB <= 0 or self.rho != 0.30:
            raise ValueError("v5 requires Ts=.002,rho=.30,positive TB")
        if not np.isfinite(self.normal_force_max_N) or self.normal_force_max_N <= 0:
            raise ValueError("positive finite upper clip for the normal estimator")
        d = np.asarray(self.D0, float)
        if d.shape != (7,) or np.any(d <= 0) or not np.isfinite(d).all():
            raise ValueError("positive seven-axis D0")
        if (
            np.shape(self.epsilon) != (2,)
            or np.shape(self.eta_plus) != (2,)
            or np.any(np.r_[self.epsilon, self.eta_plus] < 0)
            or not np.isfinite(np.r_[self.epsilon, self.eta_plus]).all()
        ):
            raise ValueError("nonnegative C,H work and prediction allowances")
        if len(self.caps) != 2 or any(
            x is not None and (not np.isfinite(x) or x < 0) for x in self.caps
        ):
            raise ValueError("nonnegative account caps")
        if self.mu < 0 or not np.isfinite(self.mu):
            raise ValueError("finite nonnegative mu required")


@dataclass
class LocalPrediction:
    xbar: np.ndarray
    S: np.ndarray
    A: np.ndarray
    B: np.ndarray
    F: np.ndarray
    delta: np.ndarray
    Cn: np.ndarray
    normal_force: float
    normal_endpoint: float
    normal_torque_jacobian: np.ndarray
    margins: np.ndarray
    G: np.ndarray
    branch_margins: np.ndarray
    branch_G: np.ndarray
    robust_branch_margins: np.ndarray
    current_m: np.ndarray
    work: np.ndarray
    work_G: np.ndarray
    reserves: np.ndarray
    reserve_G: np.ndarray
    endpoint: object
    branch: str
    endpoint_branch: str
    smooth_domain: bool
    metadata: dict

    def __getitem__(self, key):
        return getattr(self, key)


class Predictor:
    """C,H row order; uses fixed world fmean at a fixed body-local human point.

    Spatial friction truth is NEVER queried here. ``mu`` is supplied from the
    original estimator or a declared model coefficient; beta is held fixed.
    """

    def __init__(
        self,
        model,
        table,
        human_body="link4",
        human_local=(0.0, 0.045, 0.12),
        config=PredictionConfig(),
    ):
        if isinstance(config, dict):
            config = PredictionConfig(**config)
        config.validate()
        self.model = model
        self.table = table
        self.config = config
        self.robot = AnalyticRobot(model)
        self.human_body = (
            model.body(human_body).id
            if isinstance(human_body, str)
            else int(human_body)
        )
        self.human_local = np.asarray(human_local, float)
        if self.human_local.shape != (3,) or not np.isfinite(self.human_local).all():
            raise ValueError("finite registered material point")
        self.tip = int(table.tip)
        self.tool_body = int(table.body)
        self.tool_local = model.geom_pos[self.tip].copy()
        if not table.sphere_radius>0:raise ValueError('positive sphere radius')

    def _contact(self, e, beta, mu):
        p=e.point(self.tool_body,self.tool_local);J=p.jacobian;W=p.angular_jacobian
        dv=p.position-self.table.sphere_centre;rho=float(np.linalg.norm(dv));n=dv/rho
        P=np.eye(3)-np.outer(n,n);nq=P@J/rho;off=-self.table.radius*n
        Js=J+np.cross(W.T,off).T
        Jsq=np.empty_like(p.jacobian_q)
        for k in range(7):
            Jsq[k]=p.jacobian_q[k]+np.cross(p.angular_jacobian_q[k].T,off).T+np.cross(W.T,-self.table.radius*nq[:,k]).T
        slip=Js@e.v;slipq=np.einsum('kab,b->ak',Jsq,e.v)
        vt=P@slip;vtq=P@slipq
        for k in range(7):vtq[:,k]+=(-np.outer(nq[:,k],n)-np.outer(n,nq[:,k]))@slip
        vtv=P@Js;s=float(np.linalg.norm(vt))
        delta=float(self.table.sphere_radius+self.table.radius-rho)
        dx=np.r_[-n@J,np.zeros(7)];dd=-float(n@slip)
        ddq=-nq.T@slip-n@slipq;ddv=-n@Js
        phi=float(self.table.k*max(delta,0.)+self.table.c*dd+beta)
        rawx=np.r_[self.table.k*dx[:7]*(delta>0)+self.table.c*ddq,self.table.c*ddv]
        cap=self.config.normal_force_max_N
        branch='free' if delta<=0 else 'clipped_release' if phi<=0 else 'saturated' if phi>=cap else 'active'
        geo=dict(delta=delta,phi=phi,delta_x=dx,raw_x=rawx,branch=branch,point=p.position+off,slip_speed=s,normal=n,normal_q=nq)
        if branch in ('free','clipped_release'):
            return dict(force=np.zeros(3),force_q=np.zeros((3,7)),force_v=np.zeros((3,7)),Js=Js,Jsq=Jsq,Cn=np.zeros(14),N=0.,**geo)
        N=float(np.clip(phi,0,cap));Cn=rawx if branch=='active' else np.zeros(14)
        eps=float(self.table.speed_eps)
        if s<eps*1e-4:
            h=1/eps-s*s/(3*eps**3)+2*s**4/(15*eps**5);hs=-2/(3*eps**3)+8*s*s/(15*eps**5)
        else:
            th=np.tanh(s/eps);h=th/s;hs=((1-th*th)*s/eps-th)/s**3
        H=h*np.eye(3)+hs*np.outer(vt,vt);direction=n-mu*h*vt
        F=N*direction;fq=np.outer(direction,Cn[:7])+N*(nq-mu*H@vtq);fv=np.outer(direction,Cn[7:])-mu*N*H@vtv
        return dict(force=F,force_q=fq,force_v=fv,Js=Js,Jsq=Jsq,Cn=Cn,N=N,**geo)

    def dynamics(self, q, v, u, fmean, beta=0.0, mu=None):
        """F,full F_xi,F_u at one current state. Direct held torque, SI units."""
        mu = self.config.mu if mu is None else float(mu)
        if not np.isfinite(mu) or mu < 0 or not np.isfinite(beta):
            raise ValueError("finite fixed bias and nonnegative friction model")
        e = self.robot.evaluate_current(q, v)
        u = np.asarray(u, float)
        fmean = np.asarray(fmean, float)
        if (
            u.shape != (7,)
            or fmean.shape != (3,)
            or not np.isfinite(np.r_[u, fmean]).all()
        ):
            raise ValueError("finite torque and causal mean force")
        c = self._contact(e, beta, mu)
        hp = e.point(self.human_body, self.human_local)
        tau = c["Js"].T @ c["force"] + hp.jacobian.T @ fmean + e.passive - e.bias + u
        acc = np.linalg.solve(e.M, tau)
        tq = np.einsum("kai,a->ik", c["Jsq"], c["force"]) + c["Js"].T @ c["force_q"]
        tq += np.einsum("kai,a->ik", hp.jacobian_q, fmean)
        aq = np.linalg.solve(e.M, tq - e.bias_q - np.einsum("kij,j->ik", e.Mq, acc))
        av = np.linalg.solve(e.M, c["Js"].T @ c["force_v"] + e.passive_v - e.bias_v)
        A = np.zeros((14, 14))
        A[:7, 7:] = np.eye(7)
        A[7:, :7] = aq
        A[7:, 7:] = av
        B = np.r_[np.zeros((7, 7)), np.linalg.solve(e.M, np.eye(7))]
        return np.r_[v, acc], A, B, e, c

    def _work_reserve(self, e0, ep, u, fmean, S):
        D = np.asarray(self.config.D0)
        TB = self.config.TB
        rho = self.config.rho
        dq = ep.q - e0.q
        hp0 = e0.point(self.human_body, self.human_local)
        hp = ep.point(self.human_body, self.human_local)
        WC = float(u @ dq - (ep.Ug - e0.Ug))
        WH = -float(fmean @ (hp.position - hp0.position))
        work = np.array([WC, WH])
        wx = np.zeros((2, 14))
        wx[0, :7] = u - ep.g
        wx[1, :7] = -fmean @ hp.jacobian
        wu = np.zeros((2, 7))
        wu[0] = dq
        workG = wx @ S + wu
        b = u - ep.g + D * ep.v
        RC = float(TB / 8 * np.sum(b * b / D))
        RH = rho * ep.K
        rx = np.empty((2, 14))
        rx[0] = TB / 4 * (b / D) @ np.c_[-ep.gq, np.diag(D)]
        rx[1] = rho * np.r_[ep.Kq, ep.M @ ep.v]
        ru = np.zeros((2, 7))
        ru[0] = TB / 4 * b / D
        return work, workG, np.array([RC, RH]), rx @ S + ru

    def margins_at(self, local, delta_tau):
        """Nonlinear work/reserve evaluated on OWN fixed-affine Eq8 endpoint.

        Primarily for tests/offline comparison; no MuJoCo rollout is called.
        """
        x = local.xbar + local.S @ np.asarray(delta_tau, float)
        u = local.metadata["nominal"] + np.asarray(delta_tau, float)
        e0 = self.robot.evaluate(local.metadata["q0"], local.metadata["v0"])
        ep = self.robot.evaluate_endpoint(x[:7], x[7:])
        w, _, R, _ = self._work_reserve(e0, ep, u, local.metadata["fmean"], local.S)
        bal = local.metadata["balance"]
        caps = local.metadata["caps"]
        eps = np.asarray(self.config.epsilon)
        branches = np.c_[bal - w - eps - R, caps - R]
        return np.min(branches, axis=1), branches

    def build(
        self, q, v, nominal, fmean, b_C_lo, b_H_lo, previous_actual, beta=0.0, mu=None
    ):
        q = np.asarray(q, float)
        v = np.asarray(v, float)
        nominal = np.asarray(nominal, float)
        fmean = np.asarray(fmean, float)
        previous_actual = np.asarray(previous_actual, float)
        balance = np.array([b_C_lo, b_H_lo], float)
        if (
            previous_actual.shape != (7,)
            or not np.isfinite(np.r_[previous_actual, balance]).all()
        ):
            raise ValueError("finite settled books and actual previous torque")
        F, A, B, e0, contact = self.dynamics(q, v, nominal, fmean, beta, mu)
        # One solve/factorization for nominal increment and all seven torque sensitivities.
        result = np.linalg.solve(
            np.eye(14) - self.config.Ts * A, self.config.Ts * np.c_[F, B]
        )
        delta = result[:, 0]
        S = result[:, 1:]
        xbar = np.r_[q, v] + delta
        ep = self.robot.evaluate_endpoint(xbar[:7], xbar[7:])
        work, workG, R, RG = self._work_reserve(e0, ep, nominal, fmean, S)
        eps = np.asarray(self.config.epsilon)
        etas = np.asarray(self.config.eta_plus)
        caps = np.array([np.inf if x is None else x for x in self.config.caps])
        # Apply each account's cap once to the forecast balance at the 2 ms endpoint.
        branches = np.c_[balance - work - eps - R, caps - R]
        branchG = np.stack([-workG - RG, -RG], axis=1)
        active = np.argmin(branches, axis=1)
        margins = branches[np.arange(2), active]
        G = branchG[np.arange(2), active]
        D = np.asarray(self.config.D0)
        bc = previous_actual - e0.g + D * v
        RC0 = self.config.TB / 8 * np.sum(bc * bc / D)
        current = np.array([b_C_lo - RC0, b_H_lo - self.config.rho * e0.K])
        endcontact = self._contact(ep, beta, self.config.mu if mu is None else mu)
        smooth = contact["branch"] == endcontact["branch"]
        domain = dict(
            delta=contact["delta"],
            raw=contact["phi"],
            delta_x=contact["delta_x"],
            raw_x=contact["raw_x"],
            n=contact["normal"].copy(),
            sphere_centre=self.table.sphere_centre.copy(),
            sphere_radius=self.table.sphere_radius,
            radius=float(self.table.radius),
            tip=self.tip,
            k=float(self.table.k),
            c=float(self.table.c),
            beta=float(beta),
            cap=self.config.normal_force_max_N,
            nominal_endpoint=(endcontact["delta"], endcontact["phi"]),
        )
        metadata = dict(
            contact_domain=domain,
            nominal=nominal.copy(),
            q0=q.copy(),
            v0=v.copy(),
            fmean=fmean.copy(),
            balance=balance,
            caps=caps,
            cap_branch_names=("raw_from_initial", "final_cap"),
            prospective_credit_J=0.0,
            epsilon_C_H_J=eps,
            eta_plus_C_H_J=etas,
            assumptions="work/prediction allowances uncalibrated; no intersample bound or recursive feasibility claim",
            force_model_mu=self.config.mu if mu is None else float(mu),
            normal_bias_fixed=float(beta),
            one_factorization=True,
        )
        return LocalPrediction(
            xbar,
            S,
            A,
            B,
            F,
            delta,
            contact["Cn"],
            contact["N"],
            float(contact["N"] + contact["Cn"] @ delta),
            contact["Cn"] @ S,
            margins,
            G,
            branches,
            branchG,
            branches - etas[:, None],
            current,
            work,
            workG,
            R,
            RG,
            ep,
            contact["branch"],
            endcontact["branch"],
            bool(smooth),
            metadata,
        )
