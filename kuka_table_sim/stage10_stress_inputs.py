"""Declared deterministic direct-force axes, separate from spring-hand demos."""
from dataclasses import dataclass,field
import math

import numpy as np

from .stage5_wrench import DirectSmoothWrench,direct_power_rate


SITES=dict(tool_tcp=('sphere_tool',(0.,0.,.137)),
    forearm=('link5',(0.,.04,.12)),intermediate=('link3',(0.,.045,.2155)),
    proximal=('link2',(0.,.025,.10)))
WORLD_DIRECTIONS=dict(plusX=(1.,0.,0.),minusX=(-1.,0.,0.),plusY=(0.,1.,0.),
    minusY=(0.,-1.,0.),plusZ=(0.,0.,1.),minusZ=(0.,0.,-1.))


@dataclass(frozen=True)
class StressCase:
    case_id: str
    site: str='forearm'
    direction_name: str='plusY'
    direction: tuple=(0.,1.,0.)
    magnitude_N: float=.2
    phase_index: int=0
    frame: str='world'
    ramp_s: float=.05
    hold_s: float=.10
    onset_delay_s: float=.02
    track_s: float=.24
    predictor_scale: float=1.05
    force_calibration: float=1.
    budget_variant: str='nominal'
    fault: str|None=None
    packet_latency_s: float|None=None
    slow_period_s: float=.01
    extras: dict=field(default_factory=dict)
    expected: str='finite case only; explicit unsupported halt allowed, no uniform envelope'

    def __post_init__(self):
        if self.site not in SITES:raise ValueError('declared known material-point site required')
        if not self.case_id or not all(math.isfinite(float(x)) for x in (self.magnitude_N,
            self.ramp_s,self.hold_s,self.onset_delay_s,self.track_s,self.predictor_scale,self.force_calibration,self.slow_period_s)):
            raise ValueError('identified finite deterministic case required')
        if min(self.magnitude_N,self.hold_s,self.onset_delay_s)<0 or min(self.ramp_s,self.track_s,self.predictor_scale,self.force_calibration,self.slow_period_s)<=0:
            raise ValueError('positive periods/calibration and nonnegative force/hold/onset required')
        d=np.asarray(self.direction,float)
        if d.shape!=(3,) or not np.isfinite(d).all() or np.linalg.norm(d)<=0:
            raise ValueError('finite nonzero direction required')
        if self.frame not in ('world','body'):raise ValueError('declared world/body direction required')

    @property
    def body(self):return SITES[self.site][0]
    @property
    def local_m(self):return SITES[self.site][1]
    @property
    def direction_world(self):
        """Compatibility field; metadata frame must be honored for body inputs."""
        return self.direction
    @property
    def phase_offset_s(self):return 0.

    def wrench(self,start_s):
        return DirectSmoothWrench(self.body,self.local_m,self.direction,self.magnitude_N,
            float(start_s)+self.onset_delay_s,self.ramp_s,self.hold_s,self.frame)


def force_grid():
    """Sparse declared grid; same-world cross-site comparisons are included."""
    cases=[];seen=set()
    def add(case):
        key=(case.phase_index,case.site,case.direction,case.magnitude_N,case.frame,case.budget_variant)
        if key not in seen:cases.append(case);seen.add(key)
    for F in (0.,.2,2.,5.,8.,12.,16.,32.):
        add(StressCase(f'magnitude_forearm_plusY_{F:g}N',magnitude_N=F))
    for name,direction in WORLD_DIRECTIONS.items():
        for F in (2.,8.):
            add(StressCase(f'direction_forearm_{name}_{F:g}N',direction_name=name,direction=direction,magnitude_N=F))
    for site in SITES:
        for name in ('plusY','minusY','plusX'):
            for F in (2.,8.):
                add(StressCase(f'location_{site}_{name}_{F:g}N',site=site,direction_name=name,
                    direction=WORLD_DIRECTIONS[name],magnitude_N=F))
    for site in SITES:
        for F in (2.,8.):
            add(StressCase(f'phase1_{site}_plusY_{F:g}N',site=site,magnitude_N=F,phase_index=1))
    for F in (100.,500.):
        add(StressCase(f'physical_overload_tool_minusZ_{F:g}N',site='tool_tcp',direction_name='minusZ',
            direction=WORLD_DIRECTIONS['minusZ'],magnitude_N=F))
    return cases
