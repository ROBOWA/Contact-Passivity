"""Immutable, serializable known human-input programs for finite demo replay.

Only QuinticAnchor and the calibration LinearAnchor are admitted. Episodes
share one material point and have disjoint interiors, so the exact existing
smooth-branch power derivative uses one unambiguous anchor at every time.
Contact activity is independent of force/power, including ramp start points.
"""
from dataclasses import dataclass
import hashlib
import json
import math

import numpy as np

from .spring_hand import (
    AnchorState,HandSample,QuinticAnchor,SmoothHandAnchor,_matrix,_vector,
)


def _readonly(value):
    a=np.asarray(value,dtype='<f8')
    # Immutable bytes backing prevents callers from enabling writeability.
    return np.frombuffer(a.tobytes(order='C'),dtype='<f8').reshape(a.shape)


def _state(position,velocity,acceleration):
    state=AnchorState(position,velocity,acceleration)
    for name in ('position','velocity','acceleration'):
        object.__setattr__(state,name,_readonly(getattr(state,name)))
    return state


def _keys(record,expected):
    if not isinstance(record,dict) or set(record)!=set(expected):
        raise ValueError('unexpected structured hand record fields')


@dataclass(frozen=True,eq=False)
class FrozenAnchor:
    kind: str
    initial: np.ndarray
    endpoint: np.ndarray  # final position (quintic) or constant velocity (linear)
    start: float
    duration: float

    def __post_init__(self):
        if self.kind not in ('quintic','linear'):
            raise ValueError('unsupported anchor kind')
        if not all(math.isfinite(x) for x in (self.start,self.duration)) or self.duration<=0:
            raise ValueError('finite positive anchor duration required')
        object.__setattr__(self,'initial',_readonly(_vector(self.initial,'anchor initial')))
        object.__setattr__(self,'endpoint',_readonly(_vector(self.endpoint,'anchor endpoint')))
        object.__setattr__(self,'start',float(self.start))
        object.__setattr__(self,'duration',float(self.duration))

    @classmethod
    def from_anchor(cls,anchor):
        from .demo_hand_calibration import LinearAnchor
        if type(anchor) is QuinticAnchor:
            return cls('quintic',anchor.initial,anchor.final,anchor.start,anchor.duration)
        if type(anchor) is LinearAnchor:
            return cls('linear',anchor.initial,anchor.velocity,anchor.start,anchor.duration)
        if type(anchor) is cls:return anchor
        raise TypeError('only exact QuinticAnchor/LinearAnchor inputs are supported')

    @property
    def final(self):
        return _readonly(self.endpoint if self.kind=='quintic' else self.initial+self.duration*self.endpoint)

    @property
    def velocity(self):
        if self.kind!='linear':raise AttributeError('quintic anchor has time-varying velocity')
        return self.endpoint

    def __call__(self,t):
        if not math.isfinite(t):raise ValueError('finite simulated time required')
        if self.kind=='linear':
            return _state(self.initial+(float(t)-self.start)*self.endpoint,self.endpoint,np.zeros(3))
        x=float(np.clip((t-self.start)/self.duration,0.,1.));delta=self.endpoint-self.initial
        s=x**3*(10-15*x+6*x*x);ds=30*x*x*(1-x)**2/self.duration
        dds=(60*x-180*x*x+120*x**3)/self.duration**2
        return _state(self.initial+s*delta,ds*delta,dds*delta)

    def to_dict(self):
        return dict(kind=self.kind,initial=self.initial.tolist(),endpoint=self.endpoint.tolist(),
                    start=self.start,duration=self.duration)

    @classmethod
    def from_dict(cls,record):
        _keys(record,('kind','initial','endpoint','start','duration'))
        return cls(**record)

    def __deepcopy__(self,memo):return self


@dataclass(frozen=True,eq=False)
class FrozenEpisode:
    anchor_fn: FrozenAnchor
    K0: np.ndarray
    D0: np.ndarray
    start: float
    ramp: float
    hold: float
    body: str
    local: np.ndarray

    def __post_init__(self):
        if type(self.anchor_fn) is not FrozenAnchor:
            raise TypeError('structured frozen anchor required')
        if not all(math.isfinite(x) for x in (self.start,self.ramp,self.hold)) or self.ramp<=0 or self.hold<0:
            raise ValueError('finite window with positive ramp required')
        if not isinstance(self.body,str) or not self.body:raise ValueError('named known body required')
        for name in ('K0','D0'):object.__setattr__(self,name,_readonly(_matrix(getattr(self,name),name)))
        object.__setattr__(self,'local',_readonly(_vector(self.local,'known local point')))
        for name in ('start','ramp','hold'):object.__setattr__(self,name,float(getattr(self,name)))

    @classmethod
    def from_hand(cls,hand):
        if type(hand) is cls:return hand
        if type(hand) is not SmoothHandAnchor:raise TypeError('exact supported hand episode required')
        return cls(FrozenAnchor.from_anchor(hand.anchor_fn),hand.K0,hand.D0,
                   hand.start,hand.ramp,hand.hold,hand.body,hand.local)

    @property
    def end(self):return self.start+2*self.ramp+self.hold

    def window(self,t):
        # Reuse the accepted window formula without constructing a callback.
        return SmoothHandAnchor.window(self,t)

    def to_dict(self):
        return dict(anchor=self.anchor_fn.to_dict(),K=self.K0.tolist(),D=self.D0.tolist(),
            start=self.start,ramp=self.ramp,hold=self.hold,body=self.body,local=self.local.tolist())

    @classmethod
    def from_dict(cls,record):
        _keys(record,('anchor','K','D','start','ramp','hold','body','local'))
        return cls(FrozenAnchor.from_dict(record['anchor']),record['K'],record['D'],
            record['start'],record['ramp'],record['hold'],record['body'],record['local'])

    def __deepcopy__(self,memo):return self


@dataclass(frozen=True,eq=False)
class CompositeHand:
    episodes: tuple
    body: str | None = None
    local: np.ndarray | None = None

    def __post_init__(self):
        episodes=tuple(sorted((FrozenEpisode.from_hand(e) for e in self.episodes),key=lambda e:e.start))
        body=self.body if self.body is not None else (episodes[0].body if episodes else 'link5')
        local=_vector(self.local if self.local is not None else
                      (episodes[0].local if episodes else (0.,.04,.12)),'program local point')
        if not isinstance(body,str) or not body:raise ValueError('named known body required')
        for e in episodes:
            if e.body!=body or not np.array_equal(e.local,local):
                raise ValueError('all episodes must use the same body/material point')
        for a,b in zip(episodes,episodes[1:]):
            if b.start<a.end:raise ValueError('overlapping hand windows are unsupported')
        object.__setattr__(self,'episodes',episodes)
        object.__setattr__(self,'body',body)
        object.__setattr__(self,'local',_readonly(local))

    def contact_active(self,t):
        if not math.isfinite(t):raise ValueError('finite simulated time required')
        return any(e.start<=t<=e.end for e in self.episodes)

    def sample(self,t,point,velocity):
        if not math.isfinite(t):raise ValueError('finite simulated time required')
        p=_readonly(_vector(point,'point'));v=_readonly(_vector(velocity,'velocity'))
        episode=next((e for e in self.episodes if e.start<=t<=e.end),None)
        if episode is None:
            z=_readonly(np.zeros((3,3)));f=_readonly(np.zeros(3))
            return HandSample(float(t),p,v,_state(p,np.zeros(3),np.zeros(3)),z,z,z,z,f,0.,0.,'inactive')
        activity,rate,branch=episode.window(t);anchor=episode.anchor_fn(t)
        K=activity*episode.K0;D=activity*episode.D0
        force=K@(anchor.position-p)+D@(anchor.velocity-v) if activity else np.zeros(3)
        return HandSample(float(t),p,v,anchor,_readonly(K),_readonly(D),
            _readonly(rate*episode.K0),_readonly(rate*episode.D0),_readonly(force),activity,rate,branch)

    def __call__(self,t,point,velocity):
        # Disjoint windows make this identical to the sum of episode forces.
        return self.sample(t,point,velocity).force

    def with_episode(self,episode):
        """Create a distinct immutable input revision; never mutate a rollout."""
        return CompositeHand(self.episodes+(episode,),self.body,self.local)

    def to_dict(self):
        return dict(schema='known-hand-program-v1',body=self.body,local=self.local.tolist(),
                    episodes=[e.to_dict() for e in self.episodes])

    @classmethod
    def from_dict(cls,record):
        _keys(record,('schema','body','local','episodes'))
        if record['schema']!='known-hand-program-v1':raise ValueError('unsupported hand program schema')
        if not isinstance(record['episodes'],list):raise ValueError('structured episode list required')
        return cls(tuple(FrozenEpisode.from_dict(e) for e in record['episodes']),record['body'],record['local'])

    def fingerprint(self):
        encoded=json.dumps(self.to_dict(),sort_keys=True,separators=(',',':'),allow_nan=False).encode()
        return hashlib.sha256(encoded).hexdigest()

    def __deepcopy__(self,memo):return self
