"""Current modeled human-branch activity for sampled soft shaping only.

Inactivity is a property of a known input program at the current sampled time,
never a consequence of zero force or zero power.  Window endpoints remain
active transitions, even when their smooth window value is exactly zero.
Unknown callback types are retained conservatively.  Physical human work and
future contact transitions still belong to the independent native replay.
"""
import math

from .spring_hand import SmoothHandAnchor


def human_branch_status(hand, t, sample=None):
    """Describe whether the existing model definitely disables the human row.

    Only supported structured model contracts may establish inactivity.  A
    custom callback's ``contact_active`` value is not independently trusted:
    without a supported current-time model, its row stays enabled.  This also
    avoids treating a stale external activity bit as fresh modeled clearance.
    """
    t=float(t)
    if not math.isfinite(t):
        raise ValueError('finite current sample time required for human branch')
    if hand is None:
        active=False;source='no human model'
    elif type(hand) is SmoothHandAnchor:
        # SmoothHandAnchor.window labels its zero-valued endpoints inactive,
        # but the contact/activity contract includes both transition endpoints.
        active=hand.start<=t<=hand.end
        source='known SmoothHandAnchor current inclusive window'
    else:
        # Lazy imports avoid the direct adapter's dependency on FastReplay.
        from .demo_hands import CompositeHand
        if type(hand) is CompositeHand:
            active=bool(hand.contact_active(t))
            source='known CompositeHand current inclusive windows'
        else:
            from .stage5_wrench import DirectSmoothWrench
            if type(hand) is DirectSmoothWrench:
                active=bool(hand.contact_active(t))
                source='known DirectSmoothWrench current inclusive window'
            else:
                active=True
                source='unrecognized activity model; retain row conservatively'
    return dict(sample_time_s=t,model=None if hand is None else type(hand).__name__,
        contact_active=bool(active),definitely_inactive=not bool(active),
        source=source,sample_branch=getattr(sample,'branch',None),
        sample_activity=None if sample is None else float(sample.activity),
        activity_from_force_or_power=False)
