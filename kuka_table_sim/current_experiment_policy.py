"""Visible Stage12/13 acceptance-policy selection, independent of controller law.

Current experiments omit the positive Track force floor and supplemental WORLD
TCP-speed gate. Generic/legacy DemoConfig defaults remain unchanged. Historical
options must be chosen explicitly when launching the current entry points.
"""

CURRENT_TRACK_FORCE_FLOOR_N = None
CURRENT_TCP_SPEED_LIMIT_M_S = None
HISTORICAL_TRACK_FORCE_FLOOR_N = 6.
HISTORICAL_TCP_SPEED_LIMIT_M_S = .2


def add_policy_arguments(parser):
    parser.add_argument('--tcp-speed-policy',choices=('disabled','old-enabled'),default='disabled',
        help='WORLD TCP speed acceptance: disabled (current default) or old-enabled (0.2 m/s); telemetry remains')
    parser.add_argument('--keep-track-floor',action='store_true',
        help='explicit historical 6 N Track hard floor; current default has no positive floor')


def policy_config_values(args):
    if args.tcp_speed_policy not in ('disabled','old-enabled'):
        raise ValueError('explicit supported TCP acceptance policy required')
    return dict(tool_speed_m_s=(HISTORICAL_TCP_SPEED_LIMIT_M_S
        if args.tcp_speed_policy=='old-enabled' else CURRENT_TCP_SPEED_LIMIT_M_S),
        Track_force_low_N=(HISTORICAL_TRACK_FORCE_FLOOR_N
            if args.keep_track_floor else CURRENT_TRACK_FORCE_FLOOR_N))
