#!/usr/bin/env python3
"""Check the causal bracket used by the ROS experiment without a ROS master."""
from selection import TunnelSelector
from uwb3_experimental_node import ScreenedSelector, association_rejection


if __name__ == '__main__':
    event = dict(t=10.018, bracket_start_t=10., time_uncertainty_s=.011)
    assert not TunnelSelector._event_time_ok(None, event, 10.1)
    assert ScreenedSelector._event_time_ok(None, event, 10.1)
    assert not ScreenedSelector._event_time_ok(None, event, 10.)
    assert association_rejection(10.085, 10., 10.1, .011) is None
    assert association_rejection(10.05, 10., 10.1, .011) == 'NEAREST_ASSOCIATION'
    assert association_rejection(10.018, 10., 10.16, .011) == 'LIVO_INTERPOLATION_GAP'
    assert association_rejection(10.102, 10., 10.1, .011) == 'NO_CAUSAL_BRACKET'
    assert association_rejection(10.018, 10., 10.1, float('nan')) == 'NO_CAUSAL_BRACKET'
    print('PASS nearest-node budget, causal endpoint, uncertainty and LIVO gap')
