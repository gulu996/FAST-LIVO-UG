#!/usr/bin/env python3
"""Exercise both TUM streams without starting ROS or opening sensors."""
from datetime import datetime
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
from unittest.mock import patch

from nav_msgs.msg import Odometry
import numpy as np
import rospy

from uwb3_experimental_node import Experiment, audit_path


def main():
    config = json.loads(Path(__file__).with_name('uwb3_corridor_experiment.json').read_text())
    with tempfile.TemporaryDirectory() as directory:
        with patch.object(Path, 'home', return_value=Path(directory)):
            log = audit_path('')
        assert log.parent.parent == Path(directory) / 'data'
        datetime.strptime(log.parent.name, '%Y-%m-%d-%H%M%S')
        params = {'~graph_binary': 'unused', '~audit_csv': str(log)}
        graph = SimpleNamespace(append=lambda *_: dict(correction=.25, added_total=0, decision='NO_PROPOSAL'))
        sink = SimpleNamespace(publish=lambda *_: None)
        with patch.multiple(rospy, get_param=params.__getitem__, Publisher=lambda *_a, **_kw: sink,
                            Subscriber=lambda *_a, **_kw: None), patch('uwb3_experimental_node.GraphPipe', return_value=graph):
            experiment = Experiment(config)
        with experiment.output_files:
            msg = Odometry()
            msg.header.stamp = rospy.Time(1234567890, 7)
            msg.header.frame_id, msg.child_frame_id = 'odom', 'body'
            msg.pose.pose.position.z = 1.
            msg.pose.pose.orientation.w = 1.
            experiment.accept_input(0., 'odom', msg)
            experiment.finalize(experiment.nodes.popleft())
            raw = log.with_name('livo_raw_online.tum').read_text().split()
            fused = log.with_name('tunnel_1d_experiment_online.tum').read_text().split()
            assert len(raw) == len(fused) == 8
            assert raw[0] == fused[0] == '1234567890.000000007'
            assert raw[3:] == fused[3:] == ['1', '0', '0', '0', '1']
            assert np.allclose(np.array(fused[1:3], dtype=float), .25 * experiment.axis[:2])
            assert ',position,' in log.read_text()
    print('PASS timestamped run directory, audit CSV and two live TUM streams')


if __name__ == '__main__':
    main()
