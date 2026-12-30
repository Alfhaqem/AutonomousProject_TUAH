"""The dashboard must stop TUAH when the page goes silent, and refuse strange numbers."""
import os
import time

import pytest
import rclpy
from tuah_patrol.dashboard import Dashboard, limit


@pytest.fixture
def node(monkeypatch):
    params = os.path.join(os.path.dirname(__file__), '..', 'config', 'patrol.yaml')
    rclpy.init(args=['--ros-args', '--params-file', params], domain_id=94)
    node = Dashboard()
    node.sent = []
    monkeypatch.setattr(node.cmd_pub, 'publish', lambda m: node.sent.append((m.linear.x, m.angular.z)))
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_silent_page_stops_tuah(node):
    assert node.command({'do': 'drive', 'speed': 99, 'turn': 0}) == ''
    node.watch()
    assert node.sent == [(2.0, 0.0)]            # limited, and still driving
    node.drive_time = time.monotonic() - 1.0
    node.watch()
    assert node.sent[-1] == (0.0, 0.0) and not node.driving


def test_no_manual_driving_during_patrol(node, monkeypatch):
    monkeypatch.setattr(node, 'patrol_state', lambda: 'DRIVING')
    assert node.command({'do': 'drive', 'speed': 1, 'turn': 0})
    assert node.sent == []


def test_limit():
    assert limit(-5, 2.0) == -2.0
    with pytest.raises(ValueError):
        limit('nan', 2.0)
