from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip('rclpy', reason='needs ROS')

from rclpy.task import Future  # noqa: E402
from warehouse_patrol import navigator as module  # noqa: E402


class ForgetfulNav2:
    """Stands in for Nav2, and never answers the first time it is asked."""

    def __init__(self):
        self.asked = 0

    def wait_for_service(self, timeout_sec):
        return True

    def call_async(self, request):
        self.asked += 1
        reply = Future()
        if self.asked > 1:
            reply.set_result(SimpleNamespace(current_state=SimpleNamespace(label='active')))
        return reply

    def remove_pending_request(self, reply):
        pass


def test_a_lost_reply_does_not_stop_the_patrol_from_starting(monkeypatch):
    monkeypatch.setattr(module, 'REPLY_WITHIN', 0.2)
    rclpy.init()
    try:
        navigator = module.Navigator('test')
        nav2 = ForgetfulNav2()
        monkeypatch.setattr(navigator, 'create_client', lambda *_: nav2)
        navigator._waitForNodeToActivate('amcl')
        assert nav2.asked == 2
    finally:
        rclpy.shutdown()
