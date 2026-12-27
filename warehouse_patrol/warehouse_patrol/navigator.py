"""Nav2's Python helper, with a fix for a wait that can last forever."""

import time

from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy

REPLY_WITHIN = 2.0  # seconds


class Navigator(BasicNavigator):
    """
    Asks Nav2 again if it does not say whether it is ready.

    While everything is starting, a reply can get lost. BasicNavigator (Nav2 1.3.14)
    waits for it without a time limit, which left about 1 patrol in 18 stuck.
    """

    def _waitForNodeToActivate(self, node_name):  # noqa: N802, the name comes from Nav2
        client = self.create_client(GetState, f'{node_name}/get_state')
        while True:
            if client.wait_for_service(timeout_sec=1.0):
                reply = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, reply, timeout_sec=REPLY_WITHIN)
                if not reply.done():
                    self.get_logger().warning(f'No reply from {node_name}. Asking again.')
                    client.remove_pending_request(reply)
                elif reply.result().current_state.label == 'active':
                    return
            time.sleep(0.5)
