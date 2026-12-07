"""The ordinary controller still requires RC and cannot select the SITL gate."""
import unittest
from unittest.mock import Mock
import rclpy
from std_msgs.msg import Bool
from interceptor_control.intercept import InterceptNode


class RcGateTests(unittest.TestCase):
    def test_rc_default_rejects_start_without_switch(self):
        rclpy.init(domain_id=82,args=['--ros-args','-p','enable_flight:=true'])
        node=InterceptNode()
        try:
            node.command_pub=Mock();node.setpoint_pub=Mock();node.offboard_pub=Mock()
            self.assertEqual(node.mission_start_source,'rc')
            node._cb_mission_start(Bool(data=True));node._control_loop()
            self.assertFalse(node._mission_active)
            node.command_pub.publish.assert_not_called()
            node.setpoint_pub.publish.assert_not_called()
            node.offboard_pub.publish.assert_not_called()
        finally:
            node.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    unittest.main()
