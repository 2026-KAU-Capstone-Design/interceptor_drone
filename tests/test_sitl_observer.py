"""1920-wide stamped inputs and disabled flight must coexist."""
import unittest
from unittest.mock import Mock
import rclpy
from interceptor_control.intercept import InterceptNode
from interceptor_interfaces.msg import TargetDetection, TargetDistance


class ObserverTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=['--ros-args','-p','target_mode:=fixed_wing',
                         '-p','fixed_image_width:=1920','-p','fixed_image_height:=1080'])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_full_width_pair_accepted_without_flight_outputs(self):
        node=InterceptNode()
        try:
            detection=TargetDetection()
            detection.header.stamp=node.get_clock().now().to_msg()
            detection.header.frame_id='test_rgb'
            detection.detected=True;detection.class_id=1
            detection.x1=1500.;detection.x2=1750.;detection.y1=400.;detection.y2=600.
            distance=TargetDistance();distance.header=detection.header
            distance.valid=True;distance.distance_m=8.;distance.sync_diff_ms=0.
            node._cb_target_detection(detection);node._cb_target_distance(distance)
            self.assertTrue(node.target_pair_valid)
            self.assertEqual(node.image_w,1920.)
            self.assertFalse(node.enable_flight)
            node.offboard_pub=Mock();node.command_pub=Mock();node.setpoint_pub=Mock()
            node._control_loop()
            node.offboard_pub.publish.assert_not_called()
            node.command_pub.publish.assert_not_called()
            node.setpoint_pub.publish.assert_not_called()
        finally:
            node.destroy_node()


if __name__=='__main__':
    unittest.main()
