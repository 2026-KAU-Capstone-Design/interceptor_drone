"""No flight outputs before start, after stop, on pause/reset or takeover."""
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock
import rclpy
from std_msgs.msg import Bool
from interceptor_control.sitl_yaw import SitlYawNode
from interceptor_control.intercept import FlightState


class GuardTests(unittest.TestCase):
    def setUp(self):
        os.environ['ROS_DOMAIN_ID']='81';os.environ['ROS_LOCALHOST_ONLY']='1'
        self.tmp=tempfile.TemporaryDirectory()
        # Explicit context domain keeps test endpoints away from the experiment.
        rclpy.init(domain_id=82,args=['--ros-args','-p','use_sim_time:=true',
            '-p','target_mode:=fixed_wing','-p','mission_start_source:=sitl',
            '-p','sitl_trial:=yaw','-p','enable_flight:=true',
            '-p',f'sitl_log_path:={self.tmp.name}/trace.jsonl'])
        self.node=SitlYawNode()
        self.node.offboard_pub=Mock();self.node.setpoint_pub=Mock();self.node.command_pub=Mock()

    def tearDown(self):
        self.node.trace.close();self.node.destroy_node();rclpy.shutdown();self.tmp.cleanup()

    def no_output(self):
        for pub in (self.node.offboard_pub,self.node.setpoint_pub,self.node.command_pub):
            pub.publish.assert_not_called()

    def test_enabled_selection_does_not_start_itself(self):
        self.node._tick();self.node._cb_mission_start(Bool(data=True));self.node._tick()
        self.no_output()

    def test_stop_before_start_is_latched(self):
        self.node._cb_mission_stop(Bool(data=True));self.node._cb_sitl_start(Bool(data=True));self.node._tick()
        self.no_output();self.assertEqual(self.node.phase,'RELEASED')

    def test_stop_after_abort_has_no_outputs(self):
        self.node._mission_active=True;self.node._stop_mission('takeover')
        self.node._cb_sitl_start(Bool(data=True));self.node._tick();self.no_output()

    def test_clock_pause_stops_even_without_ros_time_progress(self):
        self.node._mission_active=True;self.node.phase='YAW'
        self.node.last_progress_wall=time.monotonic()-2
        self.node._tick();self.no_output();self.assertEqual(self.node.phase,'RELEASED')

    def test_clock_reset_is_latched(self):
        self.node._mission_active=True;self.node.phase='YAW';self.node.last_sim_ns=100
        self.node._tick();self.no_output();self.assertEqual(self.node.phase,'RELEASED')

    def test_mode_takeover_does_not_request_land_or_offboard(self):
        self.node._mission_active=True;self.node.phase='YAW';self.node.state=FlightState.TRACK
        self.node._mission_input_error=Mock(return_value=None)
        self.node._start_position_resets=(0,0);self.node._offboard_seen=True
        self.node.vehicle_status.nav_state=3
        self.node._tick();self.no_output();self.assertEqual(self.node.phase,'RELEASED')

    def test_invalid_depth_or_delayed_target_requests_land_without_yaw(self):
        n=self.node;n._mission_active=True;n.phase='YAW';n.state=FlightState.TRACK
        n._mission_guard=Mock(return_value=True);n._target_ok=Mock(return_value=False)
        n.last_good_pair_wall=time.monotonic()-1
        n.takeoff_xy=[0.,0.];n.takeoff_z=0.;n.target_alt=-1.5;n.local_pos.z=-1.5
        n._request_land=Mock()
        n._tick()
        n._request_land.assert_called_once_with('target lost/invalid/delayed')
        self.assertEqual(n.yaw_rate_command,0.)
        self.no_output()


if __name__=='__main__':
    unittest.main()
