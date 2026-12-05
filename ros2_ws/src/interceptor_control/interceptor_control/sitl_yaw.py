#!/usr/bin/env python3
"""Explicit local SITL position-hold yaw trial. The RC controller stays separate.

WAITING -> PRESTREAM -> TAKEOFF -> HOVER -> YAW -> LAND_REQUEST
-> LAND_MONITOR -> COMPLETE. Hover-only skips YAW.
Target loss/invalid depth/age/explicit stop: hold yaw, request LAND once if
still owning healthy Offboard. Mode takeover/failsafe/stale PX4/clock reset:
stop outputs and latch RELEASED. Never reclaim Offboard after handover.
Timers and flight deadlines use monotonic time; camera age uses ROS sim time.
"""
import json
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import TrajectorySetpoint, VehicleLandDetected, VehicleStatus
from std_msgs.msg import Bool
from .intercept import InterceptNode, FlightState, NAN


class SitlYawNode(InterceptNode):
    _allow_sitl_start = True

    def __init__(self):
        super().__init__()
        self.trial = str(self.declare_parameter('sitl_trial', 'observe').value)
        if self.trial not in ('observe', 'hover', 'yaw'):
            raise ValueError('sitl_trial must be observe, hover or yaw')
        if (self.mission_start_source != 'sitl' or self.target_mode != 'fixed_wing'
                or self.control_mode != 'yaw_only' or not self.get_parameter('use_sim_time').value
                or os.getenv('ROS_DOMAIN_ID') != '81' or os.getenv('ROS_LOCALHOST_ONLY') != '1'):
            raise ValueError('SITL trial requires dedicated domain 81, localhost and simulated fixed-wing inputs')
        if self.trial == 'observe' and self.enable_flight:
            raise ValueError('observe trial cannot enable flight')
        self.height = self.takeoff_height_m
        self.hover_sec = float(self.declare_parameter('yaw_hover_sec', 3.0).value)
        self.yaw_sec = float(self.declare_parameter('yaw_trial_sec', 12.0).value)
        self.rate_limit = float(self.declare_parameter('yaw_rate_limit', .12).value)
        self.gain = float(self.declare_parameter('yaw_gain', 1.0).value)
        self.xy_limit = float(self.declare_parameter('yaw_xy_limit', .6).value)
        self.z_limit = float(self.declare_parameter('yaw_z_limit', .35).value)
        self.loss_grace = float(self.declare_parameter('yaw_loss_grace', .4).value)
        self.deadband = float(self.declare_parameter('yaw_deadband_px', 4.0).value)
        if not (0 < self.rate_limit <= .3 and 0 < self.hover_sec <= 15
                and 0 < self.yaw_sec <= 30 and .1 <= self.xy_limit <= 2
                and .1 <= self.z_limit <= 1 and 0 < self.loss_grace <= 1):
            raise ValueError('SITL trial limits out of range')
        self.phase = 'WAITING'
        self.end_reason = None
        self.yaw_goal = 0.0
        self.yaw_rate_command = 0.0
        self.phase_wall = time.monotonic()
        self.settled_wall = None
        self.last_good_pair_wall = None
        self.last_target_stamp_ns = None
        self.last_sim_ns = self.get_clock().now().nanoseconds
        self.last_progress_wall = time.monotonic()
        self.last_tick_sim_ns = self.last_sim_ns
        self.land_detected = None
        self.land_wall = None
        self.command_count = 0
        self.setpoint_count = 0
        self.offboard_count = 0
        self.last_log_wall = 0.0
        path = Path(str(self.declare_parameter('sitl_log_path', '/tmp/sitl_yaw.jsonl').value))
        path.parent.mkdir(parents=True, exist_ok=True)
        self.trace = path.open('a', buffering=1)
        self.trace.write(json.dumps({'event':'CONFIG','code':str(Path(__file__).resolve()), 'trial':self.trial,
                                    'parameters':{name:self.get_parameter(name).value for name in self._parameters}})+'\n')
        self.timer.cancel()
        self.switch_timer.cancel()
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.tick_timer = self.create_timer(.05, self._tick, clock=self.steady_clock)
        self.create_subscription(Bool, '/sitl/start', self._cb_sitl_start, 1)
        self.create_subscription(Bool, '/sitl/stop', self._cb_mission_stop, 1)
        self.create_subscription(VehicleLandDetected, '/fmu/out/vehicle_land_detected',
                                 self._cb_landed, qos_profile_sensor_data)
        self._event('READY', trial=self.trial, enable_flight=self.enable_flight)

    def _event(self, event, **values):
        row = {'event':event,'wall':time.monotonic(),'sim_ns':self.get_clock().now().nanoseconds,
               'phase':self.phase,**values}
        self.trace.write(json.dumps(row)+'\n')
        self.get_logger().info(json.dumps(row))

    def _phase(self, phase):
        self.phase = phase
        self.phase_wall = time.monotonic()
        self._event('PHASE')

    def _cb_landed(self, msg):
        self.land_detected = msg
        self.land_wall = time.monotonic()

    def _store_target_pair(self, kind, msg):
        super()._store_target_pair(kind, msg)
        if self.target_pair_valid and self.detected:
            # Only a completed pair updates the monotonic receipt watchdog.
            ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if ns not in self.target_pairs:
                self.last_good_pair_wall = time.monotonic()
                self.last_target_stamp_ns = ns

    def _cb_mission_start(self, msg):
        self.get_logger().warning('Use /sitl/start for the explicit SITL trial')

    def _cb_sitl_start(self, msg):
        if not msg.data:
            return
        if self.trial == 'observe' or not self.enable_flight or self.phase != 'WAITING':
            self._event('START_REJECTED', reason='trial disabled, already started or latched')
            return
        if self.count_publishers('/fmu/in/vehicle_command') != 1 or self.count_publishers('/fmu/in/trajectory_setpoint') != 1:
            self._event('START_REJECTED', reason='duplicate control publishers')
            return
        super()._cb_mission_start(msg)
        if self._mission_active:
            self.yaw_goal = self._mission_yaw
            self._phase('PRESTREAM')

    def _cb_mission_stop(self, msg):
        if not msg.data:
            return
        if self._mission_active:
            self._request_land('explicit stop')
        elif self.phase == 'WAITING':
            self._stop_mission('stop before start')

    def _stop_mission(self, reason):
        # Called by the inherited PX4 freshness/failsafe/mode/frame guard too.
        self._mission_active = False
        self._mission_stopped = True
        self.state = FlightState.DONE
        if not hasattr(self, 'phase'):
            return
        if reason == 'PX4 accepted requested LAND/RTL handover':
            self._phase('LAND_MONITOR')
        elif self.phase not in ('COMPLETE','RELEASED'):
            self.end_reason = self.end_reason or reason
            self._phase('RELEASED')
        self._event('OUTPUTS_STOPPED', reason=reason)

    def _request_land(self, reason):
        if self.phase in ('LAND_REQUEST','LAND_MONITOR','COMPLETE','RELEASED'):
            return
        self.end_reason = reason
        self.yaw_rate_command = 0.0
        if not self._mission_guard():
            return
        if self.vehicle_status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self._stop_mission(reason+' before arm')
            return
        if self.vehicle_status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self._stop_mission(reason+' without Offboard ownership')
            return
        self.state = FlightState.LANDING
        self._phase('LAND_REQUEST')
        self.land()
        self.command_count += 1
        self._event('LAND_REQUESTED', reason=reason)

    def _hold(self):
        if not self._mission_guard():
            return
        self._publish_offboard_mode(position=True)
        self.offboard_count += 1
        msg=TrajectorySetpoint()
        msg.timestamp=self._now_us()
        msg.position=[*map(float,self.takeoff_xy),float(self.target_alt)]
        msg.velocity=[NAN,NAN,NAN]
        msg.acceleration=[NAN,NAN,NAN]
        msg.yaw=float(self.yaw_goal)
        msg.yawspeed=NAN
        self.setpoint_pub.publish(msg)
        self.setpoint_count += 1

    def _target_ok(self):
        return (self._has_valid_detection() and self.last_good_pair_wall is not None
                and time.monotonic()-self.last_good_pair_wall < .3)

    def _telemetry(self):
        now=time.monotonic()
        if now-self.last_log_wall < .1:
            return
        self.last_log_wall=now
        pos=self.local_pos
        home=self.takeoff_xy if self.takeoff_z is not None else [float(pos.x),float(pos.y)]
        alt=float(self.takeoff_z-pos.z) if self.takeoff_z is not None else None
        row={'event':'SAMPLE','wall':now,'sim_ns':self.get_clock().now().nanoseconds,
             'phase':self.phase,'reason':self.end_reason,'armed':self.vehicle_status.arming_state,
             'nav':self.vehicle_status.nav_state,'preflight':self.vehicle_status.pre_flight_checks_pass,
             'failsafe':self.vehicle_status.failsafe,'x':float(pos.x),'y':float(pos.y),'z':float(pos.z),
             'px4_input_error':self._mission_input_error(),
             'altitude':alt,'target_altitude':self.height,'xy_error':math.hypot(pos.x-home[0],pos.y-home[1]),
             'yaw_actual':float(pos.heading),'yaw_goal':self.yaw_goal,'yaw_rate_command':self.yaw_rate_command,
             'dx':float(self.bbox_dx),'dy':float(self.bbox_dy),'target_valid':self._target_ok(),
             'distance':float(self.distance_m),'pair_wall_age':now-self.last_good_pair_wall if self.last_good_pair_wall else None,
             'pair_ros_age_ms':(self.get_clock().now().nanoseconds-self.last_target_stamp_ns)/1e6 if self.last_target_stamp_ns else None,
             'outputs':[self.command_count,self.setpoint_count,self.offboard_count],
             'landed':bool(self.land_detected.landed) if self.land_detected else None}
        self.trace.write(json.dumps(row)+'\n')

    def _tick(self):
        now=time.monotonic()
        sim=self.get_clock().now().nanoseconds
        if sim != self.last_sim_ns:
            if sim < self.last_sim_ns and self._mission_active:
                self._stop_mission('simulation clock reset')
            self.last_sim_ns=sim
            self.last_progress_wall=now
        dt=max(0.,min(.1,(sim-self.last_tick_sim_ns)/1e9))
        self.last_tick_sim_ns=sim
        self._telemetry()
        if self.phase in ('LAND_MONITOR','RELEASED'):
            landed=(self.land_detected is not None and self.land_detected.landed
                    and self.land_wall is not None and now-self.land_wall<1.5)
            disarmed=self.vehicle_status.arming_state==VehicleStatus.ARMING_STATE_DISARMED
            if landed and disarmed and self._armed_seen:
                self._phase('COMPLETE')
                self._event('LANDED_DISARMED', reason=self.end_reason)
            elif self.phase=='LAND_MONITOR' and now-self.phase_wall>30:
                self._phase('RELEASED')
                self._event('LANDING_UNCONFIRMED', reason='30s monitoring timeout')
            return
        if not self._mission_active or self.phase=='COMPLETE':
            return
        if now-self.last_progress_wall>1.0:
            self._stop_mission('simulation clock paused')
            return
        if not self._mission_guard():
            return
        elapsed=now-self.phase_wall
        if self.phase=='PRESTREAM':
            self._hold()
            if elapsed>=3.0:
                if not self.vehicle_status.pre_flight_checks_pass:
                    self._stop_mission('preflight changed before arm')
                    return
                self.state=FlightState.ARMING
                self._arm_request_wall=now
                self.engage_offboard();self.arm()
                self.command_count+=2
                self.state=FlightState.TAKEOFF
                self._phase('TAKEOFF')
        elif self.phase=='TAKEOFF':
            self._hold()
            confirmed=(self.vehicle_status.arming_state==VehicleStatus.ARMING_STATE_ARMED
                       and self.vehicle_status.nav_state==VehicleStatus.NAVIGATION_STATE_OFFBOARD)
            settled=confirmed and abs(self.local_pos.z-self.target_alt)<.15 and abs(self.local_pos.vz)<.2
            if settled:
                if self.settled_wall is None:
                    self.settled_wall=now
                elif now-self.settled_wall>=1.0:
                    self._event('TAKEOFF_CONFIRMED')
                    self._phase('HOVER')
            else:
                self.settled_wall=None
            if elapsed>15:
                self._request_land('takeoff timeout')
        elif self.phase in ('HOVER','YAW'):
            xy=math.hypot(self.local_pos.x-self.takeoff_xy[0],self.local_pos.y-self.takeoff_xy[1])
            if xy>self.xy_limit or abs(self.local_pos.z-self.target_alt)>self.z_limit:
                self._request_land('position/altitude envelope')
                return
            if self.phase=='HOVER':
                self._hold()
                if elapsed>=self.hover_sec:
                    if self.trial=='hover':
                        self._request_land('hover complete')
                    elif not self._target_ok():
                        self._request_land('target invalid at yaw start')
                    else:
                        self._phase('YAW')
            else:
                if not self._target_ok():
                    self.yaw_rate_command=0.
                    if self.last_good_pair_wall is None or now-self.last_good_pair_wall>self.loss_grace:
                        self._request_land('target lost/invalid/delayed')
                        return
                else:
                    # Image right => positive NED yaw (clockwise in Gazebo ENU).
                    angle=math.atan2(self.bbox_dx,1397.223587)
                    self.yaw_rate_command=0. if abs(self.bbox_dx)<self.deadband else max(-self.rate_limit,min(self.rate_limit,self.gain*angle))
                    self.yaw_goal=math.remainder(self.yaw_goal+self.yaw_rate_command*dt,2*math.pi)
                self._hold()
                if elapsed>=self.yaw_sec:
                    self._request_land('yaw duration complete')
        elif self.phase=='LAND_REQUEST':
            self._hold()
            if elapsed>2.0:
                self._stop_mission('LAND confirmation timeout; no retry')


def main(args=None):
    rclpy.init(args=args)
    node=SitlYawNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        node._stop_mission('process stopping; outputs stopped')
    finally:
        node.trace.close()
        node.destroy_node()
        rclpy.try_shutdown()
