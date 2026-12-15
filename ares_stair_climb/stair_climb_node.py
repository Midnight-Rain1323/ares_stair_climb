"""ROS 2 node wrapping the stair-climbing state machine.

Subscribes to the existing BR sensor topics and publishes only the existing
control topics (``/ares/br/chassis/vel`` and ``/ares/br/joint{1..4}/cmd_pos``).
No new topics or services are created.

Only standard message types are used, so this personal package has no
dependency on ares_sim2027_mujoco.
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32MultiArray, Float64, UInt8MultiArray

from ares_stair_climb.fsm import (
    FsmParams,
    Observation,
    StairClimbFSM,
    ramp_towards,
)

BT08M_TOPIC = "/ares/br/bt08m/distance"
PHOTOGATE_TOPIC = "/ares/br/photogate"
IMU_TOPIC = "/ares/br/d435i/imu"
ODOM_TOPIC = "/ares/br/chassis/odom"
JOINT_STATES_TOPIC = "/ares/br/joint/states"
CHASSIS_VEL_TOPIC = "/ares/br/chassis/vel"

LEG_JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4")
LEG_CMD_TOPICS = tuple(f"/ares/br/{name}/cmd_pos" for name in LEG_JOINT_NAMES)

RATE_HZ = 50.0


def quat_to_euler(qx: float, qy: float, qz: float, qw: float):
    """Return (roll, pitch, yaw) ZYX Euler angles in radians."""
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx))))
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return roll, pitch, yaw


class StairClimbNode(Node):
    def __init__(self):
        super().__init__("ares_stair_climb")

        params = self._read_params()
        self.fsm = StairClimbFSM(params)

        self._leg_command = None  # currently published (ramped) leg targets

        # Latest sensor values (None until first message).
        self.bt08m = None
        self.photogate = None
        self.imu = None
        self.odom = None
        self.joint_positions = None

        self._create_subscriptions()
        self._create_publishers()
        self.timer = self.create_timer(1.0 / RATE_HZ, self._tick)

        self.get_logger().info(f"ares_stair_climb started; state = {self.fsm.state}")

    # ------------------------------------------------------------------ #
    # Parameters
    # ------------------------------------------------------------------ #
    def _read_params(self) -> FsmParams:
        p = FsmParams()
        mapping = {
            "entry_x": "entry_x",
            "entry_y": "entry_y",
            "lane_y": "lane_y",
            "entry_yaw": "entry_yaw",
            "approach_yaw": "approach_yaw",
            "waypoint_tol": "waypoint_tol",
            "yaw_tol": "yaw_tol",
            "entry_speed": "entry_speed",
            "rotate_speed": "rotate_speed",
            "bt08m_approach_threshold": "bt08m_approach_threshold",
            "climb_speed": "climb_speed",
            "step4_speed": "step4_speed",
            "final_margin": "final_margin",
            "lift_height": "lift_height",
            "step_height": "step_height",
            "leg_rate": "leg_rate",
            "leg_tol": "leg_tol",
            "max_tilt": "max_tilt",
            "move_timeout": "move_timeout",
        }
        for name, attr in mapping.items():
            default = getattr(p, attr)
            self.declare_parameter(name, default)
            setattr(p, attr, self.get_parameter(name).value)
        return p

    # ------------------------------------------------------------------ #
    # Topics
    # ------------------------------------------------------------------ #
    def _create_subscriptions(self):
        self.create_subscription(Float32MultiArray, BT08M_TOPIC, self._on_bt08m, 1)
        self.create_subscription(UInt8MultiArray, PHOTOGATE_TOPIC, self._on_photogate, 1)
        self.create_subscription(Imu, IMU_TOPIC, self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, ODOM_TOPIC, self._on_odom, 1)
        self.create_subscription(JointState, JOINT_STATES_TOPIC, self._on_joint_states, 1)

    def _create_publishers(self):
        # The ramp levelling mode makes the simulator listen to the gated
        # ``/ares/br/chassis/level_vel`` instead; allow switching the command
        # topic without editing code.
        topic = self.declare_parameter(
            "chassis_vel_topic", CHASSIS_VEL_TOPIC).value
        self.chassis_vel_pub = self.create_publisher(Float32MultiArray, topic, 1)
        self.leg_pubs = [
            self.create_publisher(Float64, leg_topic, 1)
            for leg_topic in LEG_CMD_TOPICS
        ]

    def _on_bt08m(self, msg):
        self.bt08m = list(msg.data)

    def _on_photogate(self, msg):
        self.photogate = list(msg.data)

    def _on_imu(self, msg):
        self.imu = msg

    def _on_odom(self, msg):
        self.odom = msg

    def _on_joint_states(self, msg):
        positions = [float("nan")] * 4
        for i, name in enumerate(LEG_JOINT_NAMES):
            try:
                idx = msg.name.index(name)
                positions[i] = msg.position[idx]
            except ValueError:
                continue
        self.joint_positions = positions

    # ------------------------------------------------------------------ #
    # Control loop
    # ------------------------------------------------------------------ #
    def _tick(self):
        if self.fsm.state != getattr(self, "_logged_state", None):
            self.get_logger().info(f"state -> {self.fsm.state}")
            self._logged_state = self.fsm.state

        obs = self._build_observation()
        cmd = self.fsm.update(obs)

        if cmd.chassis_vel is not None:
            self._publish_chassis_vel(cmd.chassis_vel)
        if cmd.leg_targets is not None:
            self._publish_legs(cmd.leg_targets)

        if cmd.done:
            self.get_logger().info(f"sequence finished in state {self.fsm.state}")
            self.timer.cancel()

        self._debug_log()

    def _debug_log(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - getattr(self, "_last_debug", 0.0) < 1.0:
            return
        self._last_debug = now

        bt_right = self.bt08m[6:8] if self.bt08m is not None else None
        legs = (
            [round(v, 3) for v in self.joint_positions]
            if self.joint_positions is not None else None
        )
        pose = None
        if self.odom is not None:
            p = self.odom.pose.pose.position
            q = self.odom.pose.pose.orientation
            roll, pitch, yaw = quat_to_euler(q.x, q.y, q.z, q.w)
            pose = (round(p.x, 3), round(p.y, 3),
                    round(roll, 3), round(pitch, 3), round(yaw, 3))
        self.get_logger().info(
            f"[{self.fsm.state}] bt08m_right={bt_right} "
            f"photogate={self.photogate} legs={legs} "
            f"pose={pose} (x,y,roll,pitch,yaw)"
        )

    def _build_observation(self) -> Observation:
        obs = Observation(
            bt08m=self.bt08m,
            photogate=self.photogate,
            leg_positions=self.joint_positions,
            time=self.get_clock().now().nanoseconds / 1e9,
        )
        if self.odom is not None:
            obs.x = self.odom.pose.pose.position.x
            obs.y = self.odom.pose.pose.position.y
            q = self.odom.pose.pose.orientation
            roll, pitch, yaw = quat_to_euler(q.x, q.y, q.z, q.w)
            obs.roll, obs.pitch, obs.yaw = roll, pitch, yaw
        return obs

    def _publish_chassis_vel(self, vel):
        msg = Float32MultiArray()
        msg.data = [float(v) for v in vel]
        self.chassis_vel_pub.publish(msg)

    def _publish_legs(self, targets):
        # Ramp the published command toward the FSM targets so the stiff
        # position servos never receive a step change. The first command
        # starts from the measured leg positions (no initial jump).
        if self._leg_command is None:
            self._leg_command = (
                list(self.joint_positions)
                if self.joint_positions is not None else list(targets)
            )
        self._leg_command = ramp_towards(
            self._leg_command, list(targets), self.fsm.p.leg_rate / RATE_HZ)
        for pub, value in zip(self.leg_pubs, self._leg_command):
            msg = Float64()
            msg.data = float(value)
            pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = StairClimbNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
