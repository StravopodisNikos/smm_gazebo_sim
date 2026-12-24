#!/usr/bin/env python3

"""
k3d40_wrench_transform_node
---------------------------

This node converts raw K3D40-like force measurements into the external
wrench convention expected by the SMM robust impedance controller.

Input:
  /smm/k3d40_force_sensor_sim/raw_wrench
  geometry_msgs/msg/WrenchStamped

The input is treated as a K3D40 3-axis force measurement expressed in:

  force_sensor_meas_frame

Output:
  /smm_cartesian_controller/external_wrench
  geometry_msgs/msg/WrenchStamped

The output is:

  W_ext_tcp_world

where:
  - force is expressed in the spatial/world frame
  - torque is set to zero because the real K3D40-50N is a 3-axis force sensor,
    not a 6-axis force/torque sensor

Why this node uses robot_state_publisher TF
-------------------------------------------
We verified with smm_kinematics_tf_alignment_check_node that:

  custom screw-theory kinematics base -> tcp
  ==
  robot_state_publisher world -> tcp

and also:

  custom screw-theory kinematics base -> force_sensor_meas_frame
  ==
  robot_state_publisher world -> force_sensor_meas_frame

with zero numerical error in the current simulation model.

Therefore, for convenience and maintainability, this node uses the TF tree
published by robot_state_publisher to rotate the raw force vector from
force_sensor_meas_frame to world. This avoids duplicating the custom
kinematics inside the sensor-processing pipeline while remaining consistent
with the spatial frame used by the controller.

Important:
  This node is not a TF broadcaster.
  It only consumes existing TF transforms.
"""

from typing import List

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import WrenchStamped
from tf2_ros import Buffer, TransformListener, TransformException


def rotate_vector_by_quaternion(v: List[float], q) -> List[float]:
    """
    Rotate vector v by quaternion q.

    Here q is the rotation from source frame to target frame, obtained from:

      lookup_transform(target_frame, source_frame, time)

    Therefore, if:
      target_frame = world
      source_frame = force_sensor_meas_frame

    this rotates:
      F_sensor -> F_world
    """

    ux = q.x
    uy = q.y
    uz = q.z
    s = q.w

    dot_uv = ux * v[0] + uy * v[1] + uz * v[2]
    dot_uu = ux * ux + uy * uy + uz * uz

    cross_uv = [
        uy * v[2] - uz * v[1],
        uz * v[0] - ux * v[2],
        ux * v[1] - uy * v[0],
    ]

    return [
        2.0 * dot_uv * ux + (s * s - dot_uu) * v[0] + 2.0 * s * cross_uv[0],
        2.0 * dot_uv * uy + (s * s - dot_uu) * v[1] + 2.0 * s * cross_uv[1],
        2.0 * dot_uv * uz + (s * s - dot_uu) * v[2] + 2.0 * s * cross_uv[2],
    ]


def apply_deadband_and_limit(value: float, deadband: float, limit: float) -> float:
    if abs(value) < deadband:
        return 0.0

    if value > limit:
        return limit

    if value < -limit:
        return -limit

    return value


class K3D40WrenchTransformNode(Node):
    def __init__(self):
        super().__init__("k3d40_wrench_transform_node")

        self.declare_parameter(
            "input_topic",
            "/smm/k3d40_force_sensor_sim/raw_wrench",
        )

        self.declare_parameter(
            "output_topic",
            "/smm_cartesian_controller/external_wrench",
        )

        self.declare_parameter(
            "raw_to_sensor_matrix",
            [
                1.0, 0.0, 0.0,
                0.0, 1.0, 0.0,
                0.0, 0.0, 1.0,
            ],
        )

        self.declare_parameter("fixed_frame", "world")
        self.declare_parameter("sensor_frame", "force_sensor_meas_frame")

        # Sign convention:
        # The controller expects environment-on-robot force.
        # Depending on Gazebo measure_direction or real K3D40 wiring,
        # this may need to be +1 or -1.
        self.declare_parameter("force_sign", 1.0)

        # K3D40-50N nominal range is ±50 N per axis.
        self.declare_parameter("force_limit", 50.0)

        # Ignore very small forces after tare.
        self.declare_parameter("force_deadband", 0.05)

        # Initial tare/bias subtraction.
        # Start this node before applying external test force.
        self.declare_parameter("subtract_initial_bias", True)
        self.declare_parameter("bias_sample_count", 100)

        self.input_topic = (
            self.get_parameter("input_topic").get_parameter_value().string_value
        )
        self.output_topic = (
            self.get_parameter("output_topic").get_parameter_value().string_value
        )
        self.fixed_frame = (
            self.get_parameter("fixed_frame").get_parameter_value().string_value
        )
        self.sensor_frame = (
            self.get_parameter("sensor_frame").get_parameter_value().string_value
        )

        self.force_sign = (
            self.get_parameter("force_sign").get_parameter_value().double_value
        )

        raw_to_sensor_matrix_param = (
            self.get_parameter("raw_to_sensor_matrix")
            .get_parameter_value()
            .double_array_value
        )

        if len(raw_to_sensor_matrix_param) != 9:
            raise RuntimeError(
                "raw_to_sensor_matrix must contain exactly 9 values, row-major."
            )

        self.raw_to_sensor_matrix = [
            [
                float(raw_to_sensor_matrix_param[0]),
                float(raw_to_sensor_matrix_param[1]),
                float(raw_to_sensor_matrix_param[2]),
            ],
            [
                float(raw_to_sensor_matrix_param[3]),
                float(raw_to_sensor_matrix_param[4]),
                float(raw_to_sensor_matrix_param[5]),
            ],
            [
                float(raw_to_sensor_matrix_param[6]),
                float(raw_to_sensor_matrix_param[7]),
                float(raw_to_sensor_matrix_param[8]),
            ],
        ]

        self.force_limit = (
            self.get_parameter("force_limit").get_parameter_value().double_value
        )
        self.force_deadband = (
            self.get_parameter("force_deadband").get_parameter_value().double_value
        )

        self.subtract_initial_bias = (
            self.get_parameter("subtract_initial_bias")
            .get_parameter_value()
            .bool_value
        )
        self.bias_sample_count = (
            self.get_parameter("bias_sample_count")
            .get_parameter_value()
            .integer_value
        )

        if self.bias_sample_count < 1:
            self.bias_sample_count = 1

        if self.force_limit <= 0.0:
            self.force_limit = 50.0

        if self.force_deadband < 0.0:
            self.force_deadband = 0.0

        self.bias_sum = [0.0, 0.0, 0.0]
        self.bias = [0.0, 0.0, 0.0]
        self.bias_samples = 0
        self.bias_ready = not self.subtract_initial_bias

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.publisher = self.create_publisher(
            WrenchStamped,
            self.output_topic,
            10,
        )

        self.subscription = self.create_subscription(
            WrenchStamped,
            self.input_topic,
            self.raw_wrench_callback,
            10,
        )

        self.get_logger().info("K3D40 wrench transform node started.")
        self.get_logger().info(f"  input_topic:            {self.input_topic}")
        self.get_logger().info(f"  output_topic:           {self.output_topic}")
        self.get_logger().info(f"  sensor_frame:           {self.sensor_frame}")
        self.get_logger().info(f"  fixed_frame:            {self.fixed_frame}")
        self.get_logger().info(f"  force_sign:             {self.force_sign}")
        self.get_logger().info(f"  force_limit:            {self.force_limit}")
        self.get_logger().info(f"  force_deadband:         {self.force_deadband}")
        self.get_logger().info(f"  subtract_initial_bias:  {self.subtract_initial_bias}")
        self.get_logger().info(f"  bias_sample_count:      {self.bias_sample_count}")

        self.get_logger().info(
            "  raw_to_sensor_matrix: "
            f"{self.raw_to_sensor_matrix[0]} "
            f"{self.raw_to_sensor_matrix[1]} "
            f"{self.raw_to_sensor_matrix[2]}"
        )

    def raw_wrench_callback(self, msg: WrenchStamped):
        # The Gazebo message header may contain the Gazebo sensor entity name:
        #
        #   smm::force_sensor_meas_frame__massage_tool::k3d40_force_sensor_sim
        #
        # For controller consistency we intentionally do not use that as the
        # physical frame. The sensor block is configured so that the measured
        # force is expressed in the joint parent frame, which corresponds to:
        #
        #   force_sensor_meas_frame
        #
        # Therefore self.sensor_frame is the authoritative transform source.

        raw_force_sensor = [
            self.force_sign * float(msg.wrench.force.x),
            self.force_sign * float(msg.wrench.force.y),
            self.force_sign * float(msg.wrench.force.z),
        ]

        if self.subtract_initial_bias and not self.bias_ready:
            self.bias_sum[0] += raw_force_sensor[0]
            self.bias_sum[1] += raw_force_sensor[1]
            self.bias_sum[2] += raw_force_sensor[2]
            self.bias_samples += 1

            if self.bias_samples >= self.bias_sample_count:
                self.bias = [
                    self.bias_sum[0] / float(self.bias_samples),
                    self.bias_sum[1] / float(self.bias_samples),
                    self.bias_sum[2] / float(self.bias_samples),
                ]
                self.bias_ready = True

                self.get_logger().info(
                    "Initial K3D40 force bias acquired: "
                    f"[{self.bias[0]:.6f}, "
                    f"{self.bias[1]:.6f}, "
                    f"{self.bias[2]:.6f}] N"
                )

            return

        force_raw_unbiased = [
            raw_force_sensor[0] - self.bias[0],
            raw_force_sensor[1] - self.bias[1],
            raw_force_sensor[2] - self.bias[2],
        ]

        force_sensor = [
            self.raw_to_sensor_matrix[0][0] * force_raw_unbiased[0]
            + self.raw_to_sensor_matrix[0][1] * force_raw_unbiased[1]
            + self.raw_to_sensor_matrix[0][2] * force_raw_unbiased[2],

            self.raw_to_sensor_matrix[1][0] * force_raw_unbiased[0]
            + self.raw_to_sensor_matrix[1][1] * force_raw_unbiased[1]
            + self.raw_to_sensor_matrix[1][2] * force_raw_unbiased[2],

            self.raw_to_sensor_matrix[2][0] * force_raw_unbiased[0]
            + self.raw_to_sensor_matrix[2][1] * force_raw_unbiased[1]
            + self.raw_to_sensor_matrix[2][2] * force_raw_unbiased[2],
        ]

        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.fixed_frame,
                self.sensor_frame,
                rclpy.time.Time(),
            )
        except TransformException as ex:
            self.get_logger().warn(
                f"TF lookup failed {self.fixed_frame} <- {self.sensor_frame}: {ex}",
                throttle_duration_sec=1.0,
            )
            return

        force_world = rotate_vector_by_quaternion(
            force_sensor,
            tf_msg.transform.rotation,
        )

        force_world = [
            apply_deadband_and_limit(
                force_world[0],
                self.force_deadband,
                self.force_limit,
            ),
            apply_deadband_and_limit(
                force_world[1],
                self.force_deadband,
                self.force_limit,
            ),
            apply_deadband_and_limit(
                force_world[2],
                self.force_deadband,
                self.force_limit,
            ),
        ]

        output = WrenchStamped()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = self.fixed_frame

        output.wrench.force.x = force_world[0]
        output.wrench.force.y = force_world[1]
        output.wrench.force.z = force_world[2]

        # Real K3D40-50N is a 3-axis force sensor.
        # It does not provide measured external torque.
        output.wrench.torque.x = 0.0
        output.wrench.torque.y = 0.0
        output.wrench.torque.z = 0.0

        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)

    node = K3D40WrenchTransformNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()