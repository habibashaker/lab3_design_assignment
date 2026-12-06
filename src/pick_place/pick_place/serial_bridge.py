
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from trajectory_msgs.msg import JointTrajectory
import serial


def rad_to_deg_clamped(rad: float, center_deg: float = 90.0) -> int:
    deg = center_deg + math.degrees(rad)
    clamped = max(0.0, min(180.0, deg))
    return int(round(clamped))


class ServoSerialBridge(Node):
    def __init__(self):
        super().__init__("servo_angles_bridge")

        self.declare_parameter("joint_names_for_servos", ["joint1", "joint2"])
        self.declare_parameter("serial_port", "/dev/ttyUSB0")
        self.declare_parameter("baud_rate", 115200)

        self.servo_joints = list(
            self.get_parameter("joint_names_for_servos")
            .get_parameter_value()
            .string_array_value
        )
        port = self.get_parameter("serial_port").get_parameter_value().string_value
        baud = self.get_parameter("baud_rate").get_parameter_value().integer_value

        # If the board is not connected the node keeps running (it still publishes
        # /servo_angles_deg), so the simulation can be used without hardware.
        self.ser = None
        try:
            self.ser = serial.Serial(port=port, baudrate=baud, timeout=0.1)
            self.get_logger().info(f"Opened serial port {port} @ {baud} baud")
        except serial.SerialException as exc:
            self.get_logger().error(
                f"Cannot open {port}: {exc}. Running without hardware "
                f"(set -p serial_port:=/dev/ttyACM0 if your board uses another port)."
            )

        self.deg_pub = self.create_publisher(Int32MultiArray, "/servo_angles_deg", 10)
        self.traj_sub = self.create_subscription(
            JointTrajectory,
            "/arm_controller/joint_trajectory",
            self.on_trajectory,
            10,
        )

    def on_trajectory(self, msg: JointTrajectory):
        if not msg.points:
            return

        point = msg.points[-1]
        positions_by_name = dict(zip(msg.joint_names, point.positions))

        angles_deg = []
        for joint_name in self.servo_joints:
            if joint_name not in positions_by_name:
                self.get_logger().warn(f"Joint '{joint_name}' missing in JointTrajectory")
                return
            angles_deg.append(rad_to_deg_clamped(float(positions_by_name[joint_name])))

        deg_msg = Int32MultiArray()
        deg_msg.data = angles_deg
        self.deg_pub.publish(deg_msg)

        if self.ser is None:
            return

        line = (",".join(str(a) for a in angles_deg) + "\n").encode("utf-8")
        try:
            self.ser.write(line)
            self.get_logger().info(f"Sent over serial: {line.decode().strip()}")
            # read the board's "ACK: a,b" reply (also keeps the input buffer empty)
            while self.ser.in_waiting:
                reply = self.ser.readline().decode(errors="ignore").strip()
                if reply:
                    self.get_logger().info(f"Board: {reply}")
        except serial.SerialException as exc:
            self.get_logger().error(f"Serial write failed: {exc}")

    def destroy_node(self):
        if self.ser is not None and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ServoSerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()