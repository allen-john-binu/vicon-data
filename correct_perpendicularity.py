import rclpy
from rclpy.node import Node
from vicon_receiver.msg import Position
import numpy as np
import time


class GeometryChecker(Node):
    def __init__(self):
        super().__init__('geometry_checker')

        self.robot = None
        self.t1 = None
        self.t2 = None

        self.create_subscription(Position, '/vicon/osoyoo_1/osoyoo_1', self.robot_cb, 10)
        self.create_subscription(Position, '/vicon/osoyoo_4/osoyoo_4', self.t1_cb, 10)
        self.create_subscription(Position, '/vicon/osoyoo_2/osoyoo_2', self.t2_cb, 10)

    def robot_cb(self, msg):
        self.robot = np.array([msg.x_trans, msg.y_trans])

    def t1_cb(self, msg):
        self.t1 = np.array([msg.x_trans, msg.y_trans])

    def t2_cb(self, msg):
        self.t2 = np.array([msg.x_trans, msg.y_trans])


def compute_angle_and_correction(robot, t1, t2):
    # Line AB
    AB = t2 - t1

    # Midpoint
    M = (t1 + t2) / 2.0

    # Robot to midpoint
    RM = M - robot

    # ---- PRINT POINTS ----
    print("\n--- POINTS ---")
    print(f"Robot (R):      {robot}")
    print(f"Target 1 (T1):  {t1}")
    print(f"Target 2 (T2):  {t2}")
    print(f"Midpoint (M):   {M}")

    # Angle calculation
    dot = np.dot(AB, RM)
    mag_AB = np.linalg.norm(AB)
    mag_RM = np.linalg.norm(RM)

    cos_theta = dot / (mag_AB * mag_RM)
    cos_theta = np.clip(cos_theta, -1.0, 1.0)

    angle = np.degrees(np.arccos(cos_theta))
    error = abs(90 - angle)

    print(f"\nAngle between AB and RM: {angle:.2f}°")
    print(f"Error from 90°: {error:.2f}°")

    # --- CORRECTION LOGIC ---
    # Unit perpendicular to AB
    AB_unit = AB / mag_AB
    perp = np.array([-AB_unit[1], AB_unit[0]])  # 90° rotated vector

    # Desired: RM ⟂ AB → dot = 0
    # Move midpoint along perpendicular to fix this

    correction_magnitude = dot / mag_AB

    correction_vector = -correction_magnitude * perp

    print("\n⚠️ Sliding targets along AB will NOT fix the angle.")
    print("You must move them perpendicular to AB.\n")

    print("Suggested movement:")
    print(f"Move Target 1 by: {-correction_vector / 2}")
    print(f"Move Target 2 by: {-correction_vector / 2}")

    print("\n(Units are same as Vicon: mm)")


def main():
    rclpy.init()
    node = GeometryChecker()

    print("Collecting initial positions...")

    start = time.time()

    while rclpy.ok() and time.time() - start < 2.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    if node.robot is None or node.t1 is None or node.t2 is None:
        print("❌ Could not get all positions.")
    else:
        compute_angle_and_correction(node.robot, node.t1, node.t2)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
