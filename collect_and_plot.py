import rclpy
from rclpy.node import Node
from vicon_receiver.msg import Position
import matplotlib.pyplot as plt
import time
from datetime import datetime
import csv

experiment_name = "expDD5"  # change this per run


class ViconCollector(Node):
    def __init__(self):
        super().__init__('vicon_collector')

        self.robot_positions = []
        self.target1_positions = []
        self.target2_positions = []

        # File names with experiment tag
        self.robot_file = open(f'{experiment_name}_robot.csv', 'w', newline='')
        self.t1_file = open(f'{experiment_name}_target1.csv', 'w', newline='')
        self.t2_file = open(f'{experiment_name}_target2.csv', 'w', newline='')

        self.robot_writer = csv.writer(self.robot_file)
        self.t1_writer = csv.writer(self.t1_file)
        self.t2_writer = csv.writer(self.t2_file)

        # Write headers
        self.robot_writer.writerow(['timestamp', 'x', 'y'])
        self.t1_writer.writerow(['timestamp', 'x', 'y'])
        self.t2_writer.writerow(['timestamp', 'x', 'y'])

        # Subscriptions
        self.create_subscription(Position, '/vicon/osoyoo_1/osoyoo_1', self.robot_callback, 10)
        self.create_subscription(Position, '/vicon/osoyoo_4/osoyoo_4', self.target1_callback, 10)
        self.create_subscription(Position, '/vicon/osoyoo_2/osoyoo_2', self.target2_callback, 10)

    def robot_callback(self, msg):
        t = datetime.now().isoformat()
        x, y = msg.x_trans, msg.y_trans

        self.robot_positions.append((x, y))
        self.robot_writer.writerow([t, x, y])

    def target1_callback(self, msg):
        t = datetime.now().isoformat()
        x, y = msg.x_trans, msg.y_trans

        self.target1_positions.append((x, y))
        self.t1_writer.writerow([t, x, y])

    def target2_callback(self, msg):
        t = datetime.now().isoformat()
        x, y = msg.x_trans, msg.y_trans

        self.target2_positions.append((x, y))
        self.t2_writer.writerow([t, x, y])

    def close_files(self):
        self.robot_file.close()
        self.t1_file.close()
        self.t2_file.close()


def plot_data(robot, t1, t2):
    plt.figure(figsize=(8, 6))

    if robot:
        x, y = zip(*robot)
        plt.plot(x, y, label='Robot', color='blue')

    if t1:
        x, y = zip(*t1)
        plt.plot(x, y, label='Target 1', color='red')

    if t2:
        x, y = zip(*t2)
        plt.plot(x, y, label='Target 2', color='green')

    plt.xlabel('X (mm)')
    plt.ylabel('Y (mm)')
    plt.title('Vicon Trajectories (60 seconds)')
    plt.legend()
    plt.grid(True)
    plt.axis('equal')

    plt.show()


def main():
    rclpy.init()
    node = ViconCollector()

    start_time = time.time()
    duration = 60  # seconds

    node.get_logger().info("Collecting data for 60 seconds...")

    try:
        while rclpy.ok() and (time.time() - start_time < duration):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass

    node.get_logger().info("Done. Closing files and plotting...")

    node.close_files()

    plot_data(
        node.robot_positions,
        node.target1_positions,
        node.target2_positions
    )

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
