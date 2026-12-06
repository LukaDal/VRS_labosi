import rclpy
import time
import math
import matplotlib.pyplot as plt
import os
import yaml
import numpy as np
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray


class Tracker(Node):
    def __init__(self):
        super().__init__('tracker')

        self.n_boids = 10
        self.map_name = 'test_10x10'
        self.target_x = 0.0
        self.target_y = 0.0
        self.duration = 100.0
        self.sample_period = 0.1

        self.start_time = time.monotonic()

        self.map_yaml_path = f'/root/ros2_ws/src/sphero_simulation/sphero_stage/config/maps/{self.map_name}/{self.map_name}.yaml'

        with open(self.map_yaml_path, 'r') as file:
            map_config = yaml.safe_load(file)

        self.map_resolution = map_config['resolution']
        self.map_origin_x = map_config['origin'][0]
        self.map_origin_y = map_config['origin'][1]

        image_path = os.path.join(
            os.path.dirname(self.map_yaml_path),
            map_config['image']
        )

        self.map_image = plt.imread(image_path)

        # Latest odometry of each boid
        self.odom_data = {}

        for i in range(self.n_boids):
            self.odom_data[i] = {
                'x': None,
                'y': None,
                'vx': None,
                'vy': None
            }

        # Data to plot
        self.plot_data = {
            'time': [],
            'centroid_x': [],
            'centroid_y': [],
            'target_x': [],
            'target_y': [],
            'centroid_vx': [],
            'centroid_vy': []
        }

        self.odom_subs = []

        # Odometry subscribers
        for i in range(self.n_boids):
            topic_odom = f'robot_{i}/odom'

            sub_odom = self.create_subscription(
                Odometry,
                topic_odom,
                lambda msg, rid=i: self.odom_callback(msg, rid),
                10
            )

            self.odom_subs.append(sub_odom)

        # Target subscriber
        self.target_sub = self.create_subscription(
            Float64MultiArray,
            '/boid_swarm_target',
            self.target_callback,
            10
        )

        # Periodically calculate and save centroid data
        self.sample_timer = self.create_timer(
            self.sample_period,
            self.sample_callback
        )

        # Stop collecting data and plot after duration
        self.plot_timer = self.create_timer(
            self.duration,
            self.make_plots
        )

    def get_time(self):
        return time.monotonic() - self.start_time

    def odom_callback(self, msg, robot_id):
        data = self.odom_data[robot_id]

        data['x'] = msg.pose.pose.position.x
        data['y'] = msg.pose.pose.position.y

        # Odometry twist is expressed in the robot's child frame.
        # Convert it to world-frame velocity using the robot's yaw.
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2)
        )

        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y

        data['vx'] = math.cos(yaw) * vx - math.sin(yaw) * vy
        data['vy'] = math.sin(yaw) * vx + math.cos(yaw) * vy

    def target_callback(self, msg):
        if len(msg.data) < 2:
            return

        self.target_x = msg.data[0]
        self.target_y = msg.data[1]

    def sample_callback(self):

        # Wait until all boids have published odometry
        for i in range(self.n_boids):
            if self.odom_data[i]['x'] is None:
                return

        # Calculate centroid position and average velocity
        centroid_x = sum(
            self.odom_data[i]['x'] for i in range(self.n_boids)
        ) / self.n_boids

        centroid_y = sum(
            self.odom_data[i]['y'] for i in range(self.n_boids)
        ) / self.n_boids

        centroid_vx = sum(
            self.odom_data[i]['vx'] for i in range(self.n_boids)
        ) / self.n_boids

        centroid_vy = sum(
            self.odom_data[i]['vy'] for i in range(self.n_boids)
        ) / self.n_boids

        # Save data
        self.plot_data['time'].append(self.get_time())

        self.plot_data['centroid_x'].append(centroid_x)
        self.plot_data['centroid_y'].append(centroid_y)

        self.plot_data['target_x'].append(self.target_x)
        self.plot_data['target_y'].append(self.target_y)

        self.plot_data['centroid_vx'].append(centroid_vx)
        self.plot_data['centroid_vy'].append(centroid_vy)

    def stop_subscriptions(self):
        for sub in self.odom_subs:
            self.destroy_subscription(sub)

        self.destroy_subscription(self.target_sub)

    def make_plots(self):
        self.stop_subscriptions()

        self.destroy_timer(self.sample_timer)
        self.destroy_timer(self.plot_timer)

        data = self.plot_data
        t = data['time']

        fig, axes = plt.subplots(2, 2, figsize=(16, 12))
        fig.suptitle(self.map_name)

        # Centroid X vs target X
        axes[0, 0].plot(t, data['centroid_x'], label='Centroid X')
        axes[0, 0].plot(t, data['target_x'], '--', label='Target X')
        axes[0, 0].set_title('Centroid X vs Target X')
        axes[0, 0].set_xlabel('Time [s]')
        axes[0, 0].set_ylabel('X [m]')
        axes[0, 0].legend()
        axes[0, 0].grid()

        # Centroid Y vs target Y
        axes[0, 1].plot(t, data['centroid_y'], label='Centroid Y')
        axes[0, 1].plot(t, data['target_y'], '--', label='Target Y')
        axes[0, 1].set_title('Centroid Y vs Target Y')
        axes[0, 1].set_xlabel('Time [s]')
        axes[0, 1].set_ylabel('Y [m]')
        axes[0, 1].legend()
        axes[0, 1].grid()

        # Average centroid velocity X
        axes[1, 0].plot(t, data['centroid_vx'])
        axes[1, 0].set_title('Centroid Velocity X')
        axes[1, 0].set_xlabel('Time [s]')
        axes[1, 0].set_ylabel('Velocity [m/s]')
        axes[1, 0].grid()

        # Average centroid velocity Y
        axes[1, 1].plot(t, data['centroid_vy'])
        axes[1, 1].set_title('Centroid Velocity Y')
        axes[1, 1].set_xlabel('Time [s]')
        axes[1, 1].set_ylabel('Velocity [m/s]')
        axes[1, 1].grid()

        plt.tight_layout()

        self.plot_trajectory()

        plt.show()



    def plot_trajectory(self):

        height, width = self.map_image.shape[:2]

        # Convert map dimensions from pixels to world coordinates
        map_width = width * self.map_resolution
        map_height = height * self.map_resolution

        fig, ax = plt.subplots(figsize=(10, 10))

        ax.imshow(
            self.map_image,
            extent=[
                self.map_origin_x,
                self.map_origin_x + map_width,
                self.map_origin_y,
                self.map_origin_y + map_height
            ],
            origin='upper'
        )

        # Plot centroid trajectory
        ax.plot(
            self.plot_data['centroid_x'],
            self.plot_data['centroid_y'],
            label='Centroid trajectory',
            linewidth=2
        )

        # Mark starting and ending positions
        ax.scatter(
            self.plot_data['centroid_x'][0],
            self.plot_data['centroid_y'][0],
            marker='o',
            label='Start'
        )

        ax.scatter(
            self.plot_data['centroid_x'][-1],
            self.plot_data['centroid_y'][-1],
            marker='x',
            label='End'
        )

        ax.set_title(f'{self.map_name} - Centroid trajectory')
        ax.set_xlabel('X [m]')
        ax.set_ylabel('Y [m]')
        ax.legend()
        ax.grid()

        ax.set_aspect('equal')



def main(args=None):
    rclpy.init(args=args)

    node = Tracker()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
if __name__ == '__main__':
    main()