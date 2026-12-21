"""Replay a logged square map and synchronized Burger TF in RViz2."""
import argparse
from math import cos, sin
from pathlib import Path
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import JointState, LaserScan
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import TransformBroadcaster
from measure import histories, ROOT
from explore import TB


class Viewer:
    def __init__(self):
        self.node = rclpy.create_node('burger_replay')
        self.tf = TransformBroadcaster(self.node)
        qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.maps = self.node.create_publisher(OccupancyGrid,'/square_grid',qos)
        self.scans = self.node.create_publisher(LaserScan,'/scan',10)
        self.joints = self.node.create_publisher(JointState,'/joint_states',10)
        self.processes = [
            subprocess.Popen(['ros2','run','robot_state_publisher','robot_state_publisher',
                              str(TB/'urdf/turtlebot3_burger.urdf')], start_new_session=True),
            subprocess.Popen(['rviz2','-d',str(ROOT/'config/compare.rviz')], start_new_session=True)]

    def show(self,path,speed=5.,final=False,hold=2.):
        with np.load(path) as data:
            poses = data['poses']
            ranges = data['ranges']
            angles = data['angles']
        scan = LaserScan()
        scan.header.frame_id = 'base_scan'
        scan.angle_min = float(angles[0])
        scan.angle_max = float(angles[-1])
        scan.angle_increment = float(angles[1]-angles[0])
        scan.range_min = .12
        scan.range_max = 3.5
        poses[:,0] -= poses[0,0]
        poses[:,3] = np.unwrap(poses[:,3])
        states = histories(path)['arr_2']
        start = time.monotonic()
        previous = -1
        while self.processes[1].poll() is None and rclpy.ok():
            elapsed = time.monotonic()-start
            t = poses[-1,0] if final else min(elapsed*speed,poses[-1,0])
            i = poses[:,0].searchsorted(t,side='right')-1
            x,y,yaw = [np.interp(t,poses[:,0],column) for column in poses[:,1:].T]
            tr = TransformStamped()
            tr.header.frame_id = 'odom'
            tr.header.stamp = self.node.get_clock().now().to_msg()
            tr.child_frame_id = 'base_footprint'
            tr.transform.translation.x = float(x)
            tr.transform.translation.y = float(y)
            tr.transform.rotation.z = sin(yaw/2)
            tr.transform.rotation.w = cos(yaw/2)
            self.tf.sendTransform(tr)
            joints = JointState()
            joints.header.stamp = tr.header.stamp
            joints.name = ['wheel_left_joint','wheel_right_joint']
            joints.position = [0.,0.]
            self.joints.publish(joints)
            if i != previous:
                scan.ranges = ranges[i].tolist()
            scan.header.stamp = tr.header.stamp
            self.scans.publish(scan)
            if i != previous:
                grid = OccupancyGrid()
                grid.header = tr.header
                grid.info.resolution = .1
                grid.info.width = grid.info.height = 100
                grid.info.origin.position.x = grid.info.origin.position.y = -5.
                grid.info.origin.orientation.w = 1.
                grid.data = states[i].tolist()
                self.maps.publish(grid)
                previous = i
            if elapsed >= hold+(0 if final else poses[-1,0]/speed):
                return
            time.sleep(.03)

    def close(self):
        import os
        import signal
        for process in self.processes:
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
                process.wait()
        self.node.destroy_node()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('path',type=Path)
    args = parser.parse_args()
    rclpy.init()
    viewer = Viewer()
    try:
        time.sleep(4)
        viewer.show(args.path,hold=float('inf'))
    finally:
        viewer.close()
        if rclpy.ok():
            rclpy.shutdown()
