"""Gazebo Classic runs with closed-loop ROS 2 exploration."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

ROOT = Path(__file__).resolve().parents[2]
TB = Path('/opt/ros/humble/share/turtlebot3_gazebo')
WORLDS = [TB/'worlds/turtlebot3_world.world', TB/'worlds/turtlebot3_dqn_stage2.world',
          ROOT/'worlds/simple_room.world'] + [
    ROOT/'experiments/02-multi-map/worlds'/f'{name}.world'
    for name in ('shelves', 'angled', 'mixed_pillars')]
N = 161
S = .05
CENTER = N//2
cv2.setNumThreads(1)


def obstacles(index):
    if index < 2:
        axis = [-1.1, 0, 1.1] if index == 0 else [-1, 1]
        for x in axis:
            for y in axis:
                yield x, y, 0, .15, 0
        return
    for model in ET.parse(WORLDS[index]).findall('world/model'):
        x, y, z, _, _, yaw = map(float, model.findtext('pose').split())
        if z < 0 or max(abs(x), abs(y)) >= 1.9:
            continue
        shape = model.find('link/collision/geometry')
        if shape.find('box') is None:
            yield x, y, yaw, float(shape.findtext('cylinder/radius')), 0
        else:
            a, b, _ = map(float, shape.findtext('box/size').split())
            yield x, y, yaw, a/2, b/2


def clearance(index, x, y):
    dist = np.inf
    for cx, cy, angle, a, b in obstacles(index):
        c, s = np.cos(angle), np.sin(angle)
        u = abs((x-cx)*c + (y-cy)*s)
        v = abs((y-cy)*c - (x-cx)*s)
        delta = np.hypot(u, v)-a if not b else np.maximum(u-a, v-b)
        dist = np.minimum(dist, delta)
    return dist


def make_world(index, seed, path):
    rng = np.random.default_rng(seed)
    while True:
        x, y = rng.uniform(-1.58, 1.58, 2)
        if clearance(index, x, y) > .34:
            break
    tree = ET.parse(WORLDS[index])
    world = tree.find('world')
    physics = world.find('physics')
    if physics is None:
        physics = ET.SubElement(world, 'physics', type='ode')
    rate = physics.find('real_time_update_rate')
    if rate is None:
        rate = ET.SubElement(physics, 'real_time_update_rate')
    rate.text = '4000'
    robot = ET.parse(TB/'models/turtlebot3_burger/model.sdf').find('model')
    robot.find('pose').text = f'{x} {y} .01 0 0 {rng.uniform(-np.pi,np.pi)}'
    world.append(robot)
    tree.write(path)


def pixel(xy):
    return np.rint(xy/S).astype(np.int32)+CENTER


class Explorer:
    def __init__(self):
        self.seen = np.zeros((N,N), np.uint8)
        self.wall = self.seen.copy()
        self.visited = self.seen.copy()
        self.path = []
        self.goal = None

    def observe(self, pose, ranges, angles):
        x, y, yaw = pose
        origin = np.array([x,y])-.032*np.array([np.cos(yaw), np.sin(yaw)])
        rays = np.column_stack((np.cos(angles+yaw), np.sin(angles+yaw)))
        ends = pixel(origin + np.minimum(ranges, 3.5)[:,None]*rays)
        start = tuple(pixel(origin))
        for end in ends:
            cv2.line(self.seen, start, tuple(end), 1)
        hits = ends[ranges < 3.5]
        hits = hits[((hits>=0)&(hits<N)).all(axis=1)]
        self.wall[hits[:,1],hits[:,0]] = 1
        cv2.circle(self.visited, tuple(pixel(pose[:2])), 16, 1, -1)

    def plan(self, xy):
        known = cv2.morphologyEx(self.seen, cv2.MORPH_CLOSE, np.ones((3,3),np.uint8))
        safety = cv2.distanceTransform(known & (1-self.wall), cv2.DIST_L2, 5)
        safe = safety >= 4.6
        x, y = pixel(xy)
        start = y*N+x
        # Discretization can isolate the current pose beside an inflated wall.
        # Reconnect through already observed free space before testing exhaustion.
        if not safe[y,x]:
            yy, xx = np.indices(safe.shape)
            nearby = (xx-x)**2+(yy-y)**2 <= 3**2
            safe |= nearby & (safety>=3.5)
            safe[y,x] = True
        cells = np.flatnonzero(safe)
        src, dst, cost = [], [], []
        for step in [1,N,N+1,N-1]:
            neighbors = cells[safe.ravel()[cells+step]]
            src.extend([neighbors, neighbors+step])
            dst.extend([neighbors+step, neighbors])
            weight = (1 if step in [1,N] else 1.414)*(1+3/np.maximum(1,safety.ravel()[neighbors]))
            cost.extend([weight,weight])
        graph = csr_matrix((np.concatenate(cost),(np.concatenate(src),np.concatenate(dst))),shape=(N*N,N*N))
        distance, prev = dijkstra(graph, indices=start, return_predecessors=True)
        candidates = np.flatnonzero((self.visited.ravel()==0)&np.isfinite(distance))
        if not len(candidates):
            return False
        if self.goal is None or not np.isfinite(distance[self.goal]) or distance[self.goal]<6:
            unknown = cv2.boxFilter(1-known, cv2.CV_32F, (31,31))
            score = distance[candidates]/(.25+unknown.ravel()[candidates])
            self.goal = candidates[score.argmin()]
        path = []
        cur = self.goal
        while cur != start:
            path.append([cur%N,cur//N])
            cur = prev[cur]
        self.path = (np.array(path[::-1])-CENTER)*S
        return True

    def command(self, pose):
        offsets = self.path-pose[:2]
        nearest = np.linalg.norm(offsets,axis=1).argmin()
        dx, dy = offsets[min(nearest+5,len(offsets)-1)]
        angle = (np.arctan2(dy,dx)-pose[2]+np.pi)%(2*np.pi)-np.pi
        cmd = Twist()
        cmd.angular.z = float(np.clip(2.3*angle,-1.35,1.35))
        cmd.linear.x = float(.20*max(0,1-abs(angle)/.85))
        return cmd


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec*1e-9


def drive(node, output):
    odom, scans, history, data = [], [], [], []
    node.create_subscription(Odometry,'/odom',odom.append,qos_profile_sensor_data)
    node.create_subscription(LaserScan,'/scan',scans.append,qos_profile_sensor_data)
    pub = node.create_publisher(Twist,'/cmd_vel',10)
    explorer = Explorer()
    deadline = time.monotonic()+30
    while time.monotonic()<deadline:
        rclpy.spin_once(node, timeout_sec=.2)
        if not scans or not odom or stamp(odom[-1])<stamp(scans[0]):
            continue
        msg = scans.pop(0)
        t = stamp(msg)
        if t<1 or t<stamp(odom[0]):
            continue
        deadline = time.monotonic()+8
        while len(odom)>1 and stamp(odom[1])<=t:
            odom.pop(0)
        p = min(odom,key=lambda m:abs(stamp(m)-t)).pose.pose
        q = p.orientation
        pose = np.array([p.position.x,p.position.y,np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2))])
        ranges = np.nan_to_num(np.array(msg.ranges),nan=3.5,posinf=3.5)
        angles = msg.angle_min+np.arange(len(ranges))*msg.angle_increment
        history.append([t,*pose])
        data.append(ranges)
        explorer.observe(pose,ranges,angles)
        if len(data)%3==1 and not explorer.plan(pose[:2]):
            pub.publish(Twist())
            with tempfile.NamedTemporaryFile(dir=output.parent, delete=False) as temp:
                np.savez_compressed(temp, poses=history, ranges=np.float32(data), angles=angles,
                                    seen=explorer.seen, wall=explorer.wall)
            Path(temp.name).replace(output)
            print(output,len(data),t,'done',flush=True)
            return
        pub.publish(explorer.command(pose))
        if len(data)%150==1:
            print(output,t,pose,explorer.goal,explorer.seen.sum(),flush=True)
        if t-history[0][0]>400:
            break
    pub.publish(Twist())
    raise RuntimeError('Exploration timed out')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('index',type=int,choices=range(6))
    parser.add_argument('trial',type=int,choices=range(1,6))
    parser.add_argument('--output-dir',type=Path,default=Path('runs'))
    args = parser.parse_args()
    seed = 3000+10*args.index+args.trial
    output = args.output_dir/f'{args.index+1}_{args.trial}.npz'
    output.parent.mkdir(exist_ok=True)
    os.environ.update(ROS_DOMAIN_ID=str(100+seed-3000),ROS_LOCALHOST_ONLY='1',
                      GAZEBO_MASTER_URI=f'http://127.0.0.1:{13000+seed}',IGN_PARTITION=f'burger{seed}')
    with tempfile.TemporaryDirectory() as temp:
        path = Path(temp)/'test.world'
        make_world(args.index,seed,path)
        rclpy.init()
        node = rclpy.create_node('explorer')
        server = subprocess.Popen(['gzserver','--verbose','--seed',str(seed),'-s','libgazebo_ros_init.so',str(path)])
        try:
            drive(node,output)
        finally:
            server.terminate()
            try:
                server.wait(timeout=4)
            except subprocess.TimeoutExpired:
                server.kill()
                server.wait()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
