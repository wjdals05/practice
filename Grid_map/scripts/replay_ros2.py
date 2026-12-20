#!/usr/bin/env python3
"""Replay generated occupancy-map snapshots through ROS 2 Humble."""
import argparse
import math
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Point, TransformStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker
from tf2_ros import TransformBroadcaster

ROOT=Path(__file__).resolve().parent

def point(x,y,z=0.):
    return Point(x=float(x),y=float(y),z=float(z))

class Replay(Node):
    def __init__(self, data, interval, final=False):
        super().__init__("mapping_lab_replay")
        self.data=data
        self.sq=data["square_states"]
        self.hx=data["hex_states"]
        self.poses=data["poses"]
        self.ranges=data["ranges"]
        self.angles=data["angles"]
        self.range_max=float(data["range_max"])
        self.res=float(data["resolution"])
        self.indices=np.flatnonzero(
            (data["hex_centers"][:,0]>=-.55)&(data["hex_centers"][:,0]<=8.55)&
            (data["hex_centers"][:,1]>=-.55)&(data["hex_centers"][:,1]<=6.55))
        centers=data["hex_centers"][self.indices]
        vertices=data["hex_vertices"]
        polygons=centers[:,None,:]+vertices
        tri=np.array([[0,1,2],[0,2,3],[0,3,4],[0,4,5]])
        # Prebuild vertices for the filled hexagons. The replay keeps native coordinates.
        self.points=[point(*v) for v in polygons[:,tri,:].reshape(-1,2)]
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
        self.square_pub=self.create_publisher(OccupancyGrid,"/mapping_lab/square_map",qos)
        self.hex_pub=self.create_publisher(Marker,"/mapping_lab/hex_map",qos)
        self.path_pub=self.create_publisher(RosPath,"/mapping_lab/path",qos)
        self.scan_pub=self.create_publisher(LaserScan,"/mapping_lab/scan",10)
        self.tf=TransformBroadcaster(self)
        self.i=len(self.poses)-1 if final else 0
        self.timer=self.create_timer(interval,self.tick)
        self.get_logger().info("Replaying square/hex occupancy maps; Ctrl+C to stop.")

    def tick(self):
        i=self.i; stamp=self.get_clock().now().to_msg(); pose=self.poses[i]
        x,y,yaw=map(float,pose)
        t=TransformStamped()
        t.header.stamp=stamp;t.header.frame_id="map";t.child_frame_id="mapping_lab_laser"
        t.transform.translation.x=x;t.transform.translation.y=y
        t.transform.rotation.z=math.sin(yaw/2);t.transform.rotation.w=math.cos(yaw/2)
        self.tf.sendTransform(t)
        m=OccupancyGrid()
        m.header.stamp=stamp;m.header.frame_id="map";m.info.map_load_time=stamp
        m.info.resolution=self.res;m.info.height,m.info.width=self.sq[i].shape
        m.info.origin.position.x,m.info.origin.position.y=map(float,self.data["square_origin"])
        m.info.origin.orientation.w=1.
        m.data=self.sq[i].ravel().tolist()
        self.square_pub.publish(m)
        marker=Marker()
        marker.header=m.header;marker.ns="native_hex_cells";marker.id=0
        marker.type=Marker.TRIANGLE_LIST;marker.action=Marker.ADD;marker.pose.orientation.w=1.
        marker.scale.x=marker.scale.y=marker.scale.z=1.
        marker.color.a=1.
        palette={-1:ColorRGBA(r=.64,g=.69,b=.75,a=1.),
                 0:ColorRGBA(r=.96,g=.98,b=.99,a=1.),
                 100:ColorRGBA(r=.12,g=.20,b=.29,a=1.)}
        marker.points=self.points
        marker.colors=[palette[int(v)] for v in self.hx[i,self.indices] for _ in range(12)]
        self.hex_pub.publish(marker)
        path=RosPath();path.header=m.header
        for px,py,pyaw in self.poses[:i+1]:
            q=PoseStamped();q.header=m.header;q.pose.position=point(px,py,.04)
            q.pose.orientation.z=math.sin(pyaw/2);q.pose.orientation.w=math.cos(pyaw/2)
            path.poses.append(q)
        self.path_pub.publish(path)
        scan=LaserScan();scan.header.stamp=stamp;scan.header.frame_id="mapping_lab_laser"
        scan.angle_min=float(self.angles[0]);scan.angle_max=float(self.angles[-1])
        scan.angle_increment=float(self.angles[1]-self.angles[0])
        scan.range_min=.02;scan.range_max=self.range_max
        scan.ranges=self.ranges[i].astype(float).tolist()
        self.scan_pub.publish(scan)
        if self.i<len(self.poses)-1: self.i+=1

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--data",type=Path,default=ROOT.parent/"results"/"offline"/"mapping_data.npz")
    p.add_argument("--interval",type=float,default=.4)
    p.add_argument("--final",action="store_true",help="show the completed map immediately")
    opts,ros_args=p.parse_known_args()
    if opts.interval<=0: p.error("--interval must be positive")
    rclpy.init(args=ros_args)
    with np.load(opts.data) as archive:
        data={k:archive[k] for k in archive.files}
    node=Replay(data,opts.interval,opts.final)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=="__main__": main()
