#!/usr/bin/env python3
"""ROS 2 Humble live occupancy mapping from one LaserScan + TF stream.

The fixed frame is odom by default; both grids see exactly the same observations.
This is an incremental mapper using TF poses. It does not estimate or optimize poses.
"""
import argparse
from collections import deque
import math
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener, TransformException

from simulate import Grid

def point(xy,z=.015):
    return Point(x=float(xy[0]),y=float(xy[1]),z=z)

def robot_markers():
    """Keep the position symbol centered on the robot as RViz updates TF."""
    markers = MarkerArray()

    def add_marker(kind, height, color):
        marker = Marker()
        marker.header.frame_id = 'base_footprint'
        marker.frame_locked = True
        marker.ns = 'robot_pose'
        marker.id = len(markers.markers)
        marker.type = kind
        marker.pose.orientation.w = 1.0
        marker.pose.position.z = height
        marker.color = color
        markers.markers.append(marker)
        return marker

    rim = add_marker(Marker.CYLINDER, .20, ColorRGBA(r=.08, g=.11, b=.18, a=1.0))
    rim.scale.x = rim.scale.y = .46
    rim.scale.z = .01
    disk = add_marker(Marker.CYLINDER, .22, ColorRGBA(r=1.0, g=.26, b=.02, a=1.0))
    disk.scale.x = disk.scale.y = .40
    disk.scale.z = .01

    # Local +X is forward. The arrow is a display symbol, not the footprint.
    arrow = add_marker(Marker.TRIANGLE_LIST, .24, ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0))
    arrow.scale.x = arrow.scale.y = arrow.scale.z = 1.0
    tip, left, tail, right = (.165, 0), (-.12, .115), (-.06, 0), (-.12, -.115)
    arrow.points = [point(v, 0.) for v in (tip, left, tail, tip, tail, right)]
    return markers


class Mapper(Node):
    def __init__(self, opts):
        super().__init__('gazebo_grid_mapper')
        self.opts=opts
        h=opts.extent
        self.bounds=(-h,-h,h,h)
        self.sq=Grid(opts.resolution,False,self.bounds)
        self.hx=Grid(opts.resolution,True,self.bounds)
        self.keep=np.flatnonzero(np.all(np.abs(self.hx.centers)<=h,axis=1))
        polys=self.hx.centers[self.keep,None,:]+self.hx.vertices
        self.tri_points=[point(v) for v in polys[:,[[0,1,2],[0,2,3],[0,3,4],[0,4,5]],:].reshape(-1,2)]
        edges=np.stack([polys,np.roll(polys,-1,axis=1)],axis=2)
        self.line_points=[point(v,.025) for v in edges.reshape(-1,2)]
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sq_pub=self.create_publisher(OccupancyGrid,'/square_grid',qos)
        self.hx_pub=self.create_publisher(MarkerArray,'/hex_grid',qos)
        self.robot_pub = self.create_publisher(MarkerArray, '/grid_robot_pose', qos)
        self.robot_pub.publish(robot_markers())
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self)
        self.queue=deque(maxlen=12)
        self.sub=self.create_subscription(LaserScan,opts.scan,self.queue.append,qos_profile_sensor_data)
        self.create_timer(.2,self.tick)
        self.count=0;self.last_stamp=None;self.missed=0
        self.get_logger().info(f'Waiting for {opts.scan} and {opts.frame} -> laser TF. Drive slowly after first map appears.')

    def clip(self,pts):
        xmin,ymin,xmax,ymax=self.bounds
        v=(pts[:,0]>=xmin+1e-8)&(pts[:,0]<xmax-1e-8)&(pts[:,1]>=ymin+1e-8)&(pts[:,1]<ymax-1e-8)
        return pts[v]

    def tick(self):
        if not self.queue:return
        # Wait for timestamp-matched TF; never substitute a newer robot pose.
        msg=self.queue[0]
        stamp=Time.from_msg(msg.header.stamp)
        if self.last_stamp is not None and (stamp.nanoseconds-self.last_stamp)<300_000_000:
            self.queue.popleft();return
        try:
            tr=self.tf.lookup_transform(self.opts.frame,msg.header.frame_id,stamp)
        except TransformException:
            self.missed+=1
            if self.missed%20==0:
                self.get_logger().warn(f'Waiting for TF {self.opts.frame} -> {msg.header.frame_id}')
            return
        self.queue.popleft()
        self.last_stamp=stamp.nanoseconds
        p=tr.transform.translation;q=tr.transform.rotation
        # For the planar TurtleBot3, the laser frame has yaw rotation about z.
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        origin=np.array([p.x,p.y])
        ranges=np.array(msg.ranges,dtype=float)
        valid=~np.isnan(ranges)&(ranges>=msg.range_min)
        if not valid.any():return
        a=msg.angle_min+np.arange(len(ranges))*msg.angle_increment+yaw
        a=a[valid];ranges=ranges[valid]
        dirs=np.column_stack((np.cos(a),np.sin(a)))
        max_r=min(float(msg.range_max),self.opts.range_limit)
        hit=np.isfinite(ranges)&(ranges<max_r)
        distances=np.where(hit,ranges,max_r)
        step=min(.01,self.opts.resolution/15)
        t=np.arange(0.,max_r+step,step)
        beams,k=np.where(t[None,:]<distances[:,None])
        free=self.clip(origin+dirs[beams]*t[k,None])
        endpoints=self.clip(origin+dirs[hit]*ranges[hit,None])
        sq=self.sq.integrate(free,endpoints)
        hx=self.hx.integrate(free,endpoints)
        self.count+=1
        self.publish(sq,hx,msg.header.stamp)
        if self.count==1 or self.count%25==0:
            self.get_logger().info(f'Integrated {self.count} scans into both grids')

    def marker(self,stamp,id_,kind):
        m=Marker();m.header.frame_id=self.opts.frame;m.header.stamp=stamp
        m.ns='native_hex';m.id=id_;m.type=kind;m.action=Marker.ADD
        m.pose.orientation.w=1.;m.scale.x=m.scale.y=m.scale.z=1.
        m.color.a=1.
        return m

    def publish(self,sq,hx,stamp):
        m=OccupancyGrid();m.header.frame_id=self.opts.frame;m.header.stamp=stamp
        m.info.map_load_time=stamp;m.info.resolution=self.opts.resolution
        m.info.width=int(self.sq.nx);m.info.height=int(self.sq.ny)
        m.info.origin.position.x,m.info.origin.position.y=map(float,self.sq.origin)
        m.info.origin.orientation.w=1.;m.data=sq.tolist();self.sq_pub.publish(m)
        fill=self.marker(stamp,0,Marker.TRIANGLE_LIST)
        fill.points=self.tri_points
        palette={-1:ColorRGBA(r=.52,g=.57,b=.62,a=1.),
                 0:ColorRGBA(r=.96,g=.98,b=.99,a=1.),
                 100:ColorRGBA(r=.10,g=.17,b=.24,a=1.)}
        fill.colors=[palette[int(v)] for v in hx[self.keep] for _ in range(12)]
        outline=self.marker(stamp,1,Marker.LINE_LIST)
        outline.scale.x=.004
        outline.points=self.line_points
        outline.color=ColorRGBA(r=.33,g=.42,b=.50,a=.48)
        self.hx_pub.publish(MarkerArray(markers=[fill,outline]))

    def save(self):
        if self.count==0:
            self.get_logger().warn('No processed scans; no map saved.');return
        out=self.opts.output;out.mkdir(parents=True,exist_ok=True)
        square=self.sq.state().reshape(self.sq.ny,self.sq.nx);hexmap=self.hx.state()
        np.savez_compressed(out/'live_grids.npz',square=square,square_origin=self.sq.origin,
                            hexmap=hexmap,hex_coords=self.hx.coords,hex_centers=self.hx.centers,
                            hex_vertices=self.hx.vertices,resolution=self.opts.resolution,
                            scan_count=self.count,frame=self.opts.frame)
        pixels=np.where(square==100,0,np.where(square==0,254,205)).astype(np.uint8)
        with (out/'square_grid.pgm').open('wb') as f:
            f.write(f'P5\n{self.sq.nx} {self.sq.ny}\n255\n'.encode());f.write(pixels[::-1].tobytes())
        (out/'square_grid.yaml').write_text(
            f'image: square_grid.pgm\nmode: trinary\nresolution: {self.opts.resolution}\n'
            f'origin: [{self.sq.origin[0]}, {self.sq.origin[1]}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
        np.savetxt(out/'hex_grid.csv',np.column_stack((self.hx.coords[self.keep],self.hx.centers[self.keep],hexmap[self.keep])),
                   delimiter=',',header='q,r,x_m,y_m,occupancy',comments='',fmt=['%d','%d','%.7f','%.7f','%d'])
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.collections import PolyCollection
        fig,axes=plt.subplots(1,2,figsize=(11,5.5),layout='constrained')
        colors={-1:'#BBC5D0',0:'#F9FBFC',100:'#233C52'}
        for ax,g,state,title,keep in [(axes[0],self.sq,square.ravel(),'Square',np.arange(self.sq.coords.shape[0])),
                                        (axes[1],self.hx,hexmap,'Hexagonal',self.keep)]:
            ax.add_collection(PolyCollection(g.centers[keep,None,:]+g.vertices,facecolors=[colors[int(v)] for v in state[keep]],edgecolors='#99A9B9',linewidth=.25))
            ax.set(xlim=self.bounds[::2],ylim=self.bounds[1::2],aspect='equal',title=title+' occupancy grid')
        fig.suptitle(f'{self.count} scans · same TF poses · equal cell area {self.opts.resolution**2:g} m²')
        fig.savefig(out/'live_comparison.png',dpi=145);plt.close(fig)
        print(f'Saved {self.count} scans to {out.absolute()}')

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--resolution',type=float,default=.20)
    p.add_argument('--extent',type=float,default=4.,help='map covers [-extent,+extent] in the chosen frame')
    p.add_argument('--range-limit',type=float,default=5.)
    p.add_argument('--scan',default='/scan')
    p.add_argument('--frame',default='odom')
    p.add_argument('--output',type=Path,default=Path(__file__).resolve().parent.parent/'results'/'live')
    opts,ros_args=p.parse_known_args()
    if not .05<=opts.resolution<=.5 or not 1<=opts.extent<=10 or opts.range_limit<=0:
        p.error('Use resolution .05-.5, extent 1-10, positive range-limit')
    rclpy.init(args=ros_args)
    node=Mapper(opts)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        try:node.save()
        finally:
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
