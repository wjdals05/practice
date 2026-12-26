import csv,sys,time,rclpy
from visualization_msgs.msg import Marker,MarkerArray
from geometry_msgs.msg import Point
from pathlib import Path
root=Path(sys.argv[1])
rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
n=rclpy.create_node('lap_view')
p=n.create_publisher(MarkerArray,'/lap_results',1)
msg=MarkerArray()
def line(name,pts,color,width,z,kind=Marker.LINE_STRIP):
    if not pts:return
    m=Marker();m.header.frame_id='world';m.ns=name;m.type=kind
    m.pose.orientation.w=1.;m.scale.x=width
    m.color.r,m.color.g,m.color.b=color;m.color.a=1.
    m.points=[Point(x=float(x),y=float(y),z=z) for x,y in pts]
    msg.markers.append(m)
rows=list(csv.DictReader(open(root/'trajectory.csv')))
def path(s):return [r for r in rows if r['snapshot']==s]
a=path(rows[0]['snapshot']);b=path(rows[-1]['snapshot'])
line('GT',[(r['gt_x'],r['gt_y']) for r in a],(.2,.8,1.),.12,0.)
line('Local',[(r['x_m'],r['y_m']) for r in a],(1.,.7,.1),.055,.03)
line('Optimized',[(r['x_m'],r['y_m']) for r in b],(.8,.35,1.),.065,.06)
links=list(csv.DictReader(open(root/'links.csv')))
for flag,col in [('1',(.1,1.,.1)),('0',(1.,.1,.1)),('NA',(.6,.6,.6))]:
    line('GT_check_'+flag,[pt for r in links if r['ok']==flag for pt in [(r['x'],r['y']),(r['sx'],r['sy'])]],col,.025,.1,Marker.LINE_LIST)
try:
    while rclpy.ok():
        p.publish(msg);rclpy.spin_once(n,timeout_sec=.5)
except KeyboardInterrupt:pass
except Exception:
    if rclpy.ok():raise
