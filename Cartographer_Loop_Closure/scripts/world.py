import xml.etree.ElementTree as E
from pathlib import Path
w=E.fromstring("""<world name="default"><physics type="ode"><max_step_size>0.001</max_step_size><real_time_update_rate>4000</real_time_update_rate></physics><include><uri>model://ground_plane</uri></include><include><uri>model://sun</uri></include></world>""")
for i,(x,y,a,b) in enumerate([(0,0,14,14),(10.1,0,.2,20),(-10.1,0,.2,20),(0,10.1,20.4,.2),(0,-10.1,20.4,.2),(9.55,-7,.4,.5),(-8,9.6,.6,.4),(-9.5,-6,.45,.45),(6,-9.6,.3,.4)]):
    g=f'<geometry><box><size>{a} {b} 2</size></box></geometry>'
    w.append(E.fromstring(f'<model name="wall{i}"><static>true</static><pose>{x} {y} 1 0 0 0</pose><link name="wall"><collision name="c">{g}</collision><visual name="v">{g}</visual></link></model>'))
m=E.parse('/opt/ros/humble/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf').find('model')
m.find('pose').text='0 -8.5 0.02 0 0 0'
m.append(E.fromstring("""<plugin name="truth" filename="libgazebo_ros_p3d.so"><ros><remapping>odom:=ground_truth</remapping></ros><body_name>base_footprint</body_name><frame_name>world</frame_name><update_rate>50</update_rate><gaussian_noise>0</gaussian_noise></plugin>"""))
w.append(m)
Path('ws/src/loop_lab/worlds/A.world').write_text('<sdf version="1.6">'+E.tostring(w,encoding='unicode')+'</sdf>')
