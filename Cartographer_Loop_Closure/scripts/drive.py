import rclpy, math, time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
n=rclpy.create_node('lap_driver')
p=n.create_publisher(Twist,'cmd_vel',10)
def check():
    assert {'gazebo','truth','turtlebot3_diff_drive'}<=set(n.get_node_names())
    assert sorted(e.node_name for e in n.get_subscriptions_info_by_topic('/cmd_vel'))==['rosbag2_recorder','turtlebot3_diff_drive']
goals=iter([(8.5,-8.5),(8.5,8.5),(-8.5,8.5),(-8.5,-8.5),(4,-8.5)])
goal=next(goals)
start=end=None
done=False
def step(m):
    global start,end,goal,done,last
    last=time.monotonic()
    t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    if start is None: start=t
    assert t-start<460
    q=m.pose.pose.orientation; b=m.pose.pose.position
    v=Twist()
    if goal and t-start>3:
        x,y=goal[0]-b.x,goal[1]-b.y
        d=math.hypot(x,y)
        a=math.remainder(math.atan2(y,x)-2*math.atan2(q.z,q.w),2*math.pi)
        if d<.075:
            print(t-start,b.x,b.y,flush=True)
            goal=next(goals,None)
            if not goal: end=t
        else:
            v.angular.z=max(-.55,min(.55,2*a))
            if abs(a)<.18: v.linear.x=min(.2,d)
    p.publish(v)
    done=end is not None and t-end>4
n.create_subscription(Odometry,'ground_truth',step,qos_profile_sensor_data)
time.sleep(2)
check()
last=time.monotonic()
try:
    while not done:
        rclpy.spin_once(n,timeout_sec=.5)
        assert time.monotonic()-last<2
finally:
    for _ in range(5): p.publish(Twist());time.sleep(.04)
