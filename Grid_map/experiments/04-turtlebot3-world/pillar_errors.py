"""Run from 03-autonomous-exploration with trace.so built. Open error.rviz."""
import sys
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / '03-autonomous-exploration'))
from measure import AXIS, evaluation_cells, grids, histories, target

WHITE = (1., 1., 1.)
scene = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])


def marker(kind, rgb, size=1.):
    m = Marker()
    m.header.frame_id = 'map'
    m.id = len(scene.markers)
    m.type = kind
    m.pose.orientation.w = 1.
    m.scale.x = m.scale.y = m.scale.z = size
    m.color.r, m.color.g, m.color.b = rgb
    m.color.a = 1.
    scene.markers.append(m)
    return m


def label(x, y, text, size, color=WHITE):
    m = marker(Marker.TEXT_VIEW_FACING, color, size)
    m.pose.position = Point(x=x, y=y, z=.02)
    m.text = text


def outline(vertices, dx, z, width, color):
    m = marker(Marker.LINE_STRIP, color, width)
    m.points = [Point(x=float(x+dx), y=float(y), z=z)
                for x, y in [*vertices, vertices[0]]]


def area(mask, dx, color):
    # Merge consecutive 2 mm samples on each row into flat RViz triangles.
    m = marker(Marker.TRIANGLE_LIST, color)
    for y, row in zip(axis, mask):
        edges = np.flatnonzero(np.diff(row, prepend=False, append=False))
        for a, b in edges.reshape(-1, 2):
            left = dx + axis[a] - .001
            right = dx + axis[b-1] + .001
            for u, v in [(left,-1), (right,-1), (right,1),
                         (left,-1), (right,1), (left,1)]:
                m.points.append(Point(x=float(u), y=float(y+v*.001)))


cm = int(sys.argv[1])
start = {20: 0, 10: 2}[cm]
saved = histories(Path('runs/1_1.npz'))
# Lower-left 1.10 m square, translated to the pillar centre for display.
axis = AXIS[:550] + 1.1
truth = target(0)[:550, :550]
for k, dx, name in [(start, -.42, 'Square'), (start+1, .42, 'Hex')]:
    grid = grids()[k]
    ids = evaluation_cells(k)[:550, :550]
    states = saved[f'arr_{k}'][-1]
    pred = states[ids] == 100
    fp, fn = pred & ~truth, truth & ~pred
    area(pred & truth, dx, (.12, .72, .65))
    area(fp, dx, (1., .46, .22))
    area(fn, dx, (.32, .57, 1.))
    for i in np.unique(ids[pred]):
        outline(grid.centers[i] + 1.1 + grid.vertices, dx, .005, .002,
                (.06, .1, .16))
    angles = np.arange(180)*np.pi/90
    outline(.15*np.column_stack((np.cos(angles), np.sin(angles))),
            dx, .01, .004, WHITE)
    label(dx, .41, f'{name}   /   {cm} cm', .052)
    label(dx, -.385, f'FP {fp.sum()*.04:.2f}    FN {fn.sum()*.04:.2f}', .034)
    label(dx, -.45, f'Error  {(fp | fn).sum()*.04:.2f} cm^2', .039)
    print(name, axis[np.any(pred,axis=0)][[0,-1]], axis[np.any(pred,axis=1)][[0,-1]], flush=True)

rclpy.init()
node = rclpy.create_node('pillar_errors')
pub = node.create_publisher(MarkerArray, '/pillar_errors', 1)
node.create_timer(1., lambda: pub.publish(scene))
rclpy.spin(node)
