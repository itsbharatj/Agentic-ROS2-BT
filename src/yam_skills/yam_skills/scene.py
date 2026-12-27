"""The planner's collision scene, from the known cell layout. The box follows the last place_at target."""
import math

from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from shape_msgs.msg import SolidPrimitive

CUBE = 0.04
TIPS = ['tip_left', 'tip_right', 'gripper', 'tcp']


def _box(size, xyz):
    p = Pose()
    p.position.x, p.position.y, p.position.z = map(float, xyz)
    p.orientation.w = 1.0
    return SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size]), p


def _object(name, parts, frame='world', pose=(0.0, 0.0, 0.0)):
    o = CollisionObject(id=name, operation=CollisionObject.ADD)
    o.header.frame_id = frame
    o.pose.position.x, o.pose.position.y = float(pose[0]), float(pose[1])
    o.pose.orientation.z, o.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
    for size, xyz in parts:
        s, p = _box(size, xyz)
        o.primitives.append(s)
        o.primitive_poses.append(p)
    return o


def cell_objects():
    """Table and enclosure; the same numbers as yam_sim/worlds/yam_cell.sdf."""
    x0, x1, y0, y1, h = -0.31, 0.75, -0.56, 0.60, 1.08
    cx, cy, lx, ly = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    posts = [((0.03, 0.03, h), (x, y, h / 2)) for x in (x0, x1) for y in (y0, y1)]
    walls = [((lx, 0.01, h), (cx, y0, h / 2)), ((lx, 0.01, h), (cx, y1, h / 2)),
             ((0.01, ly, h), (x0, cy, h / 2)), ((lx, ly, 0.03), (cx, cy, h + 0.015))]
    # the top sits 1 mm low so that the bolted base does not count as a collision
    return [_object('table', [((1.10, 1.20, 0.05), (0.22, 0.02, -0.026))]), _object('enclosure', posts + walls)]


def box_object(x, y, yaw, name='box'):
    a, t, h = 0.18, 0.005, 0.08
    o = a / 2 + t / 2
    return _object(name, [((t, a + 2 * t, h), (o, 0, h / 2)), ((t, a + 2 * t, h), (-o, 0, h / 2)),
                           ((a, t, h), (0, o, h / 2)), ((a, t, h), (0, -o, h / 2)),
                           ((a, 0.10, 0.034), (0, 0, 0.017))], pose=(x, y, yaw))


def world_scene(objects):
    s = PlanningScene(is_diff=True)
    s.robot_state.is_diff = True
    s.world.collision_objects = objects
    return s


def _hand(obj):
    s = PlanningScene(is_diff=True)
    s.robot_state.is_diff = True
    s.robot_state.attached_collision_objects = [AttachedCollisionObject(link_name='tcp', touch_links=TIPS, object=obj)]
    return s


def held_scene(below_tcp):
    """Attach a cube to the planner's model of the hand; below_tcp is how far its centre is below the fingertip point."""
    return _hand(_object('held_cube', [((CUBE, CUBE, CUBE), (0, 0, below_tcp))], frame='tcp'))


def release_scenes():
    """Detach it (MoveIt then leaves it in the world), and delete it from the world."""
    gone = CollisionObject(id='held_cube', operation=CollisionObject.REMOVE)
    return [_hand(gone), world_scene([gone])]
