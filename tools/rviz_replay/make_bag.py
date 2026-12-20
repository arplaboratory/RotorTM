#!/usr/bin/env python3
"""Package the recorded flight for ROS Noetic without MATLAB or a ROS master."""
import json
import math
from pathlib import Path

import rosbag
import rospy
from geometry_msgs.msg import Point, Quaternion, Vector3
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

ROOT = Path(__file__).resolve().parent
RED = (1., .12, .1, 1.)
PURPLE = (.64, .32, .97, 1.)


def marker(ns, index, kind, pos, scale, color):
    m = Marker(ns=ns, id=index, type=kind)
    m.header.frame_id = "simulator"
    m.pose.position = Point(*pos)
    m.pose.orientation.w = 1.
    m.scale = Vector3(*scale)
    m.color = ColorRGBA(*color)
    return m


def line(ns, color, points, width=.015):
    m = marker(ns, 0, Marker.LINE_STRIP, (0, 0, 0), (width, 0, 0), color)
    m.points = points
    return m


def aircraft():
    # Local geometry in metres. All components use the recorded body pose.
    orange = (1., .53, .06, 1.)
    silver = (.76, .88, .98, 1.)
    parts = [
        (marker("quad", 0, Marker.CUBE, (0,)*3, (.085, .060, .04), orange), (0., 0., 0.)),
        (marker("arms", 0, Marker.CUBE, (0,)*3, (.18, .012, .012), silver), (0., 0., 0.)),
        (marker("arms", 1, Marker.CUBE, (0,)*3, (.012, .18, .012), silver), (0., 0., 0.)),
    ]
    for i, (x, y) in enumerate(((.09, 0.), (0., .09), (-.09, 0.), (0., -.09))):
        rotor = marker("rotors", i, Marker.CYLINDER, (0,)*3, (.086, .086, .009),
                       orange if i == 0 else silver)
        parts.append((rotor, (x, y, .014)))
    return parts


def position_aircraft(parts, row):
    x, y, z, w = row[7:11]
    orientation = Quaternion(x, y, z, w)
    for part, (a, b, c) in parts:
        # Rotate a body offset with the unit quaternion, then translate it.
        u, v, t = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
        part.pose.position = Point(row[4]+a+w*u+y*t-z*v,
                                   row[5]+b+w*v+z*u-x*t,
                                   row[6]+c+w*t+x*v-y*u)
        part.pose.orientation = orientation


def make_bag(folder):
    flight = json.loads((folder / "flight.json").read_text())
    rows = flight["samples"]
    if len(rows) < 2 or any(len(row) != 14 or not all(map(math.isfinite, row)) for row in rows):
        raise ValueError("Invalid flight samples")
    if any(a[0] >= b[0] for a, b in zip(rows, rows[1:])):
        raise ValueError("Expected strictly increasing timestamps")
    scene = [marker("ground", 0, Marker.CUBE, (0, 0, -.01), (40, 40, .02), (.28, .30, .34, 1.))]
    for i, box in enumerate(flight["obstacles"]):
        scene.append(marker("obstacles", i, Marker.CUBE, box[:3], box[3:], (.26, .67, .85, .48)))
    scene.append(marker("goal", 0, Marker.SPHERE, flight["goal"], (.09,)*3, (1., .12, .64, 1.)))
    ref = line("polyfly_reference", PURPLE, [Point(*r[11:14]) for r in rows])
    trail = line("actual", RED, [])
    parts = aircraft()
    scene.extend(m for m, _ in parts)
    load = marker("load", 0, Marker.SPHERE, (0, 0, 0), (.1,)*3, (1., .74, .13, 1.))
    cable = line("cable", (.94, .97, 1., 1.), [], .011)
    output = folder / "flight.bag"
    with rosbag.Bag(str(output), "w", compression="bz2") as bag:
        for k, row in enumerate(rows):
            stamp = rospy.Time.from_sec(1. + row[0])
            load.pose.position = Point(*row[1:4])
            position_aircraft(parts, row)
            cable.points = [load.pose.position, parts[0][0].pose.position]
            trail.points.append(load.pose.position)
            # Repeat the scene for late RViz subscribers and seeking.
            if k % 20 == 0:
                bag.write("/polyfly/reference", ref, stamp)
            bag.write("/system/marker", MarkerArray(scene + [load, cable]), stamp)
            if k:
                bag.write("/payload/path", trail, stamp)
    print(f"Recorded {len(rows)} poses over {rows[-1][0]:.2f} s in {output}")


if __name__ == "__main__":
    make_bag(ROOT)
