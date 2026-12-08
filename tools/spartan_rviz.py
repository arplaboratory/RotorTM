#!/usr/bin/env python3
"""Publish the Windows Workbench's Spartan flight to the existing WSL RViz."""
import json
import struct
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Point, Quaternion, TransformStamped
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


def read_exact(stream, size):
    data = stream.read(size)
    if len(data) != size:
        raise EOFError("Incomplete Spartan frame")
    return data


def marker(namespace, kind, color, scale, stamp, index=0):
    m = Marker(header=Header(frame_id="simulator", stamp=stamp),
               ns=namespace, id=index, type=kind, action=Marker.ADD)
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = scale
    m.color.r, m.color.g, m.color.b, m.color.a = color
    return m


def as_points(values):
    return [Point(*xyz) for xyz in values]


def path_marker(namespace, points, color, stamp, width=.018, kind=Marker.LINE_STRIP):
    m = marker(namespace, kind, color, (width, width, width), stamp)
    m.points = as_points(points)
    return m


def box(namespace, center, size, color, stamp, index=0):
    m = marker(namespace, Marker.CUBE, color, size, stamp, index)
    m.pose.position = Point(*center)
    return m


def quat(wxyz):
    w, x, y, z = wxyz
    return Quaternion(x, y, z, w)


def reply(**fields):
    print(json.dumps(fields), flush=True)


def main():
    rospy.init_node("spartan_workbench", anonymous=True, disable_signals=True, log_level=rospy.ERROR)
    camera = rospy.Publisher("/polyfly/depth/image", Image, queue_size=2)
    camera_info = rospy.Publisher("/polyfly/depth/camera_info", CameraInfo, queue_size=2)
    scene_pub = rospy.Publisher("/system/marker", MarkerArray, queue_size=2, latch=True)
    baseline_pub = rospy.Publisher("/polyfly/reference", Marker, queue_size=1, latch=True)
    payload_pub = rospy.Publisher("/spartan/reference", Marker, queue_size=2, latch=True)
    quad_pub = rospy.Publisher("/spartan/quad_reference", Marker, queue_size=2, latch=True)
    actual_pub = rospy.Publisher("/payload/path", Marker, queue_size=2, latch=True)
    tf = TransformBroadcaster()
    received = set()
    paint_event = threading.Event()

    def painted(msg):
        if msg.frame_id == calibration.get("frame_id"):
            received.add(msg.stamp.to_nsec())
            paint_event.set()

    calibration = {}
    subscriber = rospy.Subscriber("/polyfly/depth/rendered", Header, painted, queue_size=4)
    stream = sys.stdin.buffer
    static = []
    previous_depth = None
    depth_changes = 0
    frames = 0
    reply(ready=True)
    while size := stream.read(4):
        packet = json.loads(read_exact(stream, struct.unpack("<I", size)[0]))
        kind = packet["kind"]
        stamp = rospy.Time.now()
        if kind == "scene":
            calibration = packet["camera"]
            colors = packet["style"]
            received.clear()
            previous_depth = None
            depth_changes = 0
            frames = 0
            obstacles = packet["obstacles"]
            if isinstance(obstacles, dict):
                obstacles = [obstacles]
            static = [box("polyfly_obstacle", item["center"], item["size"],
                          (.3, .65, .8, .5), stamp, k + 1)
                      for k, item in enumerate(obstacles)]
            ground = packet["ground"]
            static.append(box("polyfly_ground", ground["center"], ground["size"],
                              (.4, .4, .4, 1.), stamp))
            for ns, rgb in (("start", (1., 0., 0., 1.)), ("goal", (.85, .1, .65, 1.))):
                point = marker("spartan_" + ns, Marker.SPHERE, rgb, (.1, .1, .1), stamp)
                point.pose.position = Point(*packet[ns])
                static.append(point)
            guide = packet["guide"]
            if guide:
                static.append(path_marker("input_guide", guide, (*colors['guide'], 1.), stamp))
            if packet["baseline"]:
                baseline_pub.publish(path_marker("polyfly_reference", packet["baseline"],
                                                 (*colors['reference'], 1.), stamp, width=.029))
            else:
                baseline_pub.publish(Marker(header=Header(frame_id="simulator"), action=Marker.DELETEALL))
            for publisher in (payload_pub, quad_pub, actual_pub):
                publisher.publish(Marker(header=Header(frame_id="simulator"), action=Marker.DELETEALL))
            scene_pub.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL), *static]))
            continue
        if kind == "paths":
            actual_pub.publish(path_marker("actual_path", packet["actual"],
                                           (*colors["actual"], 1.), stamp))
            points = packet["reference"]
            if points:
                payload_pub.publish(path_marker("spartan_reference", points, (*colors["spartan"], 1.),
                                                stamp, kind=Marker.LINE_LIST))
            else:
                payload_pub.publish(Marker(header=Header(frame_id="simulator"), ns="spartan_reference",
                                           action=Marker.DELETE))
            continue
        if kind == "finish":
            time.sleep(.15)
            reply(frames=frames, painted=len(received), depth_changes=depth_changes)
            continue

        height, width = calibration["height"], calibration["width"]
        data = read_exact(stream, height * width * 4)
        if previous_depth is not None and data != previous_depth:
            depth_changes += 1
        previous_depth = data
        frames += 1
        payload, quad = packet["payload"], packet["quad"]
        mesh_resource = packet["mesh"]
        quad_marker = marker("spartan_vehicle", Marker.MESH_RESOURCE if mesh_resource else Marker.CUBE,
                             (.9, .08, .08, 1.), (.5, .5, .5) if mesh_resource else (.22,.22,.07), stamp)
        quad_marker.mesh_resource = mesh_resource
        quad_marker.pose.position = Point(*quad)
        quad_marker.pose.orientation = quat(packet["body_orientation"])
        load_marker = marker("spartan_payload", Marker.SPHERE, (.745, .812, .941, 1.),
                             (.1, .1, .1), stamp)
        load_marker.pose.position = Point(*payload)
        cable = path_marker("spartan_cable", [payload, quad], (.64, .6, .6, 1.), stamp)
        scene_pub.publish(MarkerArray(markers=[*static, quad_marker, load_marker, cable]))
        header = Header(frame_id=calibration["frame_id"], stamp=stamp)
        transform = TransformStamped(header=Header(frame_id="simulator", stamp=stamp),
                                     child_frame_id=header.frame_id)
        (transform.transform.translation.x, transform.transform.translation.y,
         transform.transform.translation.z) = packet["camera_position"]
        transform.transform.rotation = quat(packet["camera_orientation"])
        f, cx, cy = calibration["f"], calibration["cx"], calibration["cy"]
        info = CameraInfo(header=header, height=height, width=width, distortion_model="plumb_bob",
                          D=[0.] * 5, K=[f,0,cx,0,f,cy,0,0,1],
                          R=[1,0,0,0,1,0,0,0,1], P=[f,0,cx,0,0,f,cy,0,0,0,1,0])
        image = Image(header=header, height=height, width=width, encoding="32FC1",
                      is_bigendian=0, step=width * 4, data=data)
        attempts = 24 if packet["wait"] else 1
        for _ in range(attempts):
            tf.sendTransform(transform)
            camera_info.publish(info)
            camera.publish(image)
            if packet["wait"]:
                paint_event.wait(.5)
                paint_event.clear()
                if stamp.to_nsec() in received:
                    reply(initial_rendered=True)
                    break
        else:
            if packet["wait"]:
                reply(initial_rendered=False)


if __name__ == "__main__":
    main()
