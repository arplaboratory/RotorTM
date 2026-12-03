#!/usr/bin/env python3
"""RViz with a fixed, metric depth preview for the PolyFly Workbench."""

import argparse
import sys

import numpy as np
import rospy
from python_qt_binding import QtCore, QtGui, QtWidgets
from rviz import bindings as rviz
from sensor_msgs.msg import Image
from std_msgs.msg import Header

DISPLAY_MIN = 0.10
DISPLAY_MAX = 3.0
NO_RETURN = (15, 20, 29)
COLORS = [
    (250, 69, 30), (255, 192, 47), (59, 206, 145),
    (45, 125, 226), (67, 61, 157),
]
DEPTH_TOPIC = "/polyfly/depth"


def colorize(depth):
    """Map fixed distances to RGB and mark invalid samples separately."""
    valid = np.isfinite(depth)
    rgb = np.empty(depth.shape + (3,), dtype=np.uint8)
    rgb[:] = NO_RETURN
    depths = depth[valid]
    return_valid = np.clip((depths - DISPLAY_MIN) / (DISPLAY_MAX - DISPLAY_MIN), 0, 1)
    stops = np.linspace(0, 1, len(COLORS))
    for channel, values in enumerate(zip(*COLORS)):
        rgb[:, :, channel][valid] = np.rint(np.interp(return_valid, stops, values))
    return rgb


class DepthPanel(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(280, 225)
        self._incoming = None
        self._displayed = None
        self._painted = None
        self._image = None
        self._center = None
        self._rendered = rospy.Publisher(DEPTH_TOPIC + "/rendered", Header, queue_size=1)
        self._preview = rospy.Publisher(DEPTH_TOPIC + "/preview", Image, queue_size=1)
        self._subscriber = rospy.Subscriber(
            DEPTH_TOPIC + "/image", Image, self._receive, queue_size=1, buff_size=524288
        )
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._update_frame)
        self._timer.start(25)

    def _receive(self, message):
        # rospy callbacks run outside the Qt thread. Keep only the newest frame.
        self._incoming = message

    def _update_frame(self):
        message = self._incoming
        if message is None or message is self._displayed:
            return
        if (message.encoding != "32FC1" or message.width == 0 or message.height == 0
                or message.step < message.width * 4
                or len(message.data) < message.step * message.height):
            rospy.logwarn_throttle(5, "Depth Camera requires a valid 32FC1 image.")
            return
        depth = np.ndarray(
            (message.height, message.width), dtype=">f4" if message.is_bigendian else "<f4",
            buffer=message.data, strides=(message.step, 4),
        )
        rgb = colorize(depth)
        self._image = QtGui.QImage(
            rgb.data, message.width, message.height, rgb.strides[0], QtGui.QImage.Format_RGB888
        ).copy()
        self._center = depth[message.height // 2, message.width // 2]
        self._displayed = message
        if self._preview.get_num_connections():
            self._preview.publish(Image(
                header=message.header, height=message.height, width=message.width,
                encoding="rgb8", is_bigendian=0, step=rgb.strides[0], data=rgb.tobytes(),
            ))
        self.update()

    def paintEvent(self, event):
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), QtGui.QColor(*NO_RETURN))
        painter.setPen(QtGui.QColor("#eef3f8"))
        if self._image is None:
            painter.drawText(self.rect(), QtCore.Qt.AlignCenter, "Waiting for first depth frame")
            return

        margin = 12
        available = self.rect().adjusted(margin, 8, -margin, -72)
        size = self._image.size().scaled(available.size(), QtCore.Qt.KeepAspectRatio)
        target = QtCore.QRect(QtCore.QPoint(0, 0), size)
        target.moveCenter(available.center())
        if target.isEmpty():
            return
        painter.drawImage(target, self._image)
        center = target.center()
        for stroke, width in (("#15202b", 3), ("#ffffff", 1)):
            painter.setPen(QtGui.QPen(QtGui.QColor(stroke), width))
            painter.drawLine(center.x() - 6, center.y(), center.x() + 6, center.y())
            painter.drawLine(center.x(), center.y() - 6, center.x(), center.y() + 6)

        bar = QtCore.QRect(margin, self.height() - 43, self.width() - 2*margin, 9)
        gradient = QtGui.QLinearGradient(bar.left(), 0, bar.right(), 0)
        for index, color in enumerate(COLORS):
            gradient.setColorAt(index / (len(COLORS) - 1), QtGui.QColor(*color))
        painter.fillRect(bar, gradient)
        painter.setPen(QtGui.QColor("#eef3f8"))
        reading = "No return" if not np.isfinite(self._center) else "{:.2f} m".format(self._center)
        painter.drawText(margin, bar.top() - 9, "Center   " + reading)
        for value, label in ((DISPLAY_MIN, "0.10"), (1, "1"), (2, "2"), (DISPLAY_MAX, "3+ m")):
            offset = (value - DISPLAY_MIN) / (DISPLAY_MAX - DISPLAY_MIN)
            x = bar.left() + round(offset * bar.width())
            label_width = painter.fontMetrics().horizontalAdvance(label)
            x = max(bar.left(), min(x - label_width // 2, bar.right() - label_width))
            painter.drawText(x, bar.bottom() + 17, label)
        painter.end()

        message = self._displayed
        if self._painted is not message:
            self._painted = message
            self._rendered.publish(message.header)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("config")
    args = parser.parse_args(rospy.myargv()[1:])
    app = QtWidgets.QApplication([sys.argv[0]])
    frame = rviz.VisualizationFrame()
    frame.setSplashPath("")
    frame.initialize(args.config)
    frame.setWindowTitle("RotorTM PolyFly - RViz")
    rospy.init_node("polyfly_rviz", disable_signals=True)
    panel = DepthPanel()
    dock = QtWidgets.QDockWidget("Depth Camera", frame)
    dock.setObjectName("Depth Camera")
    dock.setFeatures(QtWidgets.QDockWidget.NoDockWidgetFeatures)
    dock.setAllowedAreas(QtCore.Qt.LeftDockWidgetArea)
    dock.setWidget(panel)
    frame.addDockWidget(QtCore.Qt.LeftDockWidgetArea, dock, QtCore.Qt.Vertical)
    frame.resizeDocks([dock], [310], QtCore.Qt.Vertical)
    frame.show()
    app.aboutToQuit.connect(lambda: rospy.signal_shutdown("RViz closed"))
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
