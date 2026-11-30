#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Estimate an unoriented rod axis on the sensor's XY plane."""

import math

import numpy as np
import rospy
from geometry_msgs.msg import Pose, PoseStamped
from std_msgs.msg import Float64MultiArray


def estimate_pose(pressure, cell_size_x, cell_size_y, pressure_threshold):
    # Cell centers are in meters, with (row 0, column 0) at the origin.
    # Increasing columns point along +X; increasing rows point along +Y.
    rows, cols = np.indices(pressure.shape)
    points = np.column_stack((cols.ravel() * cell_size_x,
                              rows.ravel() * cell_size_y))
    if not np.all(np.isfinite(pressure)):
        raise ValueError('pressure contains NaN or infinity')
    # Ignore negative pressure and values at or below the threshold.
    # Use the remaining pressures as weights without subtracting the threshold.
    weights = np.where(pressure > pressure_threshold, pressure, 0.0).ravel()
    peak = weights.max()
    if peak <= 0.0:
        raise ValueError('no pressure above threshold')
    weights /= peak  # Avoid overflow when summing large pressures.
    weights /= weights.sum()

    # 1. The center of pressure is the pressure-weighted mean cell position.
    center = np.sum(points * weights[:, None], axis=0)
    centered = points - center
    # 2. A weighted 2x2 covariance matrix describes the spread about this center.
    covariance = np.dot((centered * weights[:, None]).T, centered)
    # 3. The eigenvector with the largest eigenvalue gives the direction of
    # greatest spread: the rod axis. The line through the center in this
    # direction minimizes the pressure-weighted sum of squared perpendicular
    # distances from cells to the line. It always passes through the center.
    values, vectors = np.linalg.eigh(covariance)
    if values[1] <= 0.0 or values[1] - values[0] <= 1e-6 * values[1]:
        raise ValueError('pressure distribution has no unique rod direction')
    axis = vectors[:, 1]
    # Pressure cannot distinguish the two ends, so choose yaw in [0, pi).
    # A jump of nearly 180 degrees at this boundary represents the same axis.
    yaw = math.atan2(axis[1], axis[0]) % math.pi
    pose = Pose()
    pose.position.x = float(center[0])
    pose.position.y = float(center[1])
    pose.position.z = 0.0
    # Align the Pose X axis with the rod; Z is the surface normal (zero roll/pitch).
    pose.orientation.z = math.sin(yaw / 2.0)
    pose.orientation.w = math.cos(yaw / 2.0)
    return pose


class PressureRodPose(object):
    def __init__(self):
        # Row-major matrix dimensions used only when layout.dim is empty.
        self.rows = int(rospy.get_param('~rows', 0))
        self.cols = int(rospy.get_param('~cols', 0))
        # Set these to the actual cell center spacing; the default is 1 mm.
        self.cell_size_x = float(rospy.get_param('~cell_size_x', 0.001))
        self.cell_size_y = float(rospy.get_param('~cell_size_y', 0.001))
        self.threshold = float(rospy.get_param('~pressure_threshold', 0.0))
        if (not all(np.isfinite(v) for v in
                    (self.cell_size_x, self.cell_size_y, self.threshold))
                or self.cell_size_x <= 0 or self.cell_size_y <= 0
                or self.threshold < 0):
            raise ValueError('cell sizes must be positive and threshold nonnegative; '
                             'all must be finite')
        self.pub = rospy.Publisher('~output', PoseStamped, queue_size=1)
        self.sub = rospy.Subscriber('~input', Float64MultiArray,
                                    self._cb, queue_size=1)

    def _cb(self, msg):
        stamp = rospy.Time.now()
        try:
            dims = msg.layout.dim
            if len(dims) == 2:
                rows, cols = dims[0].size, dims[1].size
                # In ROS MultiArray, dim[1].stride is the spacing between rows.
                row_stride = dims[1].stride
                if row_stride < cols:
                    raise ValueError('layout row stride is smaller than columns')
            elif not dims:
                rows, cols = self.rows, self.cols
                row_stride = cols
            else:
                raise ValueError('expected a two-dimensional layout')
            if rows <= 0 or cols <= 0:
                raise ValueError('set layout.dim or positive ~rows and ~cols')
            offset = msg.layout.data_offset
            end = offset + (rows - 1) * row_stride + cols
            if end > len(msg.data):
                raise ValueError('data is shorter than the specified matrix')
            pressure = np.asarray([
                msg.data[offset + r * row_stride:offset + r * row_stride + cols]
                for r in range(rows)], dtype=float)
            pose = estimate_pose(pressure, self.cell_size_x,
                                 self.cell_size_y, self.threshold)
        except (ValueError, np.linalg.LinAlgError) as exc:
            # Skip absent, single-point, or isotropic contacts: yaw is undefined.
            rospy.logwarn_throttle(5.0, 'Cannot estimate rod pose: %s' % exc)
            return
        # Stamp the callback arrival time, before any pressure processing.
        output = PoseStamped()
        output.header.stamp = stamp
        output.pose = pose
        self.pub.publish(output)


if __name__ == '__main__':
    rospy.init_node('pressure_rod_pose')
    node = PressureRodPose()
    rospy.spin()
