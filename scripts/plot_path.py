#!/usr/bin/env python3
"""Live plot of the IRIS path from /iris/dynamics/odometry: XY track and depth over time.

Parameters
  sample_period  [s, sim time]  keep one odometry sample per period (default 0.1 -> 10 Hz)
  max_points                    oldest samples are dropped beyond this (default 200000,
                                ~5.5 h at 10 Hz, ~6 MB)
  save_file                     .npz written on exit and every save_period ('' = never)
  save_period    [s, wall]      periodic save interval (default 60, 0 = only on exit)
"""

import os
import signal
import threading
from collections import deque

import matplotlib
if 'MPLBACKEND' not in os.environ:
    matplotlib.use('TkAgg')   # must be chosen before pyplot is imported
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from nav_msgs.msg import Odometry


class PathPlotter(Node):
    def __init__(self):
        super().__init__('plot_path')
        self.sample_period = self.declare_parameter('sample_period', 0.1).value
        max_points = self.declare_parameter('max_points', 200000).value
        self.save_file = self.declare_parameter('save_file', 'robot_path_data.npz').value
        save_period = self.declare_parameter('save_period', 60.0).value

        # (t, x, y, z) rows, written by the ROS thread, read by the plot/save code
        self.samples = deque(maxlen=max_points)
        self.lock = threading.Lock()
        self.last_t = None

        self.create_subscription(Odometry, '/iris/dynamics/odometry', self.odometry_callback, 10)
        if self.save_file and save_period > 0:
            self.create_timer(save_period, self.save_data)

        self.fig_xy, self.ax_xy = plt.subplots()
        self.ax_xy.set_xlabel('X (N) [m]')
        self.ax_xy.set_ylabel('Y (E) [m]')
        self.ax_xy.set_title('Robot Path (XY Projection)')
        self.ax_xy.set_aspect('equal', adjustable='datalim')
        (self.line_xy,) = self.ax_xy.plot([], [], 'g')

        self.fig_z, self.ax_z = plt.subplots()
        self.ax_z.set_xlabel('Time [s]')
        self.ax_z.set_ylabel('Depth [m]')
        self.ax_z.set_title('Depth')
        self.ax_z.invert_yaxis()
        (self.line_z,) = self.ax_z.plot([], [], 'b')

    def odometry_callback(self, msg):
        # Simulation time from the message, so the plot is right at any real-time factor
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_t is not None and t - self.last_t < self.sample_period:
            return
        self.last_t = t
        p = msg.pose.pose.position
        with self.lock:
            self.samples.append((t, p.x, p.y, p.z))

    def snapshot(self):
        with self.lock:
            return np.array(self.samples, dtype=float).reshape(-1, 4)

    def save_data(self):
        if not self.save_file:
            return
        d = self.snapshot()
        if len(d) == 0:
            return
        np.savez(self.save_file, timestamps=d[:, 0], x=d[:, 1], y=d[:, 2], z=d[:, 3])

    def update_plot(self, _frame):
        if not rclpy.ok():
            # Ctrl-C / SIGTERM: rclpy's handler shut ROS down, now let plt.show() return
            plt.close('all')
            return []
        d = self.snapshot()
        if len(d) == 0:
            return []
        self.line_xy.set_data(d[:, 1], d[:, 2])
        self.line_z.set_data(d[:, 0] - d[0, 0], d[:, 3])
        for ax in (self.ax_xy, self.ax_z):
            ax.relim()
            ax.autoscale_view()
        self.fig_z.canvas.draw_idle()   # the animation redraws fig_xy itself
        return []


def main(args=None):
    # Handle Ctrl-C / SIGTERM here rather than in rclpy: while Tk's main loop owns the main
    # thread rclpy's handler never ends the program. This one runs on the next animation
    # tick, shuts ROS down, and update_plot() then closes the windows.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: rclpy.try_shutdown())
    plotter = PathPlotter()

    # One animation refreshes both figures
    ani = FuncAnimation(plotter.fig_xy, plotter.update_plot, interval=200,
                        cache_frame_data=False)

    def spin():
        try:
            rclpy.spin(plotter)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass

    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()
    try:
        plt.show()   # blocks until the windows are closed (by the user or a signal)
    finally:
        del ani
        plotter.save_data()
        plotter.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
