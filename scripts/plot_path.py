#!/usr/bin/env python3
"""Live plot of the IRIS path from /iris/dynamics/odometry: XY track and depth over time.

Parameters
  sample_period  [s, sim time]  keep one odometry sample per period (default 0.1 -> 10 Hz)
  max_points                    oldest samples are dropped beyond this (default 200000,
                                ~5.5 h at 10 Hz, ~6 MB)
  save_file                     .npz written on exit and every save_period ('' = never)
  save_period    [s, wall]      periodic save interval (default 60, 0 = only on exit)
  plot                          show the windows (default true). With no display, or with
                                plot:=false, it only records and saves - useful headless.
"""

import os
import signal
import threading
from collections import deque

import matplotlib
if 'MPLBACKEND' not in os.environ:
    # No DISPLAY/WAYLAND_DISPLAY means headless: TkAgg would raise on import.
    _headless = not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))
    matplotlib.use('Agg' if _headless else 'TkAgg')   # before pyplot is imported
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

        self.plot = self.declare_parameter('plot', True).value and matplotlib.get_backend() != 'Agg'
        if not self.plot:
            self.get_logger().info('plot=false: recording and saving only')
            return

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
    # With windows open, Tk owns the main thread and rclpy's own handler never runs, so
    # shut ROS down here and let update_plot() close the figures. Headless there is no Tk
    # loop, so a flag is enough and avoids shutting down mid-spin.
    stop = threading.Event()
    plotter = PathPlotter()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: (rclpy.try_shutdown(), stop.set()))


    def spin():
        try:
            rclpy.spin(plotter)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass

    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()
    try:
        if plotter.plot:
            # One animation refreshes both figures
            ani = FuncAnimation(plotter.fig_xy, plotter.update_plot, interval=200,
                                cache_frame_data=False)
            # update_plot() closes the figures once ROS is shut down, which makes show()
            # return; the signal handler above is what shuts ROS down.
            plt.show()
            del ani
        else:
            # Headless: no windows to close, so wait for the signal. Event.wait() yields
            # to the signal handler; then shut down and let the spin thread finish.
            while not stop.is_set():
                stop.wait(0.2)
            rclpy.try_shutdown()
            spin_thread.join(timeout=2.0)
    finally:
        plotter.save_data()
        plotter.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
