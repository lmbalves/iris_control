#!/usr/bin/env python3
"""Live plot of the IRIS path from /iris/dynamics/odometry: XY track and depth over time.

With tag_range_estimator running, the estimated tag is drawn too: vehicle position (ground
truth) + /iris/tag_rel, so it shows the error of the vehicle->tag vector without the
estimator's dead-reckoning drift. Only while /iris/tag_converged is true: before that tag_rel
points at a virtual tag. The .npz holds it as tag_x, tag_y, tag_z (NaN = no estimate).

Parameters
  sample_period  [s, sim time]  keep one odometry sample per period (default 0.1 -> 10 Hz)
  max_points                    oldest samples are dropped beyond this (default 200000,
                                ~5.5 h at 10 Hz, ~6 MB)
  save_file                     .npz written on exit and every save_period ('' = never)
  save_period    [s, wall]      periodic save interval (default 60, 0 = only on exit)
  tag_true       [m, NED]       true tag position x, y, z, drawn as a reference and saved
                                (default NaN = unknown)
  plot                          show the windows (default true). With no display, or with
                                plot:=false, it only records and saves - useful headless.
"""

import os
import signal
import threading
import time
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
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

TAG_TIMEOUT = 0.5   # [s, wall] tag_rel older than this is not plotted (it comes at 20 Hz)


class PathPlotter(Node):
    def __init__(self):
        super().__init__('plot_path')
        self.sample_period = self.declare_parameter('sample_period', 0.1).value
        max_points = self.declare_parameter('max_points', 200000).value
        self.save_file = self.declare_parameter('save_file', 'robot_path_data.npz').value
        save_period = self.declare_parameter('save_period', 60.0).value

        self.tag_true = np.array(self.declare_parameter('tag_true', [float('nan')] * 3).value)
        if self.tag_true.shape != (3,):
            raise ValueError('tag_true must be [x, y, z]')

        # (t, x, y, z, tag_x, tag_y, tag_z) rows, written by the ROS thread, read by the plot/save code
        self.samples = deque(maxlen=max_points)
        self.lock = threading.Lock()
        self.last_t = None
        self.tag_rel = None         # latest vehicle->tag vector and its arrival time
        self.tag_rx = 0.0
        self.tag_converged = False

        self.create_subscription(Odometry, '/iris/dynamics/odometry', self.odometry_callback, 10)
        self.create_subscription(PointStamped, '/iris/tag_rel', self.tag_callback, 10)
        self.create_subscription(Bool, '/iris/tag_converged', self.converged_callback, 10)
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
        (self.line_xy,) = self.ax_xy.plot([], [], 'g', label='vehicle')
        (self.tag_xy,) = self.ax_xy.plot([], [], 'r.', ms=2, alpha=0.4, label='tag estimates')
        (self.tag_now,) = self.ax_xy.plot([], [], 'rx', ms=9, mew=2, label='tag, latest estimate')

        self.fig_z, self.ax_z = plt.subplots()
        self.ax_z.set_xlabel('Time [s]')
        self.ax_z.set_ylabel('Depth [m]')
        self.ax_z.set_title('Depth')
        self.ax_z.invert_yaxis()
        (self.line_z,) = self.ax_z.plot([], [], 'b', label='vehicle')
        (self.tag_z,) = self.ax_z.plot([], [], 'r', label='tag estimate')

        if np.isfinite(self.tag_true).all():
            self.ax_xy.plot(self.tag_true[0], self.tag_true[1], 'k+', ms=12, label='tag, true')
            self.ax_z.axhline(self.tag_true[2], color='k', ls='--', lw=1, label='tag, true')
        self.ax_xy.legend(loc='best')
        self.ax_z.legend(loc='best')

    def tag_callback(self, msg):
        self.tag_rel = (msg.point.x, msg.point.y, msg.point.z)
        self.tag_rx = time.monotonic()

    def converged_callback(self, msg):
        self.tag_converged = msg.data

    def odometry_callback(self, msg):
        # Simulation time from the message, so the plot is right at any real-time factor
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_t is not None and t - self.last_t < self.sample_period:
            return
        self.last_t = t
        p = msg.pose.pose.position
        tag = (float('nan'),) * 3
        if self.tag_converged and time.monotonic() - self.tag_rx < TAG_TIMEOUT:
            tag = (p.x + self.tag_rel[0], p.y + self.tag_rel[1], p.z + self.tag_rel[2])
        with self.lock:
            self.samples.append((t, p.x, p.y, p.z) + tag)

    def snapshot(self):
        with self.lock:
            return np.array(self.samples, dtype=float).reshape(-1, 7)

    def save_data(self):
        if not self.save_file:
            return
        d = self.snapshot()
        if len(d) == 0:
            return
        np.savez(self.save_file, timestamps=d[:, 0], x=d[:, 1], y=d[:, 2], z=d[:, 3],
                 tag_x=d[:, 4], tag_y=d[:, 5], tag_z=d[:, 6], tag_true=self.tag_true)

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
        est = d[np.isfinite(d[:, 4])]
        self.tag_xy.set_data(est[:, 4], est[:, 5])
        self.tag_now.set_data(est[-1:, 4], est[-1:, 5])
        self.tag_z.set_data(d[:, 0] - d[0, 0], d[:, 6])   # NaN leaves a gap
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
