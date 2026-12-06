#!/usr/bin/env python3
"""Small always-on-top window with a CALIBRATE button for sensor spacing.

Calls the /shape/calibrate service (sensor_calibration in button mode) and
shows its live status (/shape/calibration_status) and the spacings currently
saved in the calibration file.
"""

import os
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from my_robot_controller.shape_reconstruction import DEFAULT_CALIBRATION_FILE, load_calibration

COLOURS = {'idle': '#2f6fd6', 'busy': '#e0a800', 'ok': '#1e9e3a', 'fail': '#d22c2c',
           'offline': '#777777'}


class CalibrationGui(Node):

    def __init__(self):
        super().__init__('calibration_gui')
        self.declare_parameter('calibration_file', DEFAULT_CALIBRATION_FILE)
        self.cal_path = os.path.expanduser(self.get_parameter('calibration_file').value)
        self.client = self.create_client(Trigger, '/shape/calibrate')
        self.status = ('offline', 'Waiting for sensor_calibration node...')
        self.create_subscription(
            String, '/shape/calibration_status', self.on_status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_status(self, msg):
        state, _, text = msg.data.partition('|')
        self.status = (state, text)

    def calibrate(self):
        if not self.client.service_is_ready():
            self.status = ('fail', 'sensor_calibration node not running')
            return
        self.client.call_async(Trigger.Request())

    def saved_text(self):
        try:
            c = load_calibration(self.cal_path)
        except Exception as e:
            return f'Calibration file unreadable: {e}'
        if not c:
            return 'No calibration saved yet (using reference spacings 59.86 / 242.15 mm)'
        s = c['spacing_m']
        return (f'In use: S1-S2 {s[0] * 1000:.1f} mm, S2-S3 {s[1] * 1000:.1f} mm '
                f'(saved {c.get("saved", "?")})')


def main(args=None):
    import tkinter as tk
    rclpy.init(args=args)
    node = CalibrationGui()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    root = tk.Tk()
    root.title('SARVA - sensor calibration')
    root.attributes('-topmost', True)
    root.geometry('+40+40')
    root.configure(padx=14, pady=12)
    tk.Label(root, text='Hold the guidewire STRAIGHT and still, then press:',
             font=('Sans', 11)).pack(anchor='w')
    btn = tk.Button(root, text='CALIBRATE', font=('Sans', 20, 'bold'), fg='white',
                    bg=COLOURS['idle'], activebackground='#1f57b0', width=16, height=2,
                    command=node.calibrate)
    btn.pack(pady=10)
    status = tk.Label(root, text='', font=('Sans', 11, 'bold'), wraplength=420,
                      justify='left')
    status.pack(anchor='w')
    saved = tk.Label(root, text='', font=('Sans', 10), fg='#444', wraplength=420,
                     justify='left')
    saved.pack(anchor='w', pady=(6, 0))

    def refresh():
        if not rclpy.ok():
            root.destroy()
            return
        state, text = node.status
        if not node.client.service_is_ready() and state != 'busy':
            state, text = 'offline', 'sensor_calibration node not running'
        status.config(text=text, fg=COLOURS.get(state, '#000'))
        btn.config(state='disabled' if state in ('busy', 'offline') else 'normal',
                   bg=COLOURS.get(state if state == 'busy' else 'idle'))
        saved.config(text=node.saved_text())
        root.after(300, refresh)

    refresh()
    try:
        root.mainloop()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    # stop the spin thread before destroying the node (destroying it while
    # rclpy.spin is still running aborts the process)
    rclpy.try_shutdown()
    spin_thread.join(timeout=2.0)
    node.destroy_node()


if __name__ == '__main__':
    main()
