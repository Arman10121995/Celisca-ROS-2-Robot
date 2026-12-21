"""Optional pickup camera view. ROS callbacks run on the panel's Tk tick."""
import time
import tkinter as tk
from tkinter import ttk

from robot_lab_utils.camera_model import PICKUP_RGBD


class PickupPreview(ttk.Frame):
    """Subscribe only while the operator wants to see this launch's stream."""

    def __init__(self, parent):
        super().__init__(parent)
        self.enabled = tk.BooleanVar(self, False)
        self.toggle = ttk.Checkbutton(self, text='Show overhead pickup camera', variable=self.enabled,
                                      command=self.refresh)
        self.toggle.grid(row=0, column=0, sticky='w')
        self.image = ttk.Label(self, anchor='center')
        self.columnconfigure(0, weight=1)
        self.node = self.subscription = self.photo = None
        self.last_frame = -float('inf')

    def bind_camera(self, node):
        if self.node is not node:
            self.enabled.set(False)
            self.refresh()
            self.node = node
            if node is None:
                self.grid_remove()
            else:
                self.grid()
        if self.node is not None and self.enabled.get():
            self.refresh()

    def refresh(self):
        if not self.enabled.get() or self.node is None:
            if self.subscription is not None:
                try:
                    self.node.destroy_subscription(self.subscription)
                except RuntimeError:
                    pass  # The launcher may already have shut down ROS.
                self.subscription = None
            self.image.grid_remove()
            self.image.configure(image='')
            self.photo = None
            self.last_frame = -float('inf')
            return
        if self.subscription is None:
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import Image
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.subscription = self.node.create_subscription(Image, PICKUP_RGBD['rgb_topic'], self.receive, qos)
            self.image.grid(row=1, column=0, sticky='ew', pady=3)
        if time.monotonic() - self.last_frame > 3.:
            self.image.configure(image='', text='Waiting for a fresh camera frame…')
            self.photo = None

    def receive(self, message):
        if self.subscription is None or not self.enabled.get():
            return
        width, height = message.width, message.height
        if (message.encoding != 'rgb8' or not 0 < width <= 4096 or not 0 < height <= 4096
                or message.step < width * 3 or len(message.data) != message.step * height):
            return
        try:
            from PIL import Image, ImageTk
            view = Image.frombytes('RGB', (width, height), bytes(message.data), 'raw', 'RGB', message.step)
            view.thumbnail((265, 195))
            self.photo = ImageTk.PhotoImage(view, master=self)
        except (ImportError, ValueError, tk.TclError):
            self.image.configure(image='', text='Camera preview unavailable.')
            return
        self.image.configure(image=self.photo, text='')
        self.last_frame = time.monotonic()
