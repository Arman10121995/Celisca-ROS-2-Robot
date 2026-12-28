"""A base-frame view of the footprint actually requested from Nav2."""
import math
import tkinter as tk
from tkinter import ttk


def _xy(value):
    return (isinstance(value, (tuple, list)) and 2 <= len(value) <= 3
            and all(type(v) in (float, int) and math.isfinite(v) and abs(v) < 20. for v in value))


def load_view(state):
    """Keep live costmap status separate from the recorded handoff."""
    live = state.get('phase') == 'executing' and state.get('drive_phase') == 'carry'
    if live:
        motion = state.get('encoder_motion')
        estimate = state.get('payload_envelope')
        points = state.get('requested_xy_m')
        confirmed = state.get('loaded_costmaps_ready') is True
    elif state.get('phase') == 'idle':
        result = state.get('last_result')
        if not isinstance(result, dict) or not isinstance(result.get('plan'), dict):
            return None
        estimate = result['plan'].get('payload_envelope')
        stages = result.get('stages')
        if not isinstance(stages, list):
            return None
        ready = [s for s in stages if isinstance(s, dict) and s.get('phase') == 'carry_footprint_ready']
        if len(ready) != 1 or not result.get('object') or ready[0].get('payload') != result['object']:
            return None
        points = ready[0].get('requested_xy_m')
        carry = result.get('interrupted_carry')
        if not isinstance(carry, dict):
            carry = next((s for s in stages if isinstance(s, dict) and s.get('phase') == 'carry_arrived'), {})
        motion = carry.get('encoder_motion')
        confirmed = False
    else:
        return None
    if not isinstance(estimate, dict) or not isinstance(points, list) or not 3 <= len(points) <= 256:
        return None
    center, radius = estimate.get('center_base_m'), estimate.get('radius_m')
    if (not _xy(center) or type(radius) not in (int, float) or not 0. < radius <= 5.
            or not all(_xy(p) and len(p) == 2 for p in points)):
        return None
    marker = motion.get('center_base_m') if isinstance(motion, dict) else None
    xy = tuple(marker[:2]) if _xy(marker) else None
    return (live, confirmed, tuple(map(tuple, points)), tuple(center[:2]), radius, xy)


class LoadPreview(ttk.Frame):
    """Draw only when data or viewport changes. +X is ahead, +Y is left."""

    def __init__(self, parent):
        super().__init__(parent)
        self.view = None
        self.title = ttk.Label(self)
        self.title.pack(anchor='w', pady=(5, 2))
        self.canvas = tk.Canvas(self, width=220, height=132, background='#102336', highlightthickness=0)
        self.canvas.pack(fill='x')
        self.canvas.bind('<Configure>', self._draw)
        self.zoom = tk.BooleanVar(value=False)
        ttk.Checkbutton(self, text='Zoom in on load', variable=self.zoom, command=self._draw).pack(anchor='w')

    def show(self, state):
        view = load_view(state)
        if view == self.view:
            return
        self.view = view
        if view is None:
            self.grid_remove()
            self.zoom.set(False)
            self.canvas.delete('all')
            return
        self.grid()
        live, confirmed = view[:2]
        status = ('Both costmaps confirmed' if confirmed else 'Waiting for costmaps') if live else 'Recorded request'
        self.title.configure(text='Nav2 footprint · ' + status)
        self._draw()

    def _draw(self, _event=None):
        if not self.view:
            return
        _, _, points, (cx, cy), radius, marker = self.view
        canvas = self.canvas
        canvas.delete('all')
        width, height = max(100, canvas.winfo_width()), 132
        if self.zoom.get():
            x, y = cx, cy
            scale = min(height - 34, width - 18) / (radius * 2.45)
        else:
            xs, ys = zip(*points, (0., 0.), (cx - radius, cy - radius), (cx + radius, cy + radius))
            x, y = (min(xs) + max(xs))/2, (min(ys) + max(ys))/2
            scale = min((width - 22)/(max(xs) - min(xs)), (height - 36)/(max(ys) - min(ys)))

        def project(px, py):
            return width/2 + scale*(px-x), (height-18)/2 - scale*(py-y)

        canvas.create_polygon(*[v for point in points for v in project(*point)],
                              fill='#174359', outline='#72d5f3', width=2, tags='outline')
        canvas.create_oval(*project(cx-radius, cy+radius), *project(cx+radius, cy-radius),
                           fill='#995510', outline='#ffc56e', width=2, tags='load')
        a, b = project(cx, cy)
        canvas.create_oval(a-2, b-2, a+2, b+2, fill='white', outline='')
        if marker is not None:
            mx, my = project(*marker)
            canvas.create_oval(mx-4, my-4, mx+4, my+4, outline='#73ffcb', width=2, tags='encoders')
            if self.zoom.get():
                canvas.create_text(6, 8, anchor='w', fill='#73ffcb', text='○ Encoder estimate')
        if not self.zoom.get():
            ox, oy = project(0., 0.)
            canvas.create_line(ox, oy, ox+20, oy, fill='white', width=2, arrow=tk.LAST)
        canvas.create_rectangle(0, height-21, width, height, fill='#102336', outline='')
        canvas.create_text(8, height-11, anchor='w', text='Footprint', fill='#72d5f3')
        canvas.create_text(width-8, height-11, anchor='e', text='Load Ø %.0f mm' % (2000*radius), fill='#ffc56e')
