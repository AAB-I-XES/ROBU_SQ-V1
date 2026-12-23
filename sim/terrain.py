"""Procedural obstacle course for the wheel-legged robot (all built from MuJoCo box geoms).

Course layout along +x (every length is a parameter):

    flat start | slippery patch | rough ground | stairs UP | platform | stairs DOWN | flat end

The same ``Course`` object is used three ways:
  * ``to_xml()``      emit the geoms for the scene file,
  * ``apply(model)``  change step height / friction / roughness of an already compiled model *in place*
                      (this is how the trainer randomises terrain every episode without recompiling),
  * ``height(x, y)``  exact analytic ground height, used for the "height scan" the policy sees.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

DEPTH = 0.5            # every terrain block extends this far below its top surface


@dataclass
class CourseSpec:
    lane_width: float = 1.2
    start_flat: float = 2.0
    slip_len: float = 2.0
    mu_slip: float = 0.10          # friction coefficient of the slippery patch (1.0 = normal ground)
    rough_len: float = 2.0
    rough_amp: float = 0.02        # max bump height [m]
    rough_cell: float = 0.15
    n_steps: int = 4
    step_rise: float = 0.08        # [m] per stair
    step_run: float = 0.30         # [m] tread depth
    top_len: float = 1.2
    end_flat: float = 1.5
    mu_ground: float = 1.0


class Course:
    """One lane of terrain. ``origin`` = (x0, y0): start of the lane and its centre line (world frame)."""

    def __init__(self, spec: CourseSpec | None = None, origin=(0.0, 0.0), prefix="t0_", seed=0):
        self.spec = replace(spec) if spec else CourseSpec()
        self.x0, self.y0 = origin
        self.prefix = prefix
        s = self.spec
        self.ncx = max(1, round(s.rough_len / s.rough_cell))
        self.ncy = max(1, round(s.lane_width / s.rough_cell))
        self._rough_unit = np.random.default_rng(seed).random((self.ncx, self.ncy))   # 0..1 per bump
        # breakpoints along the lane
        self.u_slip = s.start_flat
        self.u_rough = self.u_slip + s.slip_len
        self.u_up = self.u_rough + s.rough_len
        self.u_top = self.u_up + s.n_steps * s.step_run
        self.u_down = self.u_top + s.top_len
        self.u_end = self.u_down + s.n_steps * s.step_run
        self.length = self.u_end + s.end_flat

    # ------------------------------------------------------------------ parameters
    def set_params(self, step_rise=None, mu_slip=None, rough_amp=None, rough_seed=None):
        if step_rise is not None: self.spec.step_rise = float(step_rise)
        if mu_slip is not None: self.spec.mu_slip = float(mu_slip)
        if rough_amp is not None: self.spec.rough_amp = float(rough_amp)
        if rough_seed is not None:
            self._rough_unit = np.random.default_rng(rough_seed).random((self.ncx, self.ncy))

    @property
    def top_height(self):
        return self.spec.n_steps * self.spec.step_rise

    @property
    def end_x(self):
        return self.x0 + self.length

    def spawn_xy(self, run_in=0.6):
        return self.x0 + run_in, self.y0

    # ------------------------------------------------------------------ geometry
    def _box(self, name, u0, u1, top, y_half=None, **kw):
        """Box spanning lane coordinates u0..u1 whose upper face is at height ``top``."""
        s = self.spec
        yh = (s.lane_width / 2) if y_half is None else y_half
        d = dict(name=self.prefix + name,
                 pos=(self.x0 + 0.5 * (u0 + u1), self.y0, 0.5 * (top - DEPTH)),
                 size=(0.5 * (u1 - u0), yh, 0.5 * (top + DEPTH)))
        d.update(kw)
        return d

    def boxes(self):
        s, out = self.spec, []
        gnd = dict(mu=s.mu_ground)
        out.append(self._box("flat0", 0.0, self.u_slip, 0.0, rgba=(0.30, 0.32, 0.36, 1), **gnd))
        out.append(self._box("slip", self.u_slip, self.u_rough, 0.0, rgba=(0.55, 0.75, 0.95, 1), mu=s.mu_slip))
        cx, cy = s.rough_len / self.ncx, s.lane_width / self.ncy
        for i in range(self.ncx):
            for j in range(self.ncy):
                h = 0.002 + self._rough_unit[i, j] * s.rough_amp
                b = self._box(f"rough_{i}_{j}", self.u_rough + i * cx, self.u_rough + (i + 1) * cx, h,
                              rgba=(0.42, 0.36, 0.30, 1), **gnd)
                yc = self.y0 - s.lane_width / 2 + (j + 0.5) * cy
                b["pos"] = (b["pos"][0], yc, b["pos"][2])
                b["size"] = (b["size"][0], 0.5 * cy, b["size"][2])
                out.append(b)
        for k in range(1, s.n_steps + 1):
            out.append(self._box(f"up{k}", self.u_up + (k - 1) * s.step_run, self.u_up + k * s.step_run,
                                 k * s.step_rise, rgba=(0.62, 0.45, 0.28, 1), **gnd))
        out.append(self._box("top", self.u_top, self.u_down, self.top_height, rgba=(0.45, 0.50, 0.40, 1), **gnd))
        for k in range(1, s.n_steps + 1):
            out.append(self._box(f"down{k}", self.u_down + (k - 1) * s.step_run, self.u_down + k * s.step_run,
                                 (s.n_steps - k) * s.step_rise, rgba=(0.62, 0.45, 0.28, 1), **gnd))
        out.append(self._box("end", self.u_end, self.length, 0.0, rgba=(0.30, 0.32, 0.36, 1), **gnd))
        return out

    def to_xml(self, indent="    "):
        lines = []
        for b in self.boxes():
            p, sz, c = b["pos"], b["size"], b["rgba"]
            # priority=1 -> terrain friction is used *instead of* max(tire, terrain), so ice really is slippery
            lines.append(f'{indent}<geom name="{b["name"]}" type="box" pos="{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}" '
                         f'size="{sz[0]:.4f} {sz[1]:.4f} {sz[2]:.4f}" rgba="{c[0]} {c[1]} {c[2]} 1" '
                         f'friction="{b["mu"]:.3f} 0.005 0.0001" priority="1" contype="1" conaffinity="2" solref="0.004 1"/>')
        return "\n".join(lines)

    def apply(self, model):
        """Write the current parameters into an already-compiled model (no recompilation needed)."""
        import mujoco
        cache = self.__dict__.setdefault("_gid", {})
        for b in self.boxes():
            gid = cache.get(b["name"])
            if gid is None:
                gid = cache[b["name"]] = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, b["name"])
                if gid < 0:
                    raise KeyError(b["name"])
            model.geom_pos[gid] = b["pos"]
            model.geom_size[gid] = b["size"]
            model.geom_rbound[gid] = float(np.linalg.norm(b["size"]))      # broad-phase bounds must follow
            model.geom_aabb[gid] = (0, 0, 0, *b["size"])
            model.geom_friction[gid, 0] = b["mu"]

    # ------------------------------------------------------------------ ground height (analytic)
    def height(self, x, y=None):
        s = self.spec
        u = x - self.x0
        if u < self.u_rough or u >= self.u_end:
            return 0.0
        if u < self.u_up:                                          # rough ground
            i = min(max(int((u - self.u_rough) / (s.rough_len / self.ncx)), 0), self.ncx - 1)
            yy = self.y0 if y is None else y
            j = min(max(int((yy - (self.y0 - s.lane_width / 2)) / (s.lane_width / self.ncy)), 0), self.ncy - 1)
            return 0.002 + float(self._rough_unit[i, j]) * s.rough_amp
        if u < self.u_top:
            return min(int((u - self.u_up) / s.step_run) + 1, s.n_steps) * s.step_rise
        if u < self.u_down:
            return self.top_height
        k = min(int((u - self.u_down) / s.step_run) + 1, s.n_steps)
        return (s.n_steps - k) * s.step_rise

    def surface(self, x):
        """Which patch is under x: 0 flat, 1 slippery, 2 rough, 3 stairs up, 4 platform, 5 stairs down."""
        u = x - self.x0
        for idx, edge in enumerate((self.u_slip, self.u_rough, self.u_up, self.u_top, self.u_down, self.u_end)):
            if u < edge:
                return idx
        return 0


if __name__ == "__main__":
    c = Course(origin=(0, 0))
    print("lane length %.2f m, %d boxes" % (c.length, len(c.boxes())))
    for x in (0.5, 2.5, 4.5, 6.5, 7.0, 7.4, 8.4, 9.0, 9.8, 11.0):
        print("x=%5.2f  surface=%d  height=%.3f" % (x, c.surface(x), c.height(x)))
