"""Robot->MPM one-way coupling: hand-link collider spheres as moving grid BCs.

The robot simulator (Newton) owns the hand's motion. Each control frame it
hands this module a set of collider spheres (world center + velocity + radius,
already in MPM domain units). Inside the MPM grid update, every grid node
within a sphere gets a rigid-contact velocity constraint against that sphere:
no interpenetration along the inward normal plus Coulomb friction on the
tangent (`sticky=1` instead pins the node to the sphere velocity outright).
Between control frames the spheres advance with their own velocity every MPM
substep, so the boundary stays consistent with the robot motion at MPM dt.
"""

from __future__ import annotations

import numpy as np
import warp as wp

from mpm_utils import MPMStateStruct, MPMModelStruct  # noqa: F401 (kernel signature)


@wp.struct
class HandSpheresParam:
    n: int
    centers: wp.array(dtype=wp.vec3)
    velocities: wp.array(dtype=wp.vec3)
    radii: wp.array(dtype=float)
    # per-sphere engagement: 1 = sticky (pad glued to pinched material),
    # 0 = one-sided rigid contact + Coulomb friction
    sticky_flags: wp.array(dtype=wp.int32)
    friction: float
    sticky: int
    # world-space thickness of the engaged glue capture skin. Constant in
    # meters, NOT in grid cells: refining the grid must not thin the glued
    # shell, or a grip that holds at 128^3 slips at 256^3.
    glue_skin: float
    # unused fields kept for parity with Dirichlet_collider-style params
    start_time: float
    end_time: float


@wp.kernel
def _advance_spheres(param: HandSpheresParam, dt: float):
    i = wp.tid()
    if i < param.n:
        param.centers[i] = param.centers[i] + param.velocities[i] * dt


@wp.kernel
def _hand_spheres_collide(
    time: float,
    dt: float,
    state: MPMStateStruct,
    model: MPMModelStruct,
    param: HandSpheresParam,
):
    grid_x, grid_y, grid_z = wp.tid()
    has_mass = state.grid_m[grid_x, grid_y, grid_z] > 0.0
    node = wp.vec3(
        float(grid_x) * model.dx,
        float(grid_y) * model.dx,
        float(grid_z) * model.dx,
    )
    for i in range(param.n):
        d = node - param.centers[i]
        r = param.radii[i]
        # sub-cell fingertips need padding so a sweeping tip cannot pass
        # between nodes; full-size pads act exactly at their surface
        pad = wp.max(0.0, 0.75 * model.dx - r)
        r_out = r + pad
        dist2 = wp.dot(d, d)
        # mass-carrying nodes are constrained anywhere inside the sphere
        # (penetrating material must be handled); massless nodes participate
        # only in a one-cell skin at the surface — they are the "wall" the
        # g2p stencil interpolates from. Deep massless nodes are skipped:
        # pinning them is what previously read as adhesion at a distance.
        r_in = wp.max(r - model.dx, 0.0)
        # engaged glue reaches a fixed world distance past the surface:
        # engagement is only set once contact is established, and without
        # the capture skin g2p averaging dilutes the glued layer until the
        # pad slips free
        if param.sticky_flags[i] == 1:
            r_out = r + wp.max(param.glue_skin, 0.5 * model.dx)
        active = dist2 < r_out * r_out and (has_mass or dist2 >= r_in * r_in)
        if active:
            if param.sticky_flags[i] == 1:
                # engagement is gated at the driver level (pinch detected);
                # one-sidedness below keeps a disengaged hand inert, this
                # branch is the deliberate glue
                state.grid_v_out[grid_x, grid_y, grid_z] = param.velocities[i]
            else:
                nrm = d
                ln = wp.length(nrm)
                if ln > 1e-9:
                    nrm = nrm / ln
                else:
                    nrm = wp.vec3(0.0, 0.0, 1.0)
                v = state.grid_v_out[grid_x, grid_y, grid_z]
                vrel = v - param.velocities[i]
                vn = wp.dot(vrel, nrm)
                if vn < 0.0:  # node moving into the sphere
                    vt = vrel - vn * nrm
                    vt_len = wp.length(vt)
                    if vt_len > 1e-9:
                        vt = wp.max(0.0, vt_len + param.friction * vn) * (vt / vt_len)
                    else:
                        vt = wp.vec3(0.0, 0.0, 0.0)
                    state.grid_v_out[grid_x, grid_y, grid_z] = param.velocities[i] + vt


class HandColliderBC:
    """Owns the sphere buffers and their registration in an MPM solver."""

    def __init__(self, solver, max_spheres: int, friction: float = 0.8,
                 sticky: bool = False, device: str = "cuda:0"):
        self.device = device
        self.max_spheres = max_spheres
        self.param = HandSpheresParam()
        self.param.n = 0
        self.param.friction = friction
        self.param.sticky = 1 if sticky else 0
        self.param.start_time = 0.0
        self.param.end_time = 1.0e9
        # one cell at the 128^3 reference resolution, in world units. A
        # half-cell shell holds soft plastic loaves but is MARGINAL for a
        # stiff elastic one (paper-parameter bread): the grip then flips
        # between holding and slipping on dt rounding alone.
        self.param.glue_skin = 1.0 / 128.0
        self.param.centers = wp.zeros(max_spheres, dtype=wp.vec3, device=device)
        self.param.velocities = wp.zeros(max_spheres, dtype=wp.vec3, device=device)
        self.param.radii = wp.zeros(max_spheres, dtype=float, device=device)
        self.param.sticky_flags = wp.zeros(max_spheres, dtype=wp.int32, device=device)

        solver.collider_params.append(self.param)
        solver.grid_postprocess.append(_hand_spheres_collide)
        solver.modify_bc.append(self._advance)

    def _advance(self, time, dt, param):
        if self.param.n > 0:
            wp.launch(_advance_spheres, dim=self.max_spheres,
                      inputs=[self.param, dt], device=self.device)

    def update(self, centers: np.ndarray, velocities: np.ndarray, radii: np.ndarray,
               sticky_mask: np.ndarray | None = None):
        """Set this control frame's spheres (MPM domain units).

        `sticky_mask` (bool, per sphere) marks pads whose adhesion is
        *engaged* this frame — see docs/bread_tear/CONTACT_BC.md. When omitted
        in sticky mode every sphere is engaged (legacy behavior); pass an
        explicit mask to gate stickiness on actual pinch contact."""
        n = len(centers)
        assert n <= self.max_spheres, f"{n} spheres > preallocated {self.max_spheres}"
        buf_c = np.zeros((self.max_spheres, 3), dtype=np.float32)
        buf_v = np.zeros((self.max_spheres, 3), dtype=np.float32)
        buf_r = np.zeros(self.max_spheres, dtype=np.float32)
        buf_s = np.zeros(self.max_spheres, dtype=np.int32)
        buf_c[:n] = centers
        buf_v[:n] = velocities
        buf_r[:n] = radii
        if sticky_mask is not None:
            buf_s[:n] = np.asarray(sticky_mask, dtype=np.int32)
        elif self.param.sticky == 1:
            buf_s[:n] = 1
        self.param.centers.assign(buf_c)
        self.param.velocities.assign(buf_v)
        self.param.radii.assign(buf_r)
        self.param.sticky_flags.assign(buf_s)
        self.param.n = n


class RigToMPM:
    """rig frame (meters, tabletop z=0)  ->  MPM domain [0, grid_lim]^3."""

    def __init__(self, workspace_center_xy, table_z_mpm=0.10, scale=1.0):
        self.scale = float(scale)
        cx, cy = workspace_center_xy
        self.offset = np.array(
            [0.5 - cx * self.scale, 0.5 - cy * self.scale, table_z_mpm],
            dtype=np.float64,
        )

    def points(self, p_rig: np.ndarray) -> np.ndarray:
        return p_rig * self.scale + self.offset

    def vectors(self, v_rig: np.ndarray) -> np.ndarray:
        return v_rig * self.scale

    def lengths(self, l_rig) -> np.ndarray:
        return np.asarray(l_rig) * self.scale


@wp.struct
class DomainGuardParam:
    lo: float
    hi: float
    start_time: float
    end_time: float


@wp.kernel
def _domain_guard(time: float, state: MPMStateStruct, param: DomainGuardParam):
    p = wp.tid()
    x = state.particle_x[p]
    cx = wp.clamp(x[0], param.lo, param.hi)
    cy = wp.clamp(x[1], param.lo, param.hi)
    cz = wp.clamp(x[2], param.lo, param.hi)
    if cx != x[0] or cy != x[1] or cz != x[2]:
        state.particle_x[p] = wp.vec3(cx, cy, cz)
        state.particle_v[p] = wp.vec3(0.0, 0.0, 0.0)


def install_domain_guard(solver, margin_cells=3):
    """Keep particles inside the MPM grid: escaping particles (e.g. slung by a
    fast boundary sphere) otherwise index out of the grid arrays in p2g and
    crash the CUDA context with an illegal memory access."""
    param = DomainGuardParam()
    param.lo = margin_cells * solver.mpm_model.dx
    param.hi = solver.mpm_model.grid_lim - margin_cells * solver.mpm_model.dx
    param.start_time = 0.0
    param.end_time = 1.0e9
    solver.particle_velocity_modifier_params.append(param)
    solver.particle_velocity_modifiers.append(_domain_guard)
