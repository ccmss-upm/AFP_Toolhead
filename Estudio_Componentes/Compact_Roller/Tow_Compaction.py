"""
tow_compaction.py
Compaction pressure of a rubber-coated roller on a prepreg tow.

Pneumatic cylinder -> aluminium roller with rubber layer -> tow on a rigid tool.
2D thin-layer contact model (incompressible or Winkler), roller wider than the
tow, optional previously laid tows on the left (y < 0).

Python port of the interactive visualizer. Same equations and numerics:
  incompressible: lap(p) = -(c G / t^3) h(x,y), p >= 0, p = 0 at |y| = W/2
                  (obstacle problem, projected red-black SOR)
  Winkler:        p = E/(1-nu^2)/t * max(h, 0)
  h(x,y) = delta - x^2/(2R) - h_t * [y over bare tool]
  delta adjusted so that  integral(p dA) = F_n

Units: mm, N, MPa.
"""
from dataclasses import dataclass, field, replace
import numpy as np

# Unit used to report/plot the contact pressure (solver works in MPa)
P_UNIT = "bar"
P_FACTOR = 10.0   # MPa -> bar

# ============================================================== parameters
@dataclass
class Params:
    # --- cylinder (default: SMC CXSM20-10)
    supply_pressure_bar: float = 5.0     # p_s [bar]
    bore_mm: float = 20.0                # D_p
    n_pistons: int = 2                   # CXSM: dual rod -> 2
    friction_N: float = 10.0             # F_f
    angle_deg: float = 0.0               # angle between cylinder axis and tool normal
    lever_ratio: float = 1.0             # L1/L2
    # --- roller and rubber
    R_mm: float = 25.0                   # outer radius (rubber included)
    t_mm: float = 5.0                    # rubber thickness
    W_mm: float = 30.0                   # roller width
    shore_A: float = 60.0                # hardness, used if E_MPa <= 0
    E_MPa: float = 0.0                   # manual Young's modulus (0 -> from Shore)
    model: str = "inc"                   # "inc" (incompressible) | "wink" (Winkler)
    c_flow: float = 12.0                 # 12: both faces bonded, 3: outer face frictionless
    nu: float = 0.3                      # Poisson's ratio (Winkler only)
    # --- tow
    w_mm: float = 6.35                   # tow width
    ht_mm: float = 0.18                  # tow thickness
    case: str = "iso"                    # "iso" | "adj" (laid tows on the left)
    n_left: int = 0                      # laid tows on the left (0 -> up to roller edge)
    gap_mm: float = 0.0                  # gap between tows
    # --- mesh / solver
    nx: int = 121
    ny: int = 161                        # full width
    sor_tol: float = 1e-7
    sor_maxit: int = 6000


def shore_to_E(S):
    """Gent (1958): Shore A -> Young's modulus [MPa]."""
    return 0.0981 * (56 + 7.62336 * S) / (0.137505 * (254 - 2.54 * S))


def normal_force(P: Params):
    D2 = P.bore_mm**2                    # cylinder always pushes (extend stroke)
    Ap = P.n_pistons * np.pi / 4 * D2
    F = P.supply_pressure_bar * 0.1 * Ap - P.friction_N
    Fn = max(F, 0.0) * P.lever_ratio * np.cos(np.radians(P.angle_deg))
    return Ap, F, Fn


def tow_list(P: Params):
    """[(ymin, ymax, idx)]; idx 0 = new tow, >=1 previously laid."""
    tows = [(-P.w_mm / 2, P.w_mm / 2, 0)]
    if P.case == "adj":
        pitch = P.w_mm + P.gap_mm
        nmax = P.n_left if P.n_left > 0 else int(np.ceil(P.W_mm / 2 / pitch)) + 1
        for k in range(1, nmax + 1):
            c = -k * pitch
            if c + P.w_mm / 2 < -P.W_mm / 2:
                break
            tows.append((c - P.w_mm / 2, c + P.w_mm / 2, k))
    return tows


def zone_map(P: Params, y):
    """-1 bare tool, 0 new tow, 1 laid tows."""
    z = np.full(y.shape, -1, int)
    for y0, y1, k in tow_list(P):
        z[(y >= y0 - 1e-12) & (y <= y1 + 1e-12)] = 0 if k == 0 else 1
    return z


# ============================================================== solver
def _grid(P, delta, nx, ny):
    reach = np.sqrt((6 if P.model == "inc" else 2) * P.R_mm * delta)
    Lx = max(1.25 * reach, 0.5)
    x = np.linspace(-Lx, Lx, nx)
    y = np.linspace(-P.W_mm / 2, P.W_mm / 2, ny)
    return x, y


def solve_at(P: Params, E, delta, nx, ny):
    x, y = _grid(P, delta, nx, ny)
    dx, dy = x[1] - x[0], y[1] - y[0]
    z = zone_map(P, y)
    X, Y = np.meshgrid(x, y)                       # shape (ny, nx)
    h = delta - X**2 / (2 * P.R_mm) - np.where(z[:, None] == -1, P.ht_mm, 0.0)
    p = np.zeros_like(h)
    if P.model == "wink":
        p[1:-1, :] = E / (1 - P.nu**2) / P.t_mm * np.maximum(h[1:-1, :], 0)
    else:
        G = E / 3
        src = P.c_flow * G / P.t_mm**3 * h
        ax, ay = 1 / dx**2, 1 / dy**2
        dg = 2 * ax + 2 * ay
        om = 2 / (1 + np.sin(np.pi / max(nx, ny)))
        J, I = np.mgrid[1:ny - 1, 1:nx - 1]
        masks = [((I + J) % 2 == c) for c in (0, 1)]
        for _ in range(P.sor_maxit):
            mc = 0.0
            for m in masks:                         # red-black projected SOR
                inner = p[1:-1, 1:-1]
                pn = ((p[1:-1, :-2] + p[1:-1, 2:]) * ax + (p[:-2, 1:-1] + p[2:, 1:-1]) * ay + src[1:-1, 1:-1]) / dg
                new = np.maximum(inner + om * (pn - inner), 0.0)
                d = np.abs(new - inner)[m]
                if d.size:
                    mc = max(mc, d.max())
                inner[m] = new[m]
            if mc < P.sor_tol * max(p.max(), 1e-12):
                break
    # trapezoidal integration by zone
    wx = np.full(nx, dx); wx[[0, -1]] *= 0.5
    wy = np.full(ny, dy); wy[[0, -1]] *= 0.5
    dA = wy[:, None] * wx[None, :]
    f = p * dA
    tow = (z == 0)[:, None] & np.ones((1, nx), bool)
    laid = (z == 1)[:, None] & np.ones((1, nx), bool)
    F = f.sum()
    res = dict(x=x, y=y, p=p, delta=delta, F=F, F_tow=f[tow].sum(), F_laid=f[laid].sum(),
               A_tow=dA[tow & (p > 0)].sum(), p_max_tow=p[tow].max(),
               yc=(f * Y).sum() / F if F > 0 else 0.0,
               yc_tow=(f * Y)[tow].sum() / f[tow].sum() if f[tow].sum() > 0 else 0.0)
    return res


def solve(P: Params):
    E = P.E_MPa if P.E_MPa > 0 else shore_to_E(P.shore_A)
    Ap, Fcyl, Fn = normal_force(P)
    if Fn <= 0:
        raise ValueError("Normal force must be positive")
    # coarse bracketing + bisection
    cx, cy = max(41, P.nx // 2 | 1), max(25, P.ny // 2)
    lo, hi = 0.0, max(0.01 * P.t_mm, 1e-3)
    for _ in range(40):
        s = solve_at(P, E, hi, cx, cy)
        if s["F"] >= Fn:
            break
        lo, hi = hi, 2 * hi
    for _ in range(22):
        m = 0.5 * (lo + hi)
        s = solve_at(P, E, m, cx, cy)
        lo, hi = (m, hi) if s["F"] < Fn else (lo, m)
    # secant refinement on the fine grid
    d0 = 0.5 * (lo + hi); s0 = solve_at(P, E, d0, P.nx, P.ny)
    d1 = 1.02 * d0;       s1 = solve_at(P, E, d1, P.nx, P.ny)
    for _ in range(6):
        if abs(s1["F"] - Fn) < 1e-4 * Fn:
            break
        d2 = d1 + (Fn - s1["F"]) * (d1 - d0) / ((s1["F"] - s0["F"]) or 1e-12)
        d0, s0 = d1, s1
        d1 = max(d2, 1e-9); s1 = solve_at(P, E, d1, P.nx, P.ny)
    s = s1
    jc = int(np.argmin(np.abs(s["y"])))
    on = s["p"][jc] > 0
    a = np.abs(s["x"][on]).max() if on.any() else 0.0
    s.update(E=E, G=E / 3, A_piston=Ap, F_cyl=Fcyl, Fn=Fn, a=a,
             p_mean_tow=s["F_tow"] / s["A_tow"] if s["A_tow"] > 0 else 0.0,
             frac_tow=s["F_tow"] / s["F"], frac_laid=s["F_laid"] / s["F"],
             frac_tool=1 - (s["F_tow"] + s["F_laid"]) / s["F"],
             regime="rubber touches tool" if s["delta"] > P.ht_mm else "tow only",
             M_Nm=s["F"] * s["yc"] / 1000)
    s["p_max_tow_bar"] = 10 * s["p_max_tow"]
    s["p_mean_tow_bar"] = 10 * s["p_mean_tow"]
    return s


def report(s, P: Params):
    print(f"Piston area            {s['A_piston']:.1f} mm2   cylinder force {s['F_cyl']:.1f} N   Fn {s['Fn']:.1f} N")
    print(f"E / G                  {s['E']:.2f} / {s['G']:.2f} MPa")
    print(f"delta                  {s['delta']:.4f} mm   delta/t {s['delta'] / P.t_mm:.3f}   ({s['regime']})")
    print(f"a (y=0)                {s['a']:.2f} mm   a/t {s['a'] / P.t_mm:.2f}")
    print(f"p_max / p_mean on tow  {P_FACTOR * s['p_max_tow']:.2f} / {P_FACTOR * s['p_mean_tow']:.2f} {P_UNIT}")
    print(f"Load share             tow {100 * s['frac_tow']:.1f} %   laid {100 * s['frac_laid']:.1f} %   tool {100 * s['frac_tool']:.1f} %")
    print(f"Eccentricity y_c       {s['yc']:.2f} mm   moment {s['M_Nm']:.3f} N·m")
    if s["delta"] / P.t_mm > 0.2:
        print("WARNING: delta/t > 0.2, outside the linear rubber range")
    if not 0.5 <= P.supply_pressure_bar <= 7:
        print("WARNING: CXSM20 operating range is 0.5–7 bar")


def plot(s, P: Params, fname=None):
    import matplotlib.pyplot as plt
    x, y, p = s["x"], s["y"], s["p"]
    fig, ax = plt.subplots(1, 3, figsize=(15, 4))
    im = ax[0].pcolormesh(x, y, np.ma.masked_less_equal(P_FACTOR * p, 0), cmap="plasma", shading="gouraud")
    for y0, y1, k in tow_list(P):
        for e in (y0, y1):
            if abs(e) < P.W_mm / 2:
                ax[0].axhline(e, color="w", ls="-" if k == 0 else "--", lw=0.8)
    fig.colorbar(im, ax=ax[0], label=f"p [{P_UNIT}]")
    ax[0].set(xlabel="x [mm]", ylabel="y [mm]", title="p(x, y)")
    ax[1].plot(x, P_FACTOR * p[np.argmin(np.abs(y))]); ax[1].set(xlabel="x [mm] (y = 0)", ylabel=f"p [{P_UNIT}]")
    ax[2].plot(y, P_FACTOR * p[:, len(x) // 2])
    for e in (-P.w_mm / 2, P.w_mm / 2):
        ax[2].axvline(e, color="k", ls=":")
    ax[2].set(xlabel="y [mm] (x = 0)", ylabel=f"p [{P_UNIT}]")
    for a_ in ax[1:]:
        a_.grid(alpha=0.3)
    fig.tight_layout()
    if fname:
        fig.savefig(fname, dpi=150)
    return fig


# ============================================================== example
if __name__ == "__main__":
    P = Params()                                   # reference case, isolated tow
    s = solve(P); report(s, P)
    print()
    P2 = replace(P, case="adj")                    # laid tows on the left
    s2 = solve(P2); report(s2, P2)
    plot(s2, P2, "tow_compaction_adj.png")
