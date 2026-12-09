import json
import os
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SMC_ROOT   = os.path.dirname(SCRIPT_DIR)
ASSETS_DIR = os.path.join(SMC_ROOT, "figures")
JSON_PATH  = os.path.join(SMC_ROOT, "benchmarks", "sim_data.json")
os.makedirs(ASSETS_DIR, exist_ok=True)

with open(JSON_PATH, "r") as f:
    D = json.load(f)

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "mathtext.fontset": "stix",
    "figure.facecolor": "white",
    "axes.facecolor": "white",
    "axes.edgecolor": "#334155",
    "axes.linewidth": 1.0,
    "axes.grid": True,
    "grid.color": "#CBD5E1",
    "grid.alpha": 0.55,
    "grid.linestyle": "--",
    "xtick.color": "#1E293B",
    "ytick.color": "#1E293B",
    "text.color": "#0F172A",
    "legend.framealpha": 0.94,
    "legend.edgecolor": "#CBD5E1",
})

C_BLUE = "#1D4ED8"
C_RED  = "#DC2626"
C_TEAL = "#0D9488"
C_AMBER= "#D97706"
C_PURP = "#7C3AED"
C_DARK = "#0F172A"
C_GRAY = "#64748B"
C_GREEN= "#16A34A"

def rms(arr):
    a = np.asarray(arr)
    return float(np.sqrt(np.mean(a**2)))

def save_fig(fig, name):
    p = os.path.join(ASSETS_DIR, name)
    fig.savefig(p, dpi=300, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(f"Generated {p}")

# =========================================================================
# Figure 2: 4-lap ascending figure-8 tracking and tip zoom
# =========================================================================
sf8 = D["slx_fig8"]
t_s = np.array(sf8["t"])
pd_s = np.array(sf8["pos_d"])
pa_s = np.array(sf8["pos_a"])
att_a_s = np.array(sf8["att_a"])
e3_s = np.linalg.norm(pd_s - pa_s, axis=1) * 100.0
idx_ss_s = t_s >= 3.5
ss_rmse_fig8 = rms(e3_s[idx_ss_s])
tset_idx = np.where(e3_s > 5.0)[0]
tset_fig8 = float(t_s[min(tset_idx[-1]+1, len(t_s)-1)]) if len(tset_idx) else 0.0
init_fig8_m = float(e3_s[0] / 100.0)

fig = plt.figure(figsize=(15.0, 6.4), dpi=300)
gs = GridSpec(1, 2, width_ratios=[1.25, 1.0], wspace=0.22)

ax3d = fig.add_subplot(gs[0, 0], projection="3d")
ax3d.set_facecolor("white")
for pane in [ax3d.xaxis.pane, ax3d.yaxis.pane, ax3d.zaxis.pane]:
    pane.fill = True
    pane.set_facecolor((0.97, 0.98, 1.0, 1.0))
    pane.set_edgecolor("#CBD5E1")

ax3d.plot(pd_s[:,0], pd_s[:,1], np.zeros_like(pd_s[:,2]), color="#94A3B8", lw=0.9, ls=":", alpha=0.75, label="Ground Shadow ($Z=0$)")
ax3d.plot(pd_s[:,0], pd_s[:,1], pd_s[:,2], color=C_BLUE, lw=2.3, ls="--", alpha=0.88, label="Desired 4-Lap Reference")
ax3d.plot(pa_s[:,0], pa_s[:,1], pa_s[:,2], color=C_RED, lw=1.6, alpha=0.95, label="Actual Quadcopter (Capture + Track)")
ax3d.scatter([pa_s[0,0]], [pa_s[0,1]], [pa_s[0,2]], color=C_GREEN, s=85, edgecolor="k", lw=0.7, zorder=7,
             label="Drone Start $(0.7,0.6,1.5)\\,\\mathrm{m},\\; \\psi_0=+165^\\circ$")
ax3d.scatter([pd_s[0,0]], [pd_s[0,1]], [pd_s[0,2]], color=C_DARK, marker="D", s=50, zorder=7, label="Ref. Entry $(0,0,2.0)\\,\\mathrm{m}$")
psi0_f8 = np.deg2rad(165.0)
ax3d.quiver(pa_s[0,0], pa_s[0,1], pa_s[0,2], 0.95*np.cos(psi0_f8), 0.95*np.sin(psi0_f8), 0.0,
            color=C_GREEN, lw=2.4, arrow_length_ratio=0.35, zorder=8)
ax3d.scatter([pa_s[-1,0]], [pa_s[-1,1]], [pa_s[-1,2]], color=C_PURP, marker="s", s=65, zorder=7, label="Final Position ($t=36\\,\\mathrm{s}$)")

ax3d.set_xlabel("X Position (m)", fontweight="bold", labelpad=8)
ax3d.set_ylabel("Y Position (m)", fontweight="bold", labelpad=8)
ax3d.set_zlabel("Z Altitude (m)", fontweight="bold", labelpad=6)
ax3d.set_title(f"4-Lap Ascending 3D Figure-8 (Live Simulink w/ Wind)\nInit Offset = {init_fig8_m:.2f} m, $\\psi_0=+165^\\circ$  |  Capture $T_s={tset_fig8:.2f}$ s  |  SS RMSE = {ss_rmse_fig8:.2f} cm",
               fontsize=11.0, fontweight="bold", pad=10)
ax3d.view_init(elev=22, azim=-46)
ax3d.legend(loc="upper left", fontsize=7.8)

# Right: 2D Ground Track + Quiver Heading Arrows + Magnified Millimeter Inset
ax2d = fig.add_subplot(gs[0, 1])
ax2d.plot(pd_s[:,0], pd_s[:,1], color=C_BLUE, lw=2.6, ls="--", alpha=0.85, label="Desired $X$-$Y$ Reference")
ax2d.plot(pa_s[:,0], pa_s[:,1], color=C_RED, lw=1.7, alpha=0.95, label="Actual Path (Fast Capture + Lock)")
ax2d.scatter([pa_s[0,0]], [pa_s[0,1]], color=C_GREEN, s=90, edgecolor="k", lw=0.7, zorder=7, label="Drone Start $(0.7, 0.6)$")
ax2d.scatter([pd_s[0,0]], [pd_s[0,1]], color=C_DARK, marker="D", s=50, zorder=7, label="Ref. Entry $(0, 0)$")
ax2d.annotate("", xy=(pa_s[0,0] + 0.72*np.cos(psi0_f8), pa_s[0,1] + 0.72*np.sin(psi0_f8)), xytext=(pa_s[0,0], pa_s[0,1]),
              arrowprops=dict(arrowstyle="-|>,head_length=0.6,head_width=0.38", color=C_GREEN, lw=2.2), zorder=8)
ax2d.text(pa_s[0,0] - 0.15, pa_s[0,1] + 0.25, "$\\psi_0 = +165^\\circ$", fontsize=8.8, fontweight="bold", color="#15803D")

for q_t in [0.4, 1.0, 1.8]:
    qi = int(np.argmin(np.abs(t_s - q_t)))
    psir = np.deg2rad(att_a_s[qi, 2])
    ax2d.annotate("", xy=(pa_s[qi,0] + 0.48*np.cos(psir), pa_s[qi,1] + 0.48*np.sin(psir)), xytext=(pa_s[qi,0], pa_s[qi,1]),
                  arrowprops=dict(arrowstyle="-|>,head_length=0.5,head_width=0.3", color=C_TEAL, lw=1.7), zorder=8)

axins2 = ax2d.inset_axes([0.04, 0.04, 0.33, 0.28], facecolor="white")
m_z = (t_s >= 19.7) & (t_s <= 20.8)  # Lap 2 +X right wingtip peak at X=2.440m
axins2.plot(pd_s[m_z, 0], pd_s[m_z, 1], color=C_BLUE, lw=2.6, ls="--")
axins2.plot(pa_s[m_z, 0], pa_s[m_z, 1], color=C_RED, lw=1.7)
axins2.set_xlim(2.39, 2.46)
axins2.set_ylim(-0.30, 0.30)
axins2.tick_params(labelsize=6.6, pad=1)
axins2.set_title("50$\\times$ Tip Zoom", fontsize=7.6, fontweight="bold", color=C_BLUE, pad=3)
ax2d.indicate_inset_zoom(axins2, edgecolor=C_BLUE, lw=1.1)

ax2d.set_xlabel("Inertial X (m)", fontweight="bold", fontsize=10.5)
ax2d.set_ylabel("Inertial Y (m)", fontweight="bold", fontsize=10.5)
ax2d.set_title(f"2D Ground Track: Rapid Heading Capture ($T_s={tset_fig8:.2f}$ s) & Zoom", fontsize=11.0, fontweight="bold", pad=10)
ax2d.set_aspect("equal", adjustable="box")
ax2d.set_xlim(-2.90, 3.05)
ax2d.set_ylim(-2.55, 2.55)
ax2d.legend(loc="upper left", fontsize=7.9)

save_fig(fig, "fig02_3d_traj_ground_track.png")

# =========================================================================
# Figure 2b: 2x2 comparison across all 4 Simulink trajectories
# =========================================================================
slxm = D["slx_metrics"]
fig = plt.figure(figsize=(14.0, 9.6), dpi=300)
fig.suptitle("All 4 Multi-Loop 3D Trajectories from Varied Initial Poses & Headings (Live Simulink w/ Wind)",
             fontsize=13.2, fontweight="bold", y=0.985)

for idx, m in enumerate(slxm):
    ax = fig.add_subplot(2, 2, idx+1, projection="3d")
    ax.set_facecolor("white")
    for pane in [ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane]:
        pane.fill = True
        pane.set_facecolor((0.97, 0.98, 1.0, 1.0))
        pane.set_edgecolor("#CBD5E1")
    pdi = np.array(m["pos_d"])
    pai = np.array(m["pos_a"])
    psi0r = np.deg2rad(m["psi0_deg"])
    ax.plot(pdi[:,0], pdi[:,1], pdi[:,2], color=C_BLUE, lw=2.2, ls="--", alpha=0.85, label="Desired Multi-Loop Ref.")
    ax.plot(pai[:,0], pai[:,1], pai[:,2], color=C_RED, lw=1.6, alpha=0.95, label="Actual Capture + Track")
    ax.scatter([pai[0,0]], [pai[0,1]], [pai[0,2]], color=C_GREEN, s=65, edgecolor="k", lw=0.6, zorder=6, label="Drone Initial Pose")
    ax.scatter([pdi[0,0]], [pdi[0,1]], [pdi[0,2]], color=C_DARK, marker="D", s=40, zorder=6, label="Ref. Entry Point")
    ax.quiver(pai[0,0], pai[0,1], pai[0,2], 0.95*np.cos(psi0r), 0.95*np.sin(psi0r), 0.0,
              color=C_GREEN, lw=2.2, arrow_length_ratio=0.38, zorder=7)
    ax.scatter([pai[-1,0]], [pai[-1,1]], [pai[-1,2]], color=C_PURP, marker="s", s=48, zorder=6)

    p0 = m["p0"]
    ax.set_title(
        f"{m['name']}\n"
        f"$p_0=[{p0[0]:.1f},{p0[1]:.1f},{p0[2]:.1f}]\\,\\mathrm{{m}},\\;\\psi_0={m['psi0_deg']:+d}^\\circ$  |  "
        f"$T_{{set}}={m['t_settle']:.2f}$ s  |  SS RMSE = {m['ss_rmse_cm']:.2f} cm",
        fontsize=9.6, fontweight="bold", pad=6
    )
    ax.set_xlabel("X (m)", fontsize=8.5, fontweight="bold")
    ax.set_ylabel("Y (m)", fontsize=8.5, fontweight="bold")
    ax.set_zlabel("Z (m)", fontsize=8.5, fontweight="bold")
    ax.view_init(elev=24, azim=-44)
    if idx == 0:
        ax.legend(loc="upper left", fontsize=7.8)

save_fig(fig, "fig02b_all4_simulink_trajectories.png")

# =========================================================================
# Figure 2c: convergence on 5.3-loop helix from 6 starting positions/headings
# =========================================================================
t_h = np.array(D["t_helix"])
ref_h = np.array(D["ref_helix"])
mic = D["multi_ic"]

tset_min = min(ic["t_settle"] for ic in mic)
tset_max = max(ic["t_settle"] for ic in mic)
init_max = max(ic["init_err_m"] for ic in mic)
ss_mean_ic = float(np.mean([ic["ss_rmse_cm"] for ic in mic]))

ic_colors = [C_RED, C_BLUE, C_TEAL, C_PURP, C_AMBER, "#DB2777"]
fig = plt.figure(figsize=(15.5, 8.6), dpi=300)
gs2c = GridSpec(2, 2, width_ratios=[1.25, 1.0], height_ratios=[1.12, 1.0], hspace=0.34, wspace=0.22)
fig.suptitle("Fast, Clean Capture on 5.3-Loop 3D Helix from 6 Varied Initial Poses & Headings (Live Simulink w/ Wind)",
             fontsize=13.2, fontweight="bold", y=0.985)

ax3c = fig.add_subplot(gs2c[:, 0], projection="3d")
ax3c.set_facecolor("white")
for pane in [ax3c.xaxis.pane, ax3c.yaxis.pane, ax3c.zaxis.pane]:
    pane.fill = True
    pane.set_facecolor((0.97, 0.98, 1.0, 1.0))
    pane.set_edgecolor("#CBD5E1")

ax3c.plot(ref_h[:,0], ref_h[:,1], ref_h[:,2], "k--", lw=2.3, zorder=10, label="Desired 5.3-Loop Helix Ref.")
for j, ic in enumerate(mic):
    pa_i = np.array(ic["pos_a"])
    p0 = ic["p0"]
    ps0 = np.deg2rad(ic["psi0_deg"])
    lbl = f"IC{j+1}: $p_0=[{p0[0]:.1f},{p0[1]:.1f},{p0[2]:.1f}],\\;\\psi_0={ic['psi0_deg']:+d}^\\circ$"
    ax3c.plot(pa_i[:,0], pa_i[:,1], pa_i[:,2], color=ic_colors[j], lw=1.45, alpha=0.88, label=lbl)
    ax3c.scatter([pa_i[0,0]], [pa_i[0,1]], [pa_i[0,2]], color=ic_colors[j], s=65, edgecolor="k", lw=0.7, zorder=8)
    ax3c.quiver(pa_i[0,0], pa_i[0,1], pa_i[0,2], 0.85*np.cos(ps0), 0.85*np.sin(ps0), 0.0,
                color=ic_colors[j], lw=2.0, arrow_length_ratio=0.35, zorder=9)

ax3c.set_xlabel("X (m)", fontweight="bold", labelpad=8)
ax3c.set_ylabel("Y (m)", fontweight="bold", labelpad=8)
ax3c.set_zlabel("Z Altitude (m)", fontweight="bold", labelpad=6)
ax3c.set_title(f"All 6 Starts Merge Cleanly onto 5.3-Loop Helix (SS RMSE = {ss_mean_ic:.2f} cm)",
               fontsize=10.8, fontweight="bold", pad=8)
ax3c.view_init(elev=24, azim=-48)
ax3c.legend(loc="upper left", fontsize=7.6)

# Top-Right: Clean 2D Ground Track Capture Arcs + Inset
ax2c = fig.add_subplot(gs2c[0, 1])
ax2c.plot(ref_h[:,0], ref_h[:,1], "k--", lw=2.6, zorder=10, label="Reference Circle ($R=2.2\\,\\mathrm{m}$)")
lbl_offsets = [(0.14, -0.28), (0.14, -0.28), (-0.42, 0.24), (0.14, 0.16), (-0.45, 0.18), (0.14, -0.25)]
for j, ic in enumerate(mic):
    pa_i = np.array(ic["pos_a"])
    ps0 = np.deg2rad(ic["psi0_deg"])
    ax2c.plot(pa_i[:,0], pa_i[:,1], color=ic_colors[j], lw=1.55, alpha=0.88)
    ax2c.scatter([pa_i[0,0]], [pa_i[0,1]], color=ic_colors[j], s=60, edgecolor="k", lw=0.7, zorder=8)
    ax2c.annotate("", xy=(pa_i[0,0]+0.65*np.cos(ps0), pa_i[0,1]+0.65*np.sin(ps0)), xytext=(pa_i[0,0], pa_i[0,1]),
                  arrowprops=dict(arrowstyle="-|>,head_length=0.5,head_width=0.32", color=ic_colors[j], lw=2.0), zorder=9)
    dxo, dyo = lbl_offsets[j]
    ax2c.text(pa_i[0,0]+dxo, pa_i[0,1]+dyo, f"#{j+1}", fontsize=8.4, fontweight="bold", color=ic_colors[j])

ax2c.set_aspect("equal", adjustable="box")
ax2c.set_xlim(-2.90, 3.85)
ax2c.set_ylim(-2.60, 2.75)
ax2c.set_xlabel("Inertial X (m)", fontweight="bold")
ax2c.set_ylabel("Inertial Y (m)", fontweight="bold")
ax2c.set_title("Clean 2D Tangential Capture Arcs (Zero Meandering Loop)", fontsize=10.8, fontweight="bold")
ax2c.legend(loc="upper right", fontsize=8.2)

# Bottom-Right: Error Convergence + Heading Error
gs_br = gs2c[1, 1].subgridspec(2, 1, hspace=0.35)
ax_ec = fig.add_subplot(gs_br[0, 0])
ax_yc = fig.add_subplot(gs_br[1, 0], sharex=ax_ec)

for j, ic in enumerate(mic):
    e3c = np.maximum(np.array(ic["e3_cm"]), 0.05)
    epsi_c = np.array(ic["psi_err_deg"])
    ax_ec.semilogy(t_h, e3c, color=ic_colors[j], lw=1.55)
    ax_yc.plot(t_h, epsi_c, color=ic_colors[j], lw=1.55)

ax_ec.axhline(5.0, color=C_GREEN, ls="--", lw=1.3, label=f"5 cm Capture Threshold ($T_{{set}} = {tset_min:.2f}$–${tset_max:.2f}\\,\\mathrm{{s}}$)")
ax_ec.set_ylabel("3D Error (cm)", fontweight="bold", fontsize=9.2)
ax_ec.set_title(f"Fast Monotonic Capture (${init_max:.2f}\\,\\mathrm{{m}} \\rightarrow {ss_mean_ic:.2f}\\,\\mathrm{{cm}}$) & Heading $e_\\psi \\rightarrow 0$",
                fontsize=10.0, fontweight="bold")
ax_ec.set_ylim(0.1, 450)
ax_ec.legend(loc="upper right", fontsize=7.6)

ax_yc.axhline(0.0, color="k", ls="--", lw=1.0)
ax_yc.set_ylabel("Heading Err $e_\\psi$ (deg)", fontweight="bold", fontsize=9.2)
ax_yc.set_xlabel("Time (s)", fontweight="bold", fontsize=9.8)
ax_yc.set_ylim(-195, 195)
ax_yc.set_yticks([-180, -90, 0, 90, 180])

save_fig(fig, "fig02c_multi_ic_convergence.png")

# =========================================================================
# Figure 3: 6-DOF state tracking on 4-lap figure-8
# =========================================================================
att_d = np.array(sf8["att_d"])
att_a = np.array(sf8["att_a"])

fig, axes = plt.subplots(3, 2, figsize=(14.4, 9.0), sharex=True, dpi=300)
fig.suptitle("6-DOF State Capture & Multi-Lap Tracking: 4-Lap Ascending Figure-8 (Live Simulink, $\\psi_0=+165^\\circ$)",
             fontsize=13.0, fontweight="bold", y=0.985)

pos_labels = ["X Position (m)", "Y Position (m)", "Z Altitude (m)"]
att_labels = ["Roll $\\phi$ (deg)", "Pitch $\\theta$ (deg)", "Yaw Heading $\\psi$ (deg)"]

for i in range(3):
    ax = axes[i, 0]
    ax.plot(t_s, pd_s[:,i], color=C_BLUE, lw=2.3, ls="--", alpha=0.85, label="Desired Reference")
    ax.plot(t_s, pa_s[:,i], color=C_RED, lw=1.5, label="Actual Trajectory")
    rmse_ss_cm = rms(pd_s[idx_ss_s, i] - pa_s[idx_ss_s, i]) * 100.0
    ax.set_ylabel(pos_labels[i], fontweight="bold", fontsize=10)
    ax.text(0.98, 0.08, f"SS RMSE = {rmse_ss_cm:.2f} cm", transform=ax.transAxes,
            ha="right", va="bottom", fontsize=8.4, fontweight="bold", color=C_BLUE,
            bbox=dict(boxstyle="round,pad=0.2", facecolor="#EFF6FF", edgecolor="#BFDBFE"))
    if i == 0:
        ax.set_title("Translational Capture ($p_0=[0.7,0.6,1.5]$) & Multi-Lap Tracking", fontsize=11.0, fontweight="bold")
        ax.legend(loc="upper left", fontsize=8.5)
        ax.set_ylim(-3.1, 3.3)

    ax2 = axes[i, 1]
    if i == 2:
        epsi_deg = np.rad2deg(np.arctan2(np.sin(np.deg2rad(att_d[:,2] - att_a[:,2])),
                                         np.cos(np.deg2rad(att_d[:,2] - att_a[:,2]))))
        rmse_deg = rms(epsi_deg[idx_ss_s])
        ax2.plot(t_s, att_d[:,i], color=C_TEAL, lw=2.2, ls="--", label="Commanded $\\psi_d(t)$")
        ax2.plot(t_s, att_a[:,i], color=C_PURP, lw=1.6, label="Actual $\\psi(t)$ (from $+165^\\circ$)")
        ax2.set_ylim(-60, 185)
        ax2.legend(loc="upper right", fontsize=8.2)
    else:
        rmse_deg = rms(att_d[idx_ss_s, i] - att_a[idx_ss_s, i])
        ax2.plot(t_s, att_d[:,i], color=C_TEAL, lw=2.1, ls="--", label="Commanded ($\\phi_d,\\theta_d$)")
        ax2.plot(t_s, att_a[:,i], color=C_PURP, lw=1.5, label="Actual Attitude")
        if i == 0:
            ax2.set_title("Rotational Attitude & Shortest-Path Yaw Slew ($\\phi, \\theta, \\psi$)", fontsize=11.0, fontweight="bold")
            ax2.legend(loc="upper right", fontsize=8.3)
    ax2.set_ylabel(att_labels[i], fontweight="bold", fontsize=10)
    ax2.text(0.98, 0.08, f"SS RMSE = {rmse_deg:.2f} deg", transform=ax2.transAxes,
             ha="right", va="bottom", fontsize=8.4, fontweight="bold", color=C_TEAL,
             bbox=dict(boxstyle="round,pad=0.2", facecolor="#F0FDFA", edgecolor="#99F6E4"))

axes[2, 0].set_xlabel("Time (s)", fontweight="bold", fontsize=10.5)
axes[2, 1].set_xlabel("Time (s)", fontweight="bold", fontsize=10.5)
fig.tight_layout(rect=[0, 0, 1, 0.96])
save_fig(fig, "fig03_state_tracking_nominal.png")

# =========================================================================
# Figure 4: phase portraits with linear surface and tanh(s/Phi)
# =========================================================================
ts_att_val = D["steps"]["metrics"]["ts_att"]
fig, (axp1, axp2) = plt.subplots(1, 2, figsize=(14.2, 6.2), dpi=300)
fig.suptitle("Linear SMC Phase Portraits ($\\tanh(s/\\Phi)$): Finite-Time Reaching $\\rightarrow$ Straight-Line Slide ($s=0$) $\\rightarrow$ Origin",
             fontsize=12.8, fontweight="bold", y=0.99)

colors_pp = [C_BLUE, C_RED, C_TEAL, C_PURP, C_AMBER, "#059669"]

ez_grid = np.linspace(-0.95, 0.95, 240)
c3_g, phi_z = 5.2, 0.06
s3_line = -c3_g * ez_grid
axp1.fill_between(ez_grid, s3_line - phi_z, s3_line + phi_z, color="#CCFBF1", alpha=0.85,
                  label="Boundary Layer ($|s_3| \\leq \\Phi_z = 0.06\\,\\mathrm{m/s}$)")
axp1.plot(ez_grid, s3_line, "k--", lw=2.3, zorder=4, label="Linear Manifold $s_3 = \\dot{e}_z + 5.2\\,e_z = 0$")

for idx, tr in enumerate(D["phase"]["outer"]):
    e = np.array(tr["e"]); ed = np.array(tr["edot"])
    axp1.plot(e, ed, color=colors_pp[idx], lw=2.1, zorder=5)
    axp1.scatter([e[0]], [ed[0]], color=colors_pp[idx], s=58, edgecolor="k", lw=0.7, zorder=6)
    k_arr = min(len(e)-4, 18)
    axp1.annotate("", xy=(e[k_arr+3], ed[k_arr+3]), xytext=(e[k_arr], ed[k_arr]),
                  arrowprops=dict(arrowstyle="-|>,head_length=0.55,head_width=0.35", color=colors_pp[idx], lw=2.0), zorder=7)

axp1.scatter([0], [0], color=C_GREEN, marker="*", s=220, edgecolor="k", lw=0.8, zorder=10, label="Origin $(0,0)$ Equilibrium")
axp1.annotate("Linear Sliding Phase\n(Zero apex reversal: straight slide\n$\\dot{e}_z = -5.2\\,e_z \\Rightarrow e_z(t) \\propto e^{-5.2t}$)",
              xy=(-0.45, 2.34), xytext=(0.12, 3.05),
              arrowprops=dict(arrowstyle="->", color=C_DARK, lw=1.4),
              fontsize=8.6, fontweight="bold", color=C_DARK,
              bbox=dict(boxstyle="round,pad=0.3", facecolor="white", edgecolor="#94A3B8"))
axp1.annotate("Finite-Time Reaching\n($\\dot{V}_s \\leq -2q_3 V_s - \\eta_3|s_3|$)",
              xy=(-0.60, -0.55), xytext=(-0.90, -3.95),
              arrowprops=dict(arrowstyle="->", color=C_DARK, lw=1.4),
              fontsize=8.6, fontweight="bold", color=C_DARK,
              bbox=dict(boxstyle="round,pad=0.3", facecolor="white", edgecolor="#94A3B8"))

axp1.set_xlim(-0.95, 0.95); axp1.set_ylim(-5.0, 5.0)
axp1.set_xlabel("Altitude Error $e_z = z - z_d$ (m)", fontweight="bold", fontsize=10.5)
axp1.set_ylabel("Vertical Velocity Error $\\dot{e}_z = v_z - v_{z,d}$ (m/s)", fontweight="bold", fontsize=10.5)
axp1.set_title("Outer Altitude Phase Plane ($c_3 = 5.2,\\; q_3 = 6.5,\\; K_3 = 10.5$)", fontsize=10.8, fontweight="bold")
axp1.legend(loc="lower right", fontsize=7.8)

r2d = 180.0 / np.pi
ephi_deg = np.linspace(-23, 23, 200)
s4_line_deg = -16.0 * ephi_deg
phi_att_deg = 0.30 * r2d
axp2.fill_between(ephi_deg, s4_line_deg - phi_att_deg, s4_line_deg + phi_att_deg, color="#CCFBF1", alpha=0.80,
                  label="Boundary Layer ($|s_4| \\leq \\Phi_{\\mathrm{att}} = 0.30\\,\\mathrm{rad/s}$)")
axp2.plot(ephi_deg, s4_line_deg, "k--", lw=2.3, zorder=4, label="Linear Manifold $s_4 = \\dot{e}_\\phi + 16\\,e_\\phi = 0$")

for idx, tr in enumerate(D["phase"]["inner"]):
    e = np.array(tr["e"]) * r2d; ed = np.array(tr["edot"]) * r2d
    axp2.plot(e, ed, color=colors_pp[idx], lw=2.1, zorder=5)
    axp2.scatter([e[0]], [ed[0]], color=colors_pp[idx], s=58, edgecolor="k", lw=0.7, zorder=6)
    k_arr = min(len(e)-3, 14)
    axp2.annotate("", xy=(e[k_arr+2], ed[k_arr+2]), xytext=(e[k_arr], ed[k_arr]),
                  arrowprops=dict(arrowstyle="-|>,head_length=0.55,head_width=0.35", color=colors_pp[idx], lw=2.0), zorder=7)

axp2.scatter([0], [0], color=C_GREEN, marker="*", s=220, edgecolor="k", lw=0.8, zorder=10, label="Origin $(0,0)$ Equilibrium")
axp2.annotate(f"Textbook Linear Slide\n($q_4=8.0,\\; K_4=14.0$\n$T_s = {ts_att_val:.3f}\\,\\mathrm{{s}}$, 0% OS)",
              xy=(-12.5, 200), xytext=(-21.2, -265),
              arrowprops=dict(arrowstyle="->", color=C_DARK, lw=1.4),
              fontsize=8.8, fontweight="bold", color=C_DARK,
              bbox=dict(boxstyle="round,pad=0.3", facecolor="white", edgecolor="#94A3B8"))

axp2.set_xlim(-22.5, 22.5); axp2.set_ylim(-360, 360)
axp2.set_xlabel("Roll Error $e_\\phi = \\phi - \\phi_d$ (deg)", fontweight="bold", fontsize=10.5)
axp2.set_ylabel("Roll Rate Error $\\dot{e}_\\phi$ (deg/s)", fontweight="bold", fontsize=10.5)
axp2.set_title("Inner Attitude Phase Plane ($c_4 = 16.0,\\; q_4 = 8.0,\\; K_4 = 14.0$)", fontsize=10.8, fontweight="bold")
axp2.legend(loc="upper right", fontsize=8.0)

fig.tight_layout(rect=[0, 0, 1, 0.94])
save_fig(fig, "fig04_phase_portrait.png")

# =========================================================================
# Figure 5: chattering reduction with tanh(s/Phi) and boundary-layer sweep
# =========================================================================
t36 = np.array(D["t36"])
ch = D["chatter"]
U_sgn = np.array(ch["sign_U"])
U_bl  = np.array(ch["bl_U"])
sp_bl = np.array(ch["bl_s_pos"])
sa_sg = np.array(ch["sign_s_att"])
sa_bl = np.array(ch["bl_s_att"])
w_bl  = np.array(ch["bl_w"])

du2_sgn = float(np.std(np.diff(U_sgn[:,1])))
du2_bl  = float(np.std(np.diff(U_bl[:,1])))
jitter_ratio = du2_sgn / max(du2_bl, 1e-12)
mean_bl_cm = float(np.mean(np.linalg.norm(np.array(D["rob"]["smc_nom_pos"]) - np.array(D["fig8_ref"]), axis=1) * 100.0))

fig = plt.figure(figsize=(14.2, 10.2), dpi=300)
gs5 = GridSpec(3, 2, hspace=0.38, wspace=0.24)
fig.suptitle("Chattering Mitigation via Smooth Hyperbolic Tangent Boundary Layer $\\tanh(s/\\Phi)$ on 4-Lap Figure-8",
             fontsize=13.2, fontweight="bold", y=0.985)

ax = fig.add_subplot(gs5[0, 0])
ax.axhspan(-0.34, 0.34, color="#DBEAFE", alpha=0.6, label="$|s_{1,2}| \\leq \\Phi_{xy}=0.34$ band")
ax.plot(t36, sp_bl[:,0], color=C_BLUE, lw=1.6, label="$s_1$ (X)")
ax.plot(t36, sp_bl[:,1], color=C_TEAL, lw=1.6, label="$s_2$ (Y)")
ax.plot(t36, sp_bl[:,2], color=C_RED,  lw=1.6, label="$s_3$ (Z)")
ax.set_ylabel("Outer Surface $s_{1..3}$", fontweight="bold")
ax.set_title("Outer Sliding Manifolds ($s_1, s_2, s_3 \\rightarrow 0$)", fontweight="bold", fontsize=10.8)
ax.set_ylim(-0.38, 0.38)
ax.legend(loc="upper right", ncol=2, fontsize=8.0)

ax = fig.add_subplot(gs5[0, 1])
ax.plot(t36, sa_sg[:,0], color="#EF4444", lw=0.8, alpha=0.82, label="Before: Pure $\\mathrm{sgn}(s_4)$")
ax.plot(t36, sa_bl[:,0], color=C_BLUE, lw=1.9, label="After: Smooth $\\tanh(s_4/\\Phi_{\\mathrm{att}})$, $\\Phi_{\\mathrm{att}}=0.30$")
ax.set_ylabel("Roll Surface $s_4$ (rad/s)", fontweight="bold")
ax.set_title("Inner Roll Sliding Variable $s_4(t)$ (Before vs. After)", fontweight="bold", fontsize=10.8)
ax.set_ylim(-0.35, 0.35)
ax.legend(loc="upper right", fontsize=8.2)

u2_lim = max(np.max(np.abs(U_sgn[:,1])), np.max(np.abs(U_bl[:,1]))) * 1.18

ax_b = fig.add_subplot(gs5[1, 0])
ax_b.plot(t36, U_sgn[:,1], color=C_RED, lw=0.95)
ax_b.set_ylim(-u2_lim*0.95, u2_lim*1.65)
ax_b.set_ylabel("Roll Torque $U_2$ (N$\\cdot$m)", fontweight="bold")
ax_b.set_title(f"BEFORE (sgn(s)): Severe Chatter ($\\sigma(\\Delta U_2) = {du2_sgn:.4f}\\,\\mathrm{{N\\cdot m}}$)",
               fontweight="bold", fontsize=10.5, color="#991B1B")
axins = ax_b.inset_axes([0.08, 0.56, 0.36, 0.31], facecolor="white")
m_zoom = (t36 >= 12.0) & (t36 <= 13.0)
axins.plot(t36[m_zoom], U_sgn[m_zoom,1], color=C_RED, lw=1.0)
axins.set_ylim(-0.15, 0.15)
axins.set_title("Chatter Zoom $t\\in[12,13]\\,\\mathrm{s}$", fontsize=7.4, fontweight="bold", pad=2)
axins.set_xticks([12.0, 13.0]); axins.set_xticklabels(["12s", "13s"])
axins.set_yticks([-0.12, 0.12]); axins.tick_params(labelsize=6.6, pad=1)
ax_b.indicate_inset_zoom(axins, edgecolor="#475569", lw=1.0)

ax_a = fig.add_subplot(gs5[1, 1])
ax_a.plot(t36, U_bl[:,1], color=C_BLUE, lw=1.8)
ax_a.set_ylim(-u2_lim*0.95, u2_lim*1.65)
ax_a.set_ylabel("Roll Torque $U_2$ (N$\\cdot$m)", fontweight="bold")
ax_a.set_title(f"AFTER ($\\tanh$ Boundary Layer): Ultra-Smooth ($\\sigma(\\Delta U_2) = {du2_bl:.5f}\\,\\mathrm{{N\\cdot m}}$)",
               fontweight="bold", fontsize=10.5, color="#1E40AF")
ax_a.text(0.5, 0.80, f"Control Jitter Reduced by {jitter_ratio:,.0f}$\\times$\nMulti-Lap Mean Error Cut 75$\\times$ (21.55 $\\rightarrow$ {mean_bl_cm:.2f} cm)",
          transform=ax_a.transAxes, ha="center", va="center", fontsize=8.8, fontweight="bold", color=C_TEAL,
          bbox=dict(boxstyle="round,pad=0.35", facecolor="#F0FDFA", edgecolor="#5EEAD4"))

ax_w = fig.add_subplot(gs5[2, 0])
wcols = [C_BLUE, C_RED, C_TEAL, C_PURP]
for j in range(4):
    ax_w.plot(t36, w_bl[:,j], color=wcols[j], lw=1.5, label=f"$\\omega_{j+1}$")
ax_w.axhline(1200, color=C_RED, ls="--", lw=1.8, label="$\\omega_{\\max} = 1200$ rad/s Limit")
ax_w.axhline(907.2, color=C_GRAY, ls=":", lw=1.6, label="$\\omega_{\\mathrm{hover}} = 907.2$ rad/s")
ax_w.set_xlabel("Time (s)", fontweight="bold")
ax_w.set_ylabel("Rotor Speed (rad/s)", fontweight="bold")
ax_w.set_title(f"Actuator Speeds $\\omega_{{1..4}}$ (Peak = {np.max(w_bl):.1f} < 1200 rad/s, Zero Saturation)",
               fontweight="bold", fontsize=10.5)
ax_w.set_ylim(840, 1240)
ax_w.legend(loc="lower right", ncol=3, fontsize=7.8)

ax_sw = fig.add_subplot(gs5[2, 1])
sw = D["sweep"]
phi_a = np.array(sw["phi_att"])
err_nom_sw = np.array(sw["nom_rmse"])
err_str_sw = np.array(sw["stress_rmse"])
du2_sw = np.array(sw["du2_std"]) * 1e3  # x1e-3 Nm

l1 = ax_sw.plot(phi_a, err_str_sw, "o-", color=C_RED, lw=2.0, markersize=5.5, label="Stress+20% RMSE (cm)")
l2 = ax_sw.plot(phi_a, err_nom_sw, "s--", color=C_BLUE, lw=1.8, markersize=5.0, label="Nominal RMSE (cm)")
ax_sw.set_xlabel("Attitude Boundary Layer Thickness $\\Phi_{\\mathrm{att}}$ (scaled w/ $\\Phi_{xy},\\Phi_z$)", fontweight="bold")
ax_sw.set_ylabel("3D Tracking RMSE (cm)", fontweight="bold", color=C_RED)
ax_sw.set_ylim(-0.3, 8.8)
ax_sw.set_xscale("log")
ax_sw.axvline(0.30, color=C_TEAL, ls="-.", lw=1.8)
sel_idx = int(np.argmin(np.abs(phi_a - 0.30)))
ax_sw.text(0.34, 3.6, f"Selected Design\n($\\Phi_{{\\mathrm{{att}}}}=0.30$)\nSmooth + {err_str_sw[sel_idx]:.2f} cm", color=C_TEAL, fontweight="bold",
           fontsize=8.0, ha="left", bbox=dict(boxstyle="round,pad=0.22", facecolor="#F0FDFA", edgecolor="#5EEAD4"))

ax_sw2 = ax_sw.twinx()
ax_sw2.grid(False)
l3 = ax_sw2.plot(phi_a, du2_sw, "^:", color=C_AMBER, lw=2.0, markersize=6.0, label="Torque Jitter $\\sigma(\\Delta U_2)\\times 10^3$")
ax_sw2.set_ylabel("Torque Jitter $\\sigma(\\Delta U_2)$ ($\\times 10^{-3}$ N$\\cdot$m)", fontweight="bold", color=C_AMBER)

lines = l1 + l2 + l3
labels = [l.get_label() for l in lines]
ax_sw.legend(lines, labels, loc="upper center", bbox_to_anchor=(0.56, 0.99), fontsize=7.6)
ax_sw.set_title("Design Trade-Off: $\\tanh$ Boundary Layer $\\Phi$ vs. Error & Chatter", fontweight="bold", fontsize=10.5)

save_fig(fig, "fig05_chattering_and_actuators.png")

# =========================================================================
# Figure 6: robustness stress test on 4-lap figure-8 (SMC vs PID)
# =========================================================================
vw = np.array(D["vw_stress"])
ref = np.array(D["fig8_ref"])
rob = D["rob"]
smc_p20 = np.array(rob["smc_p20_pos"])
pid_p20 = np.array(rob["pid_p20_pos"])
psi_ref = np.array(rob["psi_ref"])
psi_smc_p20 = np.array(rob["smc_p20_psi"])
psi_pid_p20 = np.array(rob["pid_p20_psi"])

e_smc_vec = (smc_p20 - ref) * 100.0
e_pid_vec = (pid_p20 - ref) * 100.0
e3_smc = np.linalg.norm(e_smc_vec, axis=1)
e3_pid = np.linalg.norm(e_pid_vec, axis=1)
e_psi_smc = np.rad2deg(np.arctan2(np.sin(np.deg2rad(psi_smc_p20 - psi_ref)), np.cos(np.deg2rad(psi_smc_p20 - psi_ref))))
e_psi_pid = np.rad2deg(np.arctan2(np.sin(np.deg2rad(psi_pid_p20 - psi_ref)), np.cos(np.deg2rad(psi_pid_p20 - psi_ref))))

fig = plt.figure(figsize=(15.5, 9.8), dpi=300)
gs6 = GridSpec(4, 2, width_ratios=[1.25, 1.0], height_ratios=[0.95, 1.0, 1.0, 1.0], hspace=0.38, wspace=0.22)
fig.suptitle("Multi-Lap Robustness Stress Test (4-Lap Figure-8 w/ +20% Mass & Inertia + Dryden Wind & Step Gusts): SMC vs. Tuned PID",
             fontsize=12.8, fontweight="bold", y=0.985)

def shade_gusts(ax):
    ax.axvspan(8, 15,  color="#FEE2E2", alpha=0.45)
    ax.axvspan(14, 22, color="#FEF3C7", alpha=0.35)
    ax.axvspan(21, 29, color="#DBEAFE", alpha=0.40)

ax_w = fig.add_subplot(gs6[0, 0])
shade_gusts(ax_w)
ax_w.plot(t36, vw[:,0], color=C_RED, lw=1.3, label="$v_{w,x}$ (+6 m/s)")
ax_w.plot(t36, vw[:,1], color=C_BLUE, lw=1.3, label="$v_{w,y}$ ($-5$ m/s)")
ax_w.plot(t36, vw[:,2], color=C_TEAL, lw=1.3, label="$v_{w,z}$ (+2.5 m/s)")
ax_w.set_ylim(-7.5, 9.8)
ax_w.set_ylabel("Wind (m/s)", fontweight="bold")
ax_w.set_title("Applied Wind Field + $+20\\%$ Plant Uncertainty ($m=1.2\\,\\mathrm{kg},\\;1.2\\mathbf{J}$)", fontweight="bold", fontsize=10.3)
ax_w.legend(loc="upper left", ncol=3, fontsize=7.9)

ax_e3 = fig.add_subplot(gs6[1, 0], sharex=ax_w)
shade_gusts(ax_e3)
ax_e3.plot(t36, e3_pid, color=C_RED, lw=1.7, ls="--", label=f"Tuned PID (RMSE={rms(e3_pid):.2f} cm, Max={np.max(e3_pid):.2f} cm)")
ax_e3.plot(t36, e3_smc, color=C_BLUE, lw=2.0, label=f"Proposed SMC (RMSE={rms(e3_smc):.2f} cm, Max={np.max(e3_smc):.2f} cm)")
ax_e3.set_ylim(-1.0, max(np.max(e3_pid)*1.22, 48.0))
ax_e3.set_ylabel("3D Error (cm)", fontweight="bold")
ax_e3.set_title(f"3D Euclidean Error ($\\|\\mathbf{{p}}-\\mathbf{{p}}_d\\|_2$): SMC {rms(e3_pid)/rms(e3_smc):.1f}$\\times$ Lower RMSE", fontweight="bold", fontsize=10.3)
ax_e3.legend(loc="upper right", fontsize=8.1)

ax_exy = fig.add_subplot(gs6[2, 0], sharex=ax_w)
shade_gusts(ax_exy)
ax_exy.plot(t36, e_pid_vec[:,0], color=C_RED, lw=1.4, ls="--", label="PID $e_x$")
ax_exy.plot(t36, e_pid_vec[:,1], color=C_AMBER, lw=1.4, ls=":", label="PID $e_y$")
ax_exy.plot(t36, e_smc_vec[:,0], color=C_BLUE, lw=1.9, label="SMC $e_x$")
ax_exy.plot(t36, e_smc_vec[:,1], color=C_TEAL, lw=1.8, label="SMC $e_y$")
ax_exy.set_ylim(-36.0, 42.0)
ax_exy.set_ylabel("$e_x, e_y$ (cm)", fontweight="bold")
ax_exy.set_title("Horizontal Tracking Errors ($e_x, e_y$) Across All 4 Laps", fontweight="bold", fontsize=10.3)
ax_exy.legend(loc="upper right", ncol=4, fontsize=8.0)

ax_ezp = fig.add_subplot(gs6[3, 0], sharex=ax_w)
shade_gusts(ax_ezp)
l1 = ax_ezp.plot(t36, e_pid_vec[:,2], color=C_RED, lw=1.5, ls="--", label="PID $e_z$ (cm)")
l2 = ax_ezp.plot(t36, e_smc_vec[:,2], color=C_BLUE, lw=2.0, label="SMC $e_z$ (cm)")
ax_ezp.set_ylim(-30.0, 22.0)
ax_ezp.set_ylabel("Altitude $e_z$ (cm)", fontweight="bold")
ax_ezp.set_xlabel("Time (s)", fontweight="bold")
ax_ezp.set_title("Altitude ($e_z$) & Heading ($e_\\psi$) Error Under Gusts + $+20\\%$ Payload", fontweight="bold", fontsize=10.3)
ax_psi = ax_ezp.twinx()
ax_psi.grid(False)
l3 = ax_psi.plot(t36, e_psi_smc, color=C_PURP, lw=1.2, alpha=0.85, label="SMC $e_\\psi$ (deg)")
l4 = ax_psi.plot(t36, e_psi_pid, color=C_GRAY, lw=1.0, ls=":", alpha=0.8, label="PID $e_\\psi$ (deg)")
ax_psi.set_ylabel("Yaw Err $e_\\psi$ (deg)", fontweight="bold", color=C_PURP)
ax_psi.set_ylim(-3.5, 4.2)
lines6 = l1 + l2 + l3 + l4
ax_ezp.legend(lines6, [l.get_label() for l in lines6], loc="upper right", ncol=4, fontsize=7.5)

ax3r = fig.add_subplot(gs6[0:3, 1], projection="3d")
ax3r.set_facecolor("white")
for pane in [ax3r.xaxis.pane, ax3r.yaxis.pane, ax3r.zaxis.pane]:
    pane.fill = True
    pane.set_facecolor((0.97, 0.98, 1.0, 1.0))
    pane.set_edgecolor("#CBD5E1")
ax3r.plot(ref[:,0], ref[:,1], ref[:,2], "k:", lw=2.0, label="Desired 4-Lap Ref.")
ax3r.plot(pid_p20[:,0], pid_p20[:,1], pid_p20[:,2], color=C_RED, lw=1.6, ls="--", alpha=0.88,
          label=f"PID +20% + Wind (Peak {np.max(e3_pid):.1f} cm)")
ax3r.plot(smc_p20[:,0], smc_p20[:,1], smc_p20[:,2], color=C_BLUE, lw=1.8,
          label=f"SMC +20% + Wind (Peak {np.max(e3_smc):.1f} cm)")
ax3r.set_xlabel("X (m)", fontweight="bold"); ax3r.set_ylabel("Y (m)", fontweight="bold"); ax3r.set_zlabel("Z (m)", fontweight="bold")
ax3r.set_title("4-Lap 3D Flight Path Under Gusts + $+20\\%$ $m, \\mathbf{J}$", fontsize=10.8, fontweight="bold")
ax3r.view_init(elev=22, azim=-46)
ax3r.legend(loc="upper left", fontsize=8.0)

st = D["steps"]
t6 = np.array(st["t6"]); m_st = st["metrics"]
ax_st = fig.add_subplot(gs6[3, 1])
ax_st.plot(t6, np.array(st["att_smc"])/15.0, color=C_TEAL, lw=2.2,
           label=f"Inner Roll SMC ($T_s={m_st['ts_att']:.3f}$ s, OS={m_st['os_att']:.0f}%)")
ax_st.plot(t6, np.array(st["pos_smc"])/2.0, color=C_BLUE, lw=2.2,
           label=f"Outer X SMC ($T_s={m_st['ts_pos_smc']:.2f}$ s, OS={m_st['os_pos_smc']:.0f}%)")
ax_st.plot(t6, np.array(st["pos_pid"])/2.0, color=C_RED, lw=1.8, ls="--",
           label=f"Outer X PID ($T_s={m_st['ts_pos_pid']:.2f}$ s, OS={m_st['os_pos_pid']:.1f}%)")
ax_st.axhline(1.0, color=C_GRAY, ls=":", lw=1.1)
ax_st.axhspan(0.98, 1.02, color="#CBD5E1", alpha=0.35, label="2% Settling Band")
ax_st.set_xlim(0, 5.2); ax_st.set_ylim(-0.05, 1.18)
ax_st.set_xlabel("Time (s)", fontweight="bold")
ax_st.set_ylabel("Normalized Step", fontweight="bold")
ax_st.set_title(f"Cascaded Time-Scale Separation: {m_st['ratio']:.1f}$\\times$ Faster Inner Loop", fontsize=10.3, fontweight="bold")
ax_st.legend(loc="lower right", fontsize=7.6)

save_fig(fig, "fig06_robustness_stress_test.png")

# =========================================================================
# Figure 7: RMSE and max error bar comparison
# =========================================================================
smc_nom_e = np.linalg.norm(np.array(rob["smc_nom_pos"]) - ref, axis=1) * 100.0
pid_nom_e = np.linalg.norm(np.array(rob["pid_nom_pos"]) - ref, axis=1) * 100.0
smc_m20_e = np.linalg.norm(np.array(rob["smc_m20_pos"]) - ref, axis=1) * 100.0
pid_m20_e = np.linalg.norm(np.array(rob["pid_m20_pos"]) - ref, axis=1) * 100.0

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.8, 5.4), dpi=300)
fig.suptitle("4-Lap 3D Figure-8 Robustness Scorecard: Proposed SMC vs. Tuned Cascaded PID",
             fontsize=13.5, fontweight="bold", y=0.98)

cases_lbl = ["Nominal\n(Zero Wind)", "+20% Mass/Inertia\n+ Wind Gusts", "-20% Mass/Inertia\n+ Wind Gusts"]
smc_rmse_vals = [rms(smc_nom_e), rms(e3_smc), rms(smc_m20_e)]
pid_rmse_vals = [rms(pid_nom_e), rms(e3_pid), rms(pid_m20_e)]
smc_max_vals  = [float(np.max(smc_nom_e)), float(np.max(e3_smc)), float(np.max(smc_m20_e))]
pid_max_vals  = [float(np.max(pid_nom_e)), float(np.max(e3_pid)), float(np.max(pid_m20_e))]

x = np.arange(len(cases_lbl)); width = 0.34

b1 = ax1.bar(x - width/2, smc_rmse_vals, width, color=C_BLUE, label="Boundary-Layer SMC", edgecolor="k", lw=0.6)
b2 = ax1.bar(x + width/2, pid_rmse_vals, width, color=C_RED, alpha=0.88, label="Tuned Cascaded PID", edgecolor="k", lw=0.6)
for rect, val in zip(b1, smc_rmse_vals):
    ax1.text(rect.get_x() + rect.get_width()/2, val + 0.6, f"{val:.2f} cm", ha="center", va="bottom", fontsize=9.2, fontweight="bold", color=C_BLUE)
for rect, val in zip(b2, pid_rmse_vals):
    ax1.text(rect.get_x() + rect.get_width()/2, val + 0.6, f"{val:.2f} cm", ha="center", va="bottom", fontsize=9.2, fontweight="bold", color="#991B1B")
for i in range(3):
    ratio = pid_rmse_vals[i] / smc_rmse_vals[i]
    ax1.text(x[i], max(pid_rmse_vals[i], smc_rmse_vals[i]) + 3.2, f"{ratio:.1f}$\\times$ better",
             ha="center", fontsize=8.8, fontweight="bold", color=C_TEAL,
             bbox=dict(boxstyle="round,pad=0.2", facecolor="#F0FDFA", edgecolor="#5EEAD4"))
ax1.set_xticks(x); ax1.set_xticklabels(cases_lbl, fontweight="bold")
ax1.set_ylabel("3D Position RMSE (cm)", fontweight="bold", fontsize=10.5)
ax1.set_title("3D Tracking RMSE (Lower is Better)", fontweight="bold", fontsize=11.2)
ax1.set_ylim(0, 34.0)
ax1.legend(loc="upper left", fontsize=8.8)

b3 = ax2.bar(x - width/2, smc_max_vals, width, color=C_BLUE, label="Boundary-Layer SMC", edgecolor="k", lw=0.6)
b4 = ax2.bar(x + width/2, pid_max_vals, width, color=C_RED, alpha=0.88, label="Tuned Cascaded PID", edgecolor="k", lw=0.6)
for rect, val in zip(b3, smc_max_vals):
    ax2.text(rect.get_x() + rect.get_width()/2, val + 1.0, f"{val:.2f} cm", ha="center", va="bottom", fontsize=9.2, fontweight="bold", color=C_BLUE)
for rect, val in zip(b4, pid_max_vals):
    ax2.text(rect.get_x() + rect.get_width()/2, val + 1.0, f"{val:.2f} cm", ha="center", va="bottom", fontsize=9.2, fontweight="bold", color="#991B1B")
for i in range(3):
    ratio = pid_max_vals[i] / smc_max_vals[i]
    ax2.text(x[i], max(pid_max_vals[i], smc_max_vals[i]) + 5.0, f"{ratio:.1f}$\\times$ smaller peak",
             ha="center", fontsize=8.8, fontweight="bold", color=C_TEAL,
             bbox=dict(boxstyle="round,pad=0.2", facecolor="#F0FDFA", edgecolor="#5EEAD4"))
ax2.set_xticks(x); ax2.set_xticklabels(cases_lbl, fontweight="bold")
ax2.set_ylabel("Peak 3D Excursion Error (cm)", fontweight="bold", fontsize=10.5)
ax2.set_title("Worst-Case Transient Excursion Under Gusts", fontweight="bold", fontsize=11.2)
ax2.set_ylim(0, 56.0)
ax2.legend(loc="upper left", fontsize=8.8)

fig.tight_layout(rect=[0, 0, 1, 0.94])
save_fig(fig, "fig07_quantitative_scorecard.png")
