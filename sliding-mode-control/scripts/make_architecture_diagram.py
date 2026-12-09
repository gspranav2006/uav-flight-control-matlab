import os
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyArrowPatch

out_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "figures")
os.makedirs(out_dir, exist_ok=True)

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "mathtext.fontset": "stix",
    "figure.facecolor": "white",
    "axes.facecolor": "white",
})

fig, ax = plt.subplots(figsize=(15.0, 5.2), dpi=300)
ax.set_xlim(0, 108)
ax.set_ylim(0, 38)
ax.axis("off")

def draw_block(x, y, w, h, title, subtitle=""):
    rect = Rectangle((x, y), w, h, linewidth=1.3, edgecolor="#000000", facecolor="#FFFFFF", zorder=4)
    ax.add_patch(rect)
    if subtitle:
        ax.text(x + w/2, y + h*0.67, title, ha="center", va="center",
                fontsize=9.0, fontweight="bold", color="#000000", zorder=5)
        ax.text(x + w/2, y + h*0.30, subtitle, ha="center", va="center",
                fontsize=7.6, color="#000000", linespacing=1.28, zorder=5)
    else:
        ax.text(x + w/2, y + h/2, title, ha="center", va="center",
                fontsize=9.0, fontweight="bold", color="#000000", zorder=5)

def draw_arrow(x1, y1, x2, y2, label="", lx=None, ly=None, fontsize=7.4):
    arr = FancyArrowPatch((x1, y1), (x2, y2),
                          arrowstyle="-|>,head_length=5.5,head_width=3.2",
                          linewidth=1.15, color="#000000", zorder=5)
    ax.add_patch(arr)
    if label:
        tx = (x1 + x2)/2 if lx is None else lx
        ty = (y1 + y2)/2 + 1.1 if ly is None else ly
        ax.text(tx, ty, label, ha="center", va="center", fontsize=fontsize, color="#000000",
                bbox=dict(boxstyle="square,pad=0.12", facecolor="#FFFFFF", edgecolor="none"), zorder=6)

def draw_sum(cx, cy, r=1.15):
    c = Circle((cx, cy), r, edgecolor="#000000", facecolor="#FFFFFF", linewidth=1.2, zorder=5)
    ax.add_patch(c)
    ax.text(cx - 0.35, cy + 0.05, "−", fontsize=9.5, fontweight="bold", color="#000000", ha="center", va="center", zorder=6)
    ax.text(cx + 0.05, cy - 0.55, "+", fontsize=8.5, fontweight="bold", color="#000000", ha="center", va="center", zorder=6)

yb = 17.0
bh = 8.8

# 1. Clock
ax.add_patch(Circle((2.4, yb + 4.4), 1.35, edgecolor="#000000", facecolor="#FFFFFF", lw=1.2, zorder=4))
ax.text(2.4, yb + 4.4, "t", ha="center", va="center", fontsize=9.5, fontweight="bold", color="#000000", zorder=5)
ax.text(2.4, yb + 2.0, "Clock", ha="center", va="center", fontsize=7.6, color="#000000")

# 2. layered_planner
draw_block(5.5, yb + 1.2, 8.8, bh - 2.4, "layered_planner", "traj_type, param")
draw_arrow(3.75, yb + 4.4, 5.5, yb + 4.4)

# 3. trajectory_generator
draw_block(17.6, yb, 11.2, bh, "trajectory_generator", "pos_req, vel_req,\naccl_req, psi_req,\npsi_req_d, psi_req_dd")
draw_arrow(14.3, yb + 5.6, 17.6, yb + 5.6, "traj_type", ly=yb + 6.7, fontsize=7.0)
draw_arrow(14.3, yb + 3.2, 17.6, yb + 3.2, "param", ly=yb + 2.1, fontsize=7.0)

# Clock bypass wire under planner
ax.plot([4.5, 4.5, 16.0, 16.0], [yb + 4.4, yb - 1.5, yb - 1.5, yb + 1.3], color="#000000", lw=1.0, zorder=3)
draw_arrow(16.0, yb + 1.3, 17.6, yb + 1.3, "t", lx=15.6, ly=yb - 0.3, fontsize=7.2)

# 4. Subtract junctions
sx, sy1, sy2 = 34.8, yb + 7.2, yb + 4.2
draw_sum(sx, sy1)
draw_sum(sx, sy2)
draw_arrow(28.8, sy1, sx - 1.15, sy1, "pos_req", lx=30.8, ly=sy1 + 1.05, fontsize=7.0)
draw_arrow(28.8, sy2, sx - 1.15, sy2, "vel_req", lx=30.5, ly=sy2 + 1.05, fontsize=7.0)

# 5. sliding_mode_altitude
draw_block(40.2, yb, 13.6, bh, "sliding_mode_altitude", "Outer SMC + Attitude Extraction:\nU1, phi_req, theta_req")
draw_arrow(sx + 1.15, sy1, 40.2, sy1, "error", lx=37.8, ly=sy1 + 1.05, fontsize=7.2)
draw_arrow(sx + 1.15, sy2, 40.2, sy2, "error_dot", lx=37.8, ly=sy2 + 1.05, fontsize=7.2)

# Feedforward accl_req
draw_arrow(28.8, yb + 2.0, 40.2, yb + 2.0, "accl_req", lx=30.8, ly=yb + 1.0, fontsize=7.0)

# 6. sliding_mode_attitude
draw_block(58.6, yb, 14.0, bh, "sliding_mode_attitude", "Inner Attitude SMC:\nU2, U3, U4")
draw_arrow(53.8, yb + 3.8, 58.6, yb + 3.8, "phi_req,\ntheta_req", lx=56.2, ly=yb + 5.3, fontsize=7.0)

# psi_req, psi_req_d, psi_req_dd bypass wires cleanly below sliding_mode_altitude
ax.plot([28.8, 29.8, 29.8, 56.4, 56.4], [yb + 0.7, yb + 0.7, yb - 2.6, yb - 2.6, yb + 1.6], color="#000000", lw=1.0, zorder=3)
draw_arrow(56.4, yb + 1.6, 58.6, yb + 1.6, "psi_req, psi_req_d, psi_req_dd", lx=46.2, ly=yb - 3.6, fontsize=7.1)

# 7. f2w
draw_block(76.4, yb + 0.6, 8.4, bh - 1.2, "f2w", "Mixer M^-1\nU -> w_cmd")
ax.plot([53.8, 55.4, 55.4, 74.4, 74.4], [yb + 7.2, yb + 7.2, yb + 11.4, yb + 11.4, yb + 6.6], color="#000000", lw=1.1, zorder=4)
draw_arrow(74.4, yb + 6.6, 76.4, yb + 6.6, "U1", lx=65.0, ly=yb + 12.4, fontsize=7.6)
draw_arrow(72.6, yb + 4.4, 76.4, yb + 4.4, "U2..4", lx=74.5, ly=yb + 2.9, fontsize=7.0)

# 8. Quadcopter_Dynamics + Wind + Integrator
draw_block(89.2, yb, 13.6, bh, "Quadcopter_Dynamics", "6-DOF + Drag + Gyro\n+ Motor Lag (0.02 s)\nOutput: state_dot")
draw_arrow(84.8, yb + 5.2, 89.2, yb + 5.2, "w_cmd", lx=87.0, ly=yb + 6.3, fontsize=7.3)

# Wind disturbance block
draw_block(79.6, yb + 11.4, 8.2, 3.6, "Wind Noise", "vw = [vx, vy, vz]")
ax.plot([87.8, 88.4, 88.4], [yb + 13.2, yb + 13.2, yb + 2.8], color="#000000", lw=1.05, zorder=4)
draw_arrow(88.4, yb + 2.8, 89.2, yb + 2.8, "v_w", lx=87.0, ly=yb + 2.0, fontsize=7.2)

# Integrator block on right
draw_block(91.5, 6.2, 8.8, 4.2, "Integrator", "16 States (x)")
ax.plot([102.8, 105.4, 105.4, 101.6], [yb + 4.4, yb + 4.4, 8.3, 8.3], color="#000000", lw=1.15, zorder=4)
draw_arrow(101.6, 8.3, 100.3, 8.3, "state_dot", lx=104.2, ly=12.8, fontsize=7.2)

# State feedback bus along y=8.3
ax.plot([91.5, 34.8], [8.3, 8.3], color="#000000", lw=1.05, zorder=4)
ax.text(72.0, 9.5, "State Feedback (16 States)", ha="center", va="center", fontsize=7.8, fontweight="bold", color="#000000")

# Tap back into Quadcopter_Dynamics (state)
ax.plot([87.8, 87.8], [8.3, yb + 1.0], color="#000000", lw=1.0, zorder=4)
draw_arrow(87.8, yb + 1.0, 89.2, yb + 1.0, "state", lx=86.3, ly=14.6, fontsize=7.0)

# Tap to sliding_mode_attitude (angles, rates, w)
draw_arrow(65.5, 8.3, 65.5, yb, "angles, rates, w", lx=69.2, ly=11.4, fontsize=7.1)

# Tap to sliding_mode_altitude (phi, theta, psi)
draw_arrow(47.0, 8.3, 47.0, yb, "phi, theta, psi", lx=50.1, ly=11.4, fontsize=7.1)

# Tap to Subtract junctions (pos, vel)
draw_arrow(34.8, 8.3, 34.8, sy2 - 1.15, "pos, vel", lx=36.6, ly=11.4, fontsize=7.1)
ax.plot([34.8, 32.9, 32.9, 34.8], [14.8, 14.8, sy1 - 1.65, sy1 - 1.65], color="#000000", lw=1.0, zorder=4)
draw_arrow(34.8, sy1 - 1.65, 34.8, sy1 - 1.15)

out_path = os.path.join(out_dir, "fig01_cascaded_architecture.png")
plt.tight_layout(pad=0.3)
plt.savefig(out_path, dpi=300, bbox_inches="tight", facecolor="white")
plt.close(fig)
print("Saved:", out_path)
