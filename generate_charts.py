"""Generate visualization PNGs for spot-robot-kinematics.
Creates a 2D kinematics diagram without requiring Blender (bpy).
"""
import os
import shutil
import math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import FancyArrowPatch

os.makedirs('images', exist_ok=True)

# ── Copy existing images ────────────────────────────────────────────────────
for src in ['spot_twist2.png', 'spot-blender_example.JPG']:
    if os.path.exists(src):
        dst_name = src.lower().replace('.jpg', '.jpg').replace('.jpeg', '.jpg')
        dst = os.path.join('images', os.path.basename(src))
        shutil.copy2(src, dst)
        print(f'✓ Copied {src} → images/{os.path.basename(src)}')

# ── Chart 1: Leg IK Workspace Diagram ─────────────────────────────────────
# Robot geometry from robot2.py
thighLength = 3.0
legLength   = 3.0
hipLinkLength = 0.75 + 0.25  # halfLegWidth + hipLength

def ik_2link(x, y, l1, l2):
    """2-link IK solver (elbow-down solution)."""
    c2 = (x**2 + y**2 - l1**2 - l2**2) / (2 * l1 * l2)
    if abs(c2) > 1:
        return None, None
    s2 = math.sqrt(1 - c2**2)
    theta2 = math.atan2(s2, c2)
    k1 = l1 + l2 * math.cos(theta2)
    k2 = l2 * math.sin(theta2)
    theta1 = math.atan2(y, x) - math.atan2(k2, k1)
    return theta1, theta2

fig, axes = plt.subplots(1, 2, figsize=(14, 7))

# Left: Single leg IK solution with multiple configurations
ax = axes[0]
ax.set_aspect('equal')

configs = [
    ('Standing tall',    0,    -4.5, '#2B6CB0'),
    ('Crouch',           0,    -3.5, '#38A169'),
    ('Forward step',     1.5,  -4.0, '#E53E3E'),
    ('Backward step',   -1.5,  -4.0, '#805AD5'),
]

for label, fx, fy, color in configs:
    t1, t2 = ik_2link(fx, fy, thighLength, legLength)
    if t1 is None:
        continue
    # Hip → Knee
    kx = thighLength * math.cos(t1)
    ky = thighLength * math.sin(t1)
    # Knee → Foot
    ex = kx + legLength * math.cos(t1 + t2)
    ey = ky + legLength * math.sin(t1 + t2)

    ax.plot([0, kx, ex], [0, ky, ey], '-o', color=color,
            linewidth=2.5, markersize=7, label=label, zorder=3)
    ax.plot(ex, ey, '*', color=color, markersize=12, zorder=4)

ax.axhline(fy, color='#718096', linestyle='--', linewidth=0.8, alpha=0.5)

# Mark joints
ax.plot(0, 0, 's', color='#2D3748', markersize=14, zorder=5, label='Hip joint')
ax.set_xlim(-5.5, 5.5)
ax.set_ylim(-6.5, 1.5)
ax.set_xlabel('Horizontal Position (Blender units)', fontsize=12, labelpad=8)
ax.set_ylabel('Vertical Position (Blender units)', fontsize=12, labelpad=8)
ax.set_title('Spot Robot — Leg IK Solutions\n(4 foot target configurations)',
             fontsize=14, fontweight='bold', pad=12)
ax.legend(fontsize=10, loc='upper right', framealpha=0.9)
ax.spines[['top', 'right']].set_visible(False)
ax.grid(True, alpha=0.3, linestyle='--')
ax.tick_params(labelsize=10)

# Right: Reachable workspace (donut region)
ax2 = axes[1]
ax2.set_aspect('equal')

angles = np.linspace(-math.pi, 0.1, 500)  # downward half-space
outer_r = thighLength + legLength   # max reach
inner_r = abs(thighLength - legLength)  # min reach

theta_fill = np.linspace(-math.pi, 0.15, 500)
x_outer = outer_r * np.cos(theta_fill)
y_outer = outer_r * np.sin(theta_fill)
x_inner = inner_r * np.cos(theta_fill[::-1])
y_inner = inner_r * np.sin(theta_fill[::-1])

xs = np.concatenate([x_outer, x_inner])
ys = np.concatenate([y_outer, y_inner])
ax2.fill(xs, ys, alpha=0.2, color='#2B6CB0', label='Reachable workspace')
ax2.plot(x_outer, y_outer, '-', color='#2B6CB0', linewidth=2, label=f'Max reach: {outer_r:.0f} units')
ax2.plot(x_inner, y_inner, '-', color='#718096', linewidth=2, label=f'Min reach: {inner_r:.0f} units')

# Show typical operating range
for h in [-3.5, -4.0, -4.5]:
    xs_range = np.array([-1.8, 1.8])
    ax2.plot(xs_range, [h, h], '--', color='#E53E3E', linewidth=1.2, alpha=0.7)
ax2.plot([], [], '--', color='#E53E3E', linewidth=1.5, label='Typical operating heights')

ax2.plot(0, 0, 's', color='#2D3748', markersize=14, zorder=5)
ax2.set_xlim(-7, 7)
ax2.set_ylim(-7, 1.5)
ax2.set_xlabel('Horizontal Position (Blender units)', fontsize=12, labelpad=8)
ax2.set_ylabel('Vertical Position (Blender units)', fontsize=12, labelpad=8)
ax2.set_title('Leg Reachable Workspace\n(Thigh=3, Leg=3 Blender units)',
             fontsize=14, fontweight='bold', pad=12)
ax2.legend(fontsize=10, loc='upper right', framealpha=0.9)
ax2.spines[['top', 'right']].set_visible(False)
ax2.grid(True, alpha=0.3, linestyle='--')
ax2.tick_params(labelsize=10)

plt.suptitle('Spot Robot Kinematics — Inverse Kinematics Analysis',
             fontsize=16, fontweight='bold', y=1.01)
plt.tight_layout()
plt.savefig('images/ik_workspace.png', dpi=150, bbox_inches='tight')
plt.close()
print('✓ ik_workspace.png')

# ── Chart 2: Body pose configurations ─────────────────────────────────────
fig, axes = plt.subplots(1, 3, figsize=(15, 6))

def draw_robot_pose(ax, yaw, roll, pitch, body_z, title, color='#2B6CB0'):
    """Draw simplified 2D side view of robot body pose."""
    ax.set_aspect('equal')

    # Body rectangle (side view, affected by pitch)
    bx, bz = 6, 2  # dimensions
    cx, cz = 0, body_z  # center

    corners_local = np.array([
        [-bx/2, -bz/2], [bx/2, -bz/2], [bx/2, bz/2], [-bx/2, bz/2], [-bx/2, -bz/2]
    ])
    R = np.array([[math.cos(pitch), -math.sin(pitch)],
                  [math.sin(pitch),  math.cos(pitch)]])
    corners_world = (R @ corners_local.T).T + np.array([cx, cz])
    ax.fill(corners_world[:, 0], corners_world[:, 1], alpha=0.4, color=color)
    ax.plot(corners_world[:, 0], corners_world[:, 1], '-', color=color, linewidth=2)

    # Ground line
    ax.axhline(0, color='#718096', linewidth=1.5, linestyle='-')

    # Feet
    foot_positions = [(-bx/2 + 0.5, 0), (bx/2 - 0.5, 0)]
    for fx, fz in foot_positions:
        ax.plot(fx, fz, 'o', color='#2D3748', markersize=10, zorder=5)

    ax.set_xlim(-5, 5)
    ax.set_ylim(-1.5, 7)
    ax.set_title(title, fontsize=13, fontweight='bold', pad=10)
    ax.set_xlabel('X (Blender units)', fontsize=11)
    ax.set_ylabel('Z (height)', fontsize=11)
    ax.spines[['top', 'right']].set_visible(False)
    ax.grid(True, alpha=0.3, linestyle='--')
    ax.tick_params(labelsize=9)

    pitch_deg = math.degrees(pitch)
    ax.text(0.05, 0.95, f'pitch={pitch_deg:.1f}°\nbodyZ={body_z}',
            transform=ax.transAxes, va='top', fontsize=10,
            bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.7))

draw_robot_pose(axes[0], 0, 0, 0,   2, 'power_off()\n(Sitting)', '#718096')
draw_robot_pose(axes[1], 0, 0, 0,   2, 'crouch()\n(Low stance)', '#38A169')
draw_robot_pose(axes[2], 0.4, 0, 0, 4, 'pose1()\n(Yaw=0.4 rad)', '#E53E3E')

plt.suptitle('Spot Robot — Body Pose Configurations (Side View)',
             fontsize=16, fontweight='bold', y=1.02)
plt.tight_layout()
plt.savefig('images/body_poses.png', dpi=150, bbox_inches='tight')
plt.close()
print('✓ body_poses.png')

print('\nAll charts saved to images/')
