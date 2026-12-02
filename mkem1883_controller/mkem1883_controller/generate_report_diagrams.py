#!/usr/bin/env python3
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Arc, Circle, FancyArrowPatch, FancyBboxPatch, Polygon, Rectangle
import numpy as np

OUT_DIR = '/home/aruvii/Downloads/AMR/mkem1883_wheeled/results/figures'
os.makedirs(OUT_DIR, exist_ok=True)

plt.rcParams.update({
    'font.family': 'serif',
    'font.size': 8.5,
    'mathtext.fontset': 'stix',
})


def make_kinematics_diagram():
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.2, 3.3), dpi=300)

    ax1.set_xlim(-0.2, 3.8)
    ax1.set_ylim(-0.3, 3.2)
    ax1.set_aspect('equal')
    ax1.axis('off')
    ax1.set_title('(a) Differential-Drive ICC Kinematics', fontsize=9, pad=4)

    ax1.annotate('', xy=(1.0, 0.0), xytext=(0.0, 0.0),
                 arrowprops=dict(arrowstyle='->', lw=1.1, color='black'))
    ax1.annotate('', xy=(0.0, 1.0), xytext=(0.0, 0.0),
                 arrowprops=dict(arrowstyle='->', lw=1.1, color='black'))
    ax1.text(1.05, -0.05, '$x_W$ (East)', fontsize=8)
    ax1.text(-0.08, 1.08, '$y_W$ (North)', fontsize=8)

    icc = np.array([0.9, 2.55])
    R = 1.65
    psi = math.radians(32)

    u_fwd = np.array([math.cos(psi), math.sin(psi)])
    u_left = np.array([-math.sin(psi), math.cos(psi)])
    p_c = icc - R * u_left

    ang_c = math.degrees(math.atan2(p_c[1] - icc[1], p_c[0] - icc[0]))
    arc_path = Arc(icc, 2 * R, 2 * R, angle=0, theta1=ang_c - 18, theta2=ang_c + 24,
                   linestyle='--', color='#555555', lw=1.0)
    ax1.add_patch(arc_path)

    l_vis = 0.72
    p_L = p_c + (l_vis / 2.0) * u_left
    p_R = p_c - (l_vis / 2.0) * u_left
    ax1.plot([icc[0], p_R[0]], [icc[1], p_R[1]], ':', color='#1f77b4', lw=1.2)
    ax1.scatter([icc[0]], [icc[1]], color='#d62728', s=30, zorder=5)
    ax1.text(icc[0] - 0.12, icc[1] + 0.12, 'ICC', color='#d62728', fontweight='bold', fontsize=8.5)

    mid_R = 0.5 * (icc + p_c)
    ax1.text(mid_R[0] - 0.25, mid_R[1] + 0.02, '$R$', color='#1f77b4', fontsize=9, fontweight='bold')

    w_ch, h_ch = 0.68, 0.54
    corners = np.array([
        [-w_ch / 2, -h_ch / 2], [w_ch / 2, -h_ch / 2],
        [w_ch / 2, h_ch / 2], [-w_ch / 2, h_ch / 2]
    ])
    rot = np.array([[math.cos(psi), -math.sin(psi)], [math.sin(psi), math.cos(psi)]])
    poly_pts = (corners @ rot.T) + p_c
    ax1.add_patch(Polygon(poly_pts, closed=True, facecolor='#eef4fa', edgecolor='#222222', lw=1.0, zorder=3))

    for pw, lbl, vel_len, col in [(p_L, '$v_L$', 0.55, '#2ca02c'), (p_R, '$v_R$', 0.95, '#2ca02c')]:
        wc = np.array([[-0.18, -0.06], [0.18, -0.06], [0.18, 0.06], [-0.18, 0.06]])
        ax1.add_patch(Polygon((wc @ rot.T) + pw, closed=True, facecolor='#222222', edgecolor='black', zorder=4))
        tip = pw + vel_len * u_fwd
        ax1.annotate('', xy=tip, xytext=pw, arrowprops=dict(arrowstyle='->', lw=1.3, color=col), zorder=6)
        ax1.text(tip[0] + 0.06, tip[1] - 0.04, lbl, color=col, fontsize=8.5, fontweight='bold')

    v_tip = p_c + 0.75 * u_fwd
    ax1.annotate('', xy=v_tip, xytext=p_c, arrowprops=dict(arrowstyle='->', lw=1.4, color='#1f77b4'), zorder=6)
    ax1.text(v_tip[0] + 0.05, v_tip[1] + 0.02, '$v$', color='#1f77b4', fontsize=9, fontweight='bold')
    ax1.plot([p_c[0], p_c[0] + 0.75], [p_c[1], p_c[1]], '--', color='0.5', lw=0.8)
    ax1.add_patch(Arc(p_c, 0.75, 0.75, angle=0, theta1=0, theta2=32, color='0.3', lw=0.9))
    ax1.text(p_c[0] + 0.42, p_c[1] + 0.08, r'$\psi$', fontsize=8.5)

    ax1.text(2.35, 0.15, '$l = 0.124$ m\n$r = 0.035$ m', fontsize=7.5,
             bbox=dict(boxstyle='round,pad=0.25', facecolor='white', edgecolor='0.7'))

    ax1.add_patch(Arc(icc, 0.55, 0.55, angle=0, theta1=-110, theta2=-20, color='#d62728', lw=1.1))
    ax1.text(icc[0] + 0.28, icc[1] - 0.32, r'$\omega$', color='#d62728', fontsize=9, fontweight='bold')

    ax2.set_xlim(-0.18, 0.45)
    ax2.set_ylim(-0.28, 0.30)
    ax2.set_aspect('equal')
    ax2.axis('off')
    ax2.set_title('(b) Robot Footprint & 3x HC-SR04 Beams', fontsize=9, pad=8)

    ax2.add_patch(Rectangle((-0.075, -0.072), 0.140, 0.140, facecolor='#eef4fa',
                            edgecolor='#222222', lw=1.1, zorder=3))

    ax2.add_patch(Rectangle((-0.034, 0.048), 0.070, 0.025, facecolor='#222222', zorder=4))
    ax2.add_patch(Rectangle((-0.034, -0.076), 0.070, 0.025, facecolor='#222222', zorder=4))

    ax2.add_patch(Circle((0.035, -0.002), 0.012, facecolor='0.6', edgecolor='0.3', lw=0.7, zorder=4))
    ax2.add_patch(Circle((-0.045, -0.002), 0.012, facecolor='0.75', edgecolor='0.4', lw=0.7, zorder=4))

    ax2.add_patch(Rectangle((0.025, -0.012), 0.020, 0.020, facecolor='#d62728', alpha=0.85, zorder=5))

    sonars = [
        ((0.067, -0.002), 0.0, 'Front (0°)', '#1f77b4'),
        ((0.058, 0.050), 30.0, 'Left (+30°)', '#2ca02c'),
        ((0.058, -0.053), -30.0, 'Right (-30°)', '#ff7f0e'),
    ]
    beam_len = 0.29
    for (sx, sy), deg, label, col in sonars:
        a1 = math.radians(deg - 7.5)
        a2 = math.radians(deg + 7.5)
        pts = [(sx, sy),
               (sx + beam_len * math.cos(a1), sy + beam_len * math.sin(a1)),
               (sx + beam_len * math.cos(a2), sy + beam_len * math.sin(a2))]
        ax2.add_patch(Polygon(pts, closed=True, facecolor=col, edgecolor=col, alpha=0.22, lw=0.9, zorder=2))
        ax2.scatter([sx], [sy], color=col, s=16, zorder=6)
        am = math.radians(deg)
        lx = sx + (beam_len + 0.015) * math.cos(am)
        ly = sy + (beam_len + 0.015) * math.sin(am)
        ax2.text(lx, ly, label, color=col, fontsize=7.5, va='center', ha='left')

    ax2.annotate('', xy=(0.13, 0.0), xytext=(0.0, 0.0),
                 arrowprops=dict(arrowstyle='->', lw=1.0, color='black'), zorder=6)
    ax2.text(-0.15, -0.23, '15° cone, 7 rays/sensor\nRange: 0.02–4.0 m\nBlind zone: |θ| > 37.5°',
             fontsize=7.2, bbox=dict(boxstyle='round,pad=0.25', facecolor='white', edgecolor='0.7'))

    fig.tight_layout(pad=0.8)
    fig.subplots_adjust(top=0.88)
    fig.savefig(os.path.join(OUT_DIR, 'fig_kinematics_icc.png'), dpi=300)
    plt.close(fig)


def _box(ax, x, y, w, h, text, fc='#f8f9fa', ec='#333333', fontsize=7.5, bold=False):
    b = FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.02,rounding_size=0.03',
                       facecolor=fc, edgecolor=ec, lw=1.0, zorder=3)
    ax.add_patch(b)
    ax.text(x + w / 2, y + h / 2, text, ha='center', va='center',
            fontsize=fontsize, fontweight='bold' if bold else 'normal', zorder=4)


def _arrow(ax, x1, y1, x2, y2, label=None, color='#222222', rad=0.0, dy=0.03):
    arr = FancyArrowPatch((x1, y1), (x2, y2),
                          arrowstyle='-|>', mutation_scale=9, lw=1.0, color=color,
                          connectionstyle=f'arc3,rad={rad}', zorder=5)
    ax.add_patch(arr)
    if label:
        ax.text(0.5 * (x1 + x2), 0.5 * (y1 + y2) + dy, label, ha='center', va='bottom',
                fontsize=6.8, color=color)


def make_sr_diagram():
    fig, ax = plt.subplots(figsize=(7.2, 3.6), dpi=300)
    ax.set_xlim(0.0, 10.0)
    ax.set_ylim(0.0, 4.6)
    ax.axis('off')

    ax.text(1.15, 4.35, 'Stimuli (Sensors)', ha='center', fontweight='bold', fontsize=8.5)
    ax.text(4.15, 4.35, 'Identical Behaviours $b_i(s)=r_i$', ha='center', fontweight='bold', fontsize=8.5)
    ax.text(7.25, 4.35, 'Swappable Coordinator', ha='center', fontweight='bold', fontsize=8.5)
    ax.text(9.35, 4.35, 'Actuator', ha='center', fontweight='bold', fontsize=8.5)

    _box(ax, 0.2, 3.15, 1.9, 0.85, 'Task Clock & FSA\n($q, t_{\\mathrm{leg}}, t_{\\mathrm{stop}}$)', fc='#fff3cd', ec='#997404')
    _box(ax, 2.75, 3.15, 2.8, 0.85, '$b_{\\mathrm{stop}}$: Stop / Timer\n$r=(0,0)$, $\\tau_{\\mathrm{stop}}$, $a_{\\mathrm{stop}}$, $V_{\\mathrm{stop}}$', fc='#fdebd0', ec='#b9770e')
    _arrow(ax, 2.1, 3.57, 2.75, 3.57)

    _box(ax, 0.2, 1.75, 1.9, 0.95, '3x HC-SR04 Sonars\n/sonar/{L,F,R}\n$(d_L, d_F, d_R)$', fc='#d4efdf', ec='#1e8449')
    _box(ax, 2.75, 1.75, 2.8, 0.95, '$b_{\\mathrm{avoid}}$: Avoid-Obstacle\nLatched dir + 0.5 s hold\n$r=(v_a,\\omega_a)$, $d_{\\min}<\\tau_a$, $a_a$, $V_a$', fc='#d5f5e3', ec='#1e8449')
    _arrow(ax, 2.1, 2.22, 2.75, 2.22)

    _box(ax, 0.2, 0.35, 1.9, 0.95, 'Digital Compass\n/imu (ENU yaw $\\psi$)\nTarget $\\psi_{\\mathrm{target}}$', fc='#d6eaf8', ec='#21618c')
    _box(ax, 2.75, 0.35, 2.8, 0.95, '$b_{\\mathrm{head}}$: Move-to-Heading\n$e_\\psi = \\mathrm{wrap}(\\psi_t - \\psi)$\n$r=(v_h, k_\\psi e_\\psi)$, $a_h$, $V_h$', fc='#ebf5fb', ec='#21618c')
    _arrow(ax, 2.1, 0.82, 2.75, 0.82)

    _box(ax, 6.15, 0.55, 2.2, 3.25,
         'Competitive\nCoordinator\n(20 Hz)\n\n1) Priority:\nstop > avoid > head\n\n2) Action-Sel.:\nargmax $a_i$\n\n3) Voting (DAMN):\n15 turn + 5 speed\nweighted votes',
         fc='#f4ecf7', ec='#6c3483', fontsize=7.3)

    _arrow(ax, 5.55, 3.57, 6.15, 3.15)
    _arrow(ax, 5.55, 2.22, 6.15, 2.22)
    _arrow(ax, 5.55, 0.82, 6.15, 1.25)

    _box(ax, 8.85, 1.72, 1.0, 1.0, '/cmd_vel\n$(v^*, \\omega^*)$\nDiffDrive', fc='#eaecee', ec='#2c3e50', bold=True)
    _arrow(ax, 8.35, 2.22, 8.85, 2.22)

    ax.text(5.0, 0.06, 'Note: /odom is logged for speed checks; /ground_truth/odom and /bumper are strictly excluded from the controller.',
            ha='center', fontsize=7.0, style='italic', color='0.35')

    fig.tight_layout(pad=0.3)
    fig.savefig(os.path.join(OUT_DIR, 'fig_sr_diagrams.png'), dpi=300)
    plt.close(fig)


def make_fsa_diagram():
    fig, ax = plt.subplots(figsize=(7.2, 2.55), dpi=300)
    ax.set_xlim(0.0, 10.6)
    ax.set_ylim(0.0, 3.3)
    ax.axis('off')

    states = [
        (0.95, 1.85, 'ALIGN_A\n($v=0$, $\\psi_A=180°$)', '#ebf5fb', '#21618c', False),
        (2.70, 1.85, 'LEG_A\n(10 s West)', '#d5f5e3', '#1e8449', False),
        (4.45, 1.85, 'STOP_MID\n(2.5 s halt)', '#fdebd0', '#b9770e', False),
        (6.20, 1.85, 'ALIGN_B\n($v=0$, $\\psi_B=90°$)', '#ebf5fb', '#21618c', False),
        (7.95, 1.85, 'LEG_B\n(10 s North)', '#d5f5e3', '#1e8449', False),
        (9.75, 1.85, 'END\n(Halt $F$)', '#fadbd8', '#922b21', True),
    ]

    r = 0.62
    for x, y, lbl, fc, ec, accepting in states:
        ax.add_patch(Circle((x, y), r, facecolor=fc, edgecolor=ec, lw=1.3, zorder=3))
        if accepting:
            ax.add_patch(Circle((x, y), r - 0.08, facecolor='none', edgecolor=ec, lw=1.0, zorder=4))
        ax.text(x, y, lbl, ha='center', va='center', fontsize=6.7, fontweight='bold', zorder=5)

    _arrow(ax, 0.05, 1.85, 0.33, 1.85, label='$b_0$', dy=0.12)

    trans = [
        (0, 1, '$|e_\\psi|\\leq 0.04$\n(2 ticks)'),
        (1, 2, '$t_{\\mathrm{leg}}\\geq 10.0$ s'),
        (2, 3, '$t_{\\mathrm{stop}}\\geq 2.5$ s'),
        (3, 4, '$|e_\\psi|\\leq 0.04$\n(2 ticks)'),
        (4, 5, '$t_{\\mathrm{leg}}\\geq 10.0$ s'),
    ]
    for i, j, lbl in trans:
        x1 = states[i][0] + r
        x2 = states[j][0] - r
        y = 1.85
        _arrow(ax, x1, y, x2, y)
        ax.text(0.5 * (x1 + x2), y + 0.56, lbl, ha='center', va='bottom', fontsize=6.4,
                bbox=dict(boxstyle='round,pad=0.12', facecolor='white', edgecolor='none', alpha=0.85))

    loops = [
        (0.95, '$|e_\\psi|>0.04$'),
        (2.70, '$t_{\\mathrm{leg}}<10$ s\n(avoid/head)'),
        (4.45, '$t_{\\mathrm{stop}}<2.5$ s'),
        (6.20, '$|e_\\psi|>0.04$'),
        (7.95, '$t_{\\mathrm{leg}}<10$ s\n(avoid/head)'),
        (9.75, 'stay halted'),
    ]
    for x, lbl in loops:
        ax.add_patch(Arc((x, 1.15), 0.55, 0.55, angle=0, theta1=185, theta2=355, color='0.45', lw=0.9))
        ax.text(x, 0.72, lbl, ha='center', va='top', fontsize=6.1, color='0.35')

    ax.text(5.3, 3.05, 'Task Sequence Finite State Acceptor $M = (Q, \\Sigma, \\delta, b_0, F)$ for Group 4',
            ha='center', fontsize=8.8, fontweight='bold')

    fig.tight_layout(pad=0.25)
    fig.savefig(os.path.join(OUT_DIR, 'fig_fsa_diagram.png'), dpi=300)
    plt.close(fig)


if __name__ == '__main__':
    make_kinematics_diagram()
    make_sr_diagram()
    make_fsa_diagram()
    print('Generated all 3 diagrams in', OUT_DIR)
