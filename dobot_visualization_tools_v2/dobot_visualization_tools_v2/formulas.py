"""Rich-text derivation of the forward kinematics with the live values substituted (no ROS, no Qt)."""
import math

from .kinematics import J3_RELATIVE
from .numfmt import fmt
from . import theme


def formulas_html(snap, params, j3_mode, flash, now, pneumatics=None, line_height=150):
    def n(key, value, decimals=2, suffix=''):
        text = fmt(value, decimals) + suffix
        return f'<span style="color:{flash.colour(key, text, now)}">{text}</span>'

    def sgn(key, value, decimals=2, suffix=''):     # negative numbers are parenthesised when substituted
        text = fmt(value, decimals) + suffix
        shown = f'({text})' if text.startswith('-') else text
        return f'<span style="color:{flash.colour(key, text, now)}">{shown}</span>'

    def plus(value, decimals=1):                    # ' + 5.0' or ' − 5.0' (no '+ -5.0')
        return f'{"+" if round(value, decimals) >= 0 else "−"} {fmt(abs(value), decimals)}'

    d = math.degrees
    pose = snap.pose
    j1, j2, j3, j4 = snap.j
    th3 = snap.theta3
    l1, l2, h = f'{params.l1:.1f}', f'{params.l2:.1f}', f'{params.h:.1f}'
    dx, dz = plus(params.dx), plus(params.dz)

    t1 = params.l1 * math.sin(j2)
    t2 = params.l2 * math.cos(th3)
    u1 = params.l1 * math.cos(j2)
    u2 = params.l2 * math.sin(th3)
    rho, z = pose.rho, pose.z

    lh = f'line-height:{line_height}%;'          # Qt does not inherit it: it is set on every block

    def head(text):
        return f'<div style="color:{theme.BLUE}; font-weight:700; margin-top:12px; {lh}">{text}</div>'

    def line(text):
        return f'<div style="{lh}">{text}</div>'

    if j3_mode == J3_RELATIVE:
        theta = (f'θ3 = J2 + J3 = {n("j2", d(j2), 2, "°")} + {sgn("j3", d(j3), 2, "°")} '
                 f'= {n("th3", d(th3), 2, "°")}')
    else:
        theta = f'θ3 = J3 = {n("th3", d(th3), 2, "°")}'

    j1d, j2d, th3d, j4d = n('j1', d(j1), 2, '°'), n('j2', d(j2), 2, '°'), n('th3', d(th3), 2, '°'), \
        n('j4', d(j4), 2, '°')
    rows = [
        head('① Radial reach ρ (arm plane)'),
        line(theta),
        line('ρ = L<sub>1</sub>·sin(J2) + L<sub>2</sub>·cos(θ3) + d<sub>x</sub>'),
        line(f'ρ = {l1}·sin({j2d}) + {l2}·cos({th3d}) {dx}'),
        line(f'ρ = {sgn("t1", t1)} + {sgn("t2", t2)} {plus(params.dx, 2)}'),
        line(f'ρ = <b>{n("rho", rho)} mm</b>'),

        head('② Height z'),
        line('z = H + L<sub>1</sub>·cos(J2) − L<sub>2</sub>·sin(θ3) + d<sub>z</sub>'),
        line(f'z = {h} + {l1}·cos({j2d}) − {l2}·sin({th3d}) {dz}'),
        line(f'z = {fmt(params.h)} + {sgn("u1", u1)} − {sgn("u2", u2)} {plus(params.dz, 2)}'),
        line(f'z = <b>{n("z", z)} mm</b>'),

        head('③ Rotation by the base (J1)'),
        line('x = ρ·cos(J1) &nbsp;&nbsp;&nbsp; y = ρ·sin(J1)'),
        line(f'x = {n("rho", rho)}·cos({j1d}) = <b>{n("x", pose.x)} mm</b>'),
        line(f'y = {n("rho", rho)}·sin({j1d}) = <b>{n("y", pose.y)} mm</b>'),

        head('④ Tool orientation (yaw r)'),
        line('r = J1 + J4'),
        line(f'r = {sgn("j1", d(j1), 2, "°")} + {sgn("j4", d(j4), 2, "°")} = <b>{n("r", d(pose.yaw), 2, "°")}</b>'),

        head('⑤ Homogeneous transform'),
        line('T = Rz(J1)·Tx(ρ)·Tz(z)·Rz(J4)'),
        line(f'T = Rz({j1d})·Tx({n("rho", rho)})·Tz({n("z", z)})·Rz({j4d})'),
        line(f'<span style="color:{theme.MUTED}">→ numeric result: matrix T in the card on the left</span>'),
    ]
    if pneumatics is not None:                      # real robot with control: the air-pump devices (no sensor)
        g, pulse, suction, full_s = (pneumatics['gripper'], pneumatics['pulse'], pneumatics['suction'],
                                     pneumatics['full_s'])
        rows.append(head('⑥ Pneumatics (no sensor: last command)'))
        rows.append(line('g = opening of the gripper, 0 % closed … 100 % open'))
        if pulse is not None:
            delta, seconds = pulse
            rows.append(line(f't<sub>pulse</sub> = |Δg|·T<sub>full</sub> = {fmt(abs(delta), 2)}·{fmt(full_s, 2)} s '
                             f'= {n("pulse", seconds, 2, " s")}'))
        grip = '—' if g is None else f'{n("grip", g * 100, 0)} %'
        rows.append(line(f'g = <b>{grip}</b> <span style="color:{theme.MUTED}">(estimated)</span>'))
        rows.append(line(f'suction = <b>{"—" if suction is None else ("ON" if suction else "OFF")}</b>'))
    return f'<div style="color:{theme.TEXT}; font-family:{theme.MONO}; font-size:11.5pt; line-height:{line_height}%;">' + ''.join(rows) + '</div>'
