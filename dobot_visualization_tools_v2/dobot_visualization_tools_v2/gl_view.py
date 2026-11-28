"""Side and top views of the robot drawn from the real URDF meshes (OpenGL) with a QPainter overlay."""
import ctypes
import math

import numpy as np
from OpenGL import GL
from PyQt5 import QtCore, QtGui, QtWidgets

from . import theme
from .numfmt import fmt

SIDE, TOP = 'side', 'top'
STRIDE = 9 * 4          # x y z nx ny nz r g b, float32

# Plot ranges in mm: ((x_min, x_max), (y_min, y_max)) of the horizontal / vertical screen axes.
RANGES = {SIDE: ((-100.0, 420.0), (-150.0, 270.0)), TOP: ((-230.0, 400.0), (-350.0, 350.0))}


class RegionShape:
    """Reachable region of the TCP as the views draw it (plot coordinates, mm)."""

    def __init__(self, loops, intervals, j1_limits):
        self.loops = loops              # outlines in the (rho, z) plane -> side view
        self.intervals = intervals      # [(rho_min, rho_max)] -> footprint in the top view, swept over J1
        self.j1_limits = j1_limits      # rad


class ViewData:
    """Everything the two views draw. The window fills it, the views only read it."""

    def __init__(self):
        self.meshes = {}            # link -> float32 (N, 9)
        self.mesh_version = 0
        self.poses = {}             # link -> 4x4 (m), expressed in the base frame
        self.snap = None
        self.params = None
        self.trail = []             # TCP positions (x, y, z) in mm
        self.show_trail = True
        self.ground_z = None        # height of the base plate in the base frame [mm]
        self.region = None          # RegionShape or None
        self.show_region = True
        self.status = ''


def _rotz(angle):
    c, s = math.cos(angle), math.sin(angle)
    m = np.eye(4)
    m[:2, :2] = [[c, -s], [s, c]]
    return m


SIDE_VIEW_MATRIX = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])   # (x, y, z) -> (x, z, -y)


class RobotView(QtWidgets.QOpenGLWidget):
    def __init__(self, mode, data, parent=None):
        super().__init__(parent)
        self.mode = mode
        self.data = data
        self._buffers = {}
        self._uploaded = -1
        self._fbo = None
        self.setMinimumSize(300, 220 if mode == SIDE else 280)

    # ---- plot <-> pixel mapping (shared by the GL projection and the overlay) -----------------------------------
    def _mapping(self):
        (x0, x1), (y0, y1) = RANGES[self.mode]
        w, h = self.width(), self.height()
        scale = min(w / (x1 - x0), h / (y1 - y0))
        ox = (w - scale * (x1 - x0)) / 2 - scale * x0
        oy = (h - scale * (y1 - y0)) / 2 + scale * y1
        return scale, ox, oy

    def to_px(self, x, y):
        scale, ox, oy = self._mapping()
        return QtCore.QPointF(ox + scale * x, oy - scale * y)

    # ---- OpenGL --------------------------------------------------------------------------------------------------
    def _upload(self):
        for vbo, _ in self._buffers.values():
            GL.glDeleteBuffers(1, [vbo])
        self._buffers = {}
        for link, array in self.data.meshes.items():
            vbo = GL.glGenBuffers(1)
            GL.glBindBuffer(GL.GL_ARRAY_BUFFER, vbo)
            GL.glBufferData(GL.GL_ARRAY_BUFFER, array.nbytes, array, GL.GL_STATIC_DRAW)
            self._buffers[link] = (vbo, len(array))
        GL.glBindBuffer(GL.GL_ARRAY_BUFFER, 0)
        self._uploaded = self.data.mesh_version

    def _model_view(self):
        d = self.data
        shift = np.eye(4)
        shift[2, 3] = d.params.h
        scale = np.diag([1000.0, 1000.0, 1000.0, 1.0])            # link poses are in metres
        if self.mode == SIDE:
            return SIDE_VIEW_MATRIX @ _rotz(-d.snap.pose.j1) @ shift @ scale
        return shift @ scale

    def _render_meshes(self, w, h):
        """Draws the robot into a private multisampled FBO and returns it as a premultiplied-alpha QImage.

        Mixing raw OpenGL and QPainter inside paintGL (beginNativePainting) lets the depth buffer leak into the
        painter's clipping, which hid the overlay behind the meshes. Rendering off-screen and painting the image
        keeps the two worlds apart.
        """
        d = self.data
        scale, ox, oy = self._mapping()
        dpr = self.devicePixelRatioF()
        size = QtCore.QSize(max(1, int(w * dpr)), max(1, int(h * dpr)))
        if self._fbo is None or self._fbo.size() != size:
            fmt = QtGui.QOpenGLFramebufferObjectFormat()
            fmt.setAttachment(QtGui.QOpenGLFramebufferObject.CombinedDepthStencil)
            fmt.setSamples(4)
            self._fbo = QtGui.QOpenGLFramebufferObject(size, fmt)
        self._fbo.bind()
        GL.glPushAttrib(GL.GL_ALL_ATTRIB_BITS)
        GL.glPushClientAttrib(GL.GL_CLIENT_ALL_ATTRIB_BITS)
        try:
            GL.glViewport(0, 0, size.width(), size.height())
            GL.glClearColor(0.0, 0.0, 0.0, 0.0)
            GL.glClear(GL.GL_COLOR_BUFFER_BIT | GL.GL_DEPTH_BUFFER_BIT)
            GL.glEnable(GL.GL_DEPTH_TEST)
            GL.glDepthFunc(GL.GL_LEQUAL)
            GL.glDisable(GL.GL_CULL_FACE)
            GL.glEnable(GL.GL_LIGHTING)
            GL.glEnable(GL.GL_LIGHT0)
            GL.glEnable(GL.GL_NORMALIZE)
            GL.glEnable(GL.GL_COLOR_MATERIAL)
            GL.glColorMaterial(GL.GL_FRONT_AND_BACK, GL.GL_AMBIENT_AND_DIFFUSE)
            GL.glLightModeli(GL.GL_LIGHT_MODEL_TWO_SIDE, 1)
            GL.glLightModelfv(GL.GL_LIGHT_MODEL_AMBIENT, (0.0, 0.0, 0.0, 1.0))

            GL.glMatrixMode(GL.GL_PROJECTION)
            GL.glLoadIdentity()
            GL.glOrtho(-ox / scale, (w - ox) / scale, (oy - h) / scale, oy / scale, -2000.0, 2000.0)
            GL.glMatrixMode(GL.GL_MODELVIEW)
            GL.glLoadIdentity()
            GL.glLightfv(GL.GL_LIGHT0, GL.GL_POSITION, (-0.35, 0.55, 1.0, 0.0))
            GL.glLightfv(GL.GL_LIGHT0, GL.GL_AMBIENT, (0.46, 0.46, 0.50, 1.0))
            GL.glLightfv(GL.GL_LIGHT0, GL.GL_DIFFUSE, (0.78, 0.78, 0.74, 1.0))
            GL.glLightfv(GL.GL_LIGHT0, GL.GL_SPECULAR, (0.0, 0.0, 0.0, 1.0))
            GL.glLoadMatrixd(np.ascontiguousarray(self._model_view().T))

            GL.glEnableClientState(GL.GL_VERTEX_ARRAY)
            GL.glEnableClientState(GL.GL_NORMAL_ARRAY)
            GL.glEnableClientState(GL.GL_COLOR_ARRAY)
            for link, (vbo, count) in self._buffers.items():
                pose = d.poses.get(link)
                if pose is None:
                    continue
                GL.glPushMatrix()
                GL.glMultMatrixd(np.ascontiguousarray(pose.T))
                GL.glBindBuffer(GL.GL_ARRAY_BUFFER, vbo)
                GL.glVertexPointer(3, GL.GL_FLOAT, STRIDE, ctypes.c_void_p(0))
                GL.glNormalPointer(GL.GL_FLOAT, STRIDE, ctypes.c_void_p(12))
                GL.glColorPointer(3, GL.GL_FLOAT, STRIDE, ctypes.c_void_p(24))
                GL.glDrawArrays(GL.GL_TRIANGLES, 0, count)
                GL.glPopMatrix()
            GL.glBindBuffer(GL.GL_ARRAY_BUFFER, 0)
        finally:
            GL.glPopClientAttrib()
            GL.glPopAttrib()
            self._fbo.release()
        image = self._fbo.toImage()
        image.setDevicePixelRatio(dpr)
        return image

    # ---- painting ------------------------------------------------------------------------------------------------
    def paintGL(self):
        d = self.data
        w, h = self.width(), self.height()
        ready = d.snap is not None and d.params is not None
        image = None
        if ready and d.meshes:
            if self._uploaded != d.mesh_version:
                self._upload()
            image = self._render_meshes(w, h)

        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        painter.setRenderHint(QtGui.QPainter.TextAntialiasing)
        painter.fillRect(0, 0, w, h, QtGui.QColor(theme.PLOT))
        self._paint_grid(painter)
        region = self._region_path() if ready else None
        if region is not None:
            painter.fillPath(region, theme.with_alpha(theme.GREEN, 50))
        if image is not None:
            painter.drawImage(0, 0, image)
        if region is not None:
            painter.setBrush(QtCore.Qt.NoBrush)
            painter.strokePath(region, self._pen(theme.with_alpha(theme.GREEN, 210), 1.6))
        if ready:
            if self.mode == SIDE:
                self._paint_side_overlay(painter)
            else:
                self._paint_top_overlay(painter)
        self._paint_header(painter, ready)
        painter.end()

    def _region_path(self):
        d = self.data
        if d.region is None or not d.show_region:
            return None
        path = QtGui.QPainterPath()
        path.setFillRule(QtCore.Qt.OddEvenFill)
        if self.mode == SIDE:
            for loop in d.region.loops:
                path.addPolygon(QtGui.QPolygonF([self.to_px(r, z) for r, z in loop]))
                path.closeSubpath()
            return path
        lo, hi = d.region.j1_limits
        full_turn = hi - lo >= 2 * math.pi - 1e-9
        angles = [lo + (hi - lo) * k / max(2, int(math.ceil(math.degrees(hi - lo) / 2.0))) for k in
                  range(max(2, int(math.ceil(math.degrees(hi - lo) / 2.0))) + 1)]
        scale = self._mapping()[0]
        for r0, r1 in d.region.intervals:
            if full_turn:
                for radius in (r1, r0):
                    path.addEllipse(self.to_px(0, 0), radius * scale, radius * scale)
                continue
            outer = [self.to_px(r1 * math.cos(a), r1 * math.sin(a)) for a in angles]
            inner = [self.to_px(r0 * math.cos(a), r0 * math.sin(a)) for a in reversed(angles)]
            path.addPolygon(QtGui.QPolygonF(outer + inner))
            path.closeSubpath()
        return path

    # ---- overlay helpers -----------------------------------------------------------------------------------------
    @staticmethod
    def _pen(colour, width=1.0, style=QtCore.Qt.SolidLine):
        pen = QtGui.QPen(QtGui.QColor(colour))
        pen.setWidthF(width)
        pen.setStyle(style)
        return pen

    def _font(self, size, bold=False, mono=False):
        font = QtGui.QFont('DejaVu Sans Mono' if mono else 'Inter')
        font.setPointSizeF(size)
        font.setBold(bold)
        return font

    def _label(self, painter, point, text, colour, size=9, align=QtCore.Qt.AlignLeft, bold=False, pill=False):
        painter.setFont(self._font(size, bold))
        metrics = painter.fontMetrics()
        width = metrics.horizontalAdvance(text)
        x = point.x() - (width if align == QtCore.Qt.AlignRight else width / 2 if align == QtCore.Qt.AlignHCenter else 0)
        if pill:
            box = QtCore.QRectF(x - 5, point.y() - metrics.ascent() - 2, width + 10, metrics.height() + 4)
            painter.setPen(QtCore.Qt.NoPen)
            painter.setBrush(theme.with_alpha(theme.PLOT, 215))
            painter.drawRoundedRect(box, 5, 5)
        painter.setPen(QtGui.QColor(colour))
        painter.drawText(QtCore.QPointF(x, point.y()), text)

    def _paint_grid(self, painter):
        (x0, x1), (y0, y1) = RANGES[self.mode]
        painter.setPen(self._pen(theme.GRID))
        if self.mode == SIDE:
            for x in range(-100, 401, 100):
                painter.drawLine(self.to_px(x, y0), self.to_px(x, y1))
            for z in range(-100, 301, 100):
                if y0 <= z <= y1:
                    painter.drawLine(self.to_px(x0, z), self.to_px(x1, z))
        else:
            painter.setPen(self._pen(theme.GRID_STRONG))
            painter.drawLine(self.to_px(x0, 0), self.to_px(x1, 0))
            painter.drawLine(self.to_px(0, y0), self.to_px(0, y1))
            painter.setPen(self._pen(theme.GRID))
            scale = self._mapping()[0]
            for radius in (100, 200, 300, 400):
                centre = self.to_px(0, 0)
                painter.drawEllipse(centre, radius * scale, radius * scale)

    def _paint_axis_labels(self, painter):
        (x0, x1), (y0, y1) = RANGES[self.mode]
        if self.mode == SIDE:
            for x in range(0, 401, 100):
                self._label(painter, self.to_px(x, y0) + QtCore.QPointF(0, -4), str(x), theme.MUTED, 8,
                            QtCore.Qt.AlignHCenter)
            for z in range(-100, 301, 100):
                if y0 + 15 <= z <= y1 - 10:
                    self._label(painter, self.to_px(x1, z) + QtCore.QPointF(-4, -3), f'{z:g}', theme.MUTED, 8,
                                QtCore.Qt.AlignRight)
        else:
            for radius in (100, 200, 300):
                if self.to_px(0, radius).y() > 72:
                    self._label(painter, self.to_px(0, radius) + QtCore.QPointF(5, -3), str(radius), theme.MUTED, 8)
                self._label(painter, self.to_px(radius, 0) + QtCore.QPointF(0, 12), str(radius), theme.MUTED, 8,
                            QtCore.Qt.AlignHCenter)

    def _paint_header(self, painter, ready):
        title = 'SIDE VIEW' if self.mode == SIDE else 'TOP VIEW'
        subtitle = 'ρ–z plane (mm)' if self.mode == SIDE else 'x–y plane (mm)'
        painter.setFont(self._font(9, bold=True))
        painter.setPen(QtGui.QColor(theme.MUTED))
        painter.drawText(QtCore.QPointF(14, 20), f'{title}  ·  {subtitle}')
        if ready:
            pose = self.data.snap.pose
            if self.mode == SIDE:
                text = f'ρ {fmt(pose.rho, 1)} mm   z {fmt(pose.z, 1)} mm'
            else:
                text = f'x {fmt(pose.x, 1)}   y {fmt(pose.y, 1)} mm   r {fmt(math.degrees(pose.yaw), 1)}°'
            painter.setFont(self._font(9.5, bold=True))
            painter.setPen(QtGui.QColor(theme.ORANGE))
            painter.drawText(QtCore.QPointF(14, 46), text)
        else:
            painter.setFont(self._font(10))
            painter.setPen(QtGui.QColor(theme.MUTED))
            painter.drawText(self.rect(), QtCore.Qt.AlignCenter, self.data.status or 'Waiting for joint states …')
        if ready and not self.data.meshes:
            painter.setFont(self._font(9))
            painter.setPen(QtGui.QColor(theme.MUTED))
            painter.drawText(QtCore.QPointF(14, self.height() - 32), self.data.status or 'Loading robot model …')
        if ready and self.data.region is not None and self.data.show_region:
            text = 'Reachable region'
            painter.setFont(self._font(8.5))
            width = painter.fontMetrics().horizontalAdvance(text)
            x = self.width() - 14 - width
            painter.setPen(QtCore.Qt.NoPen)
            painter.setBrush(theme.with_alpha(theme.GREEN, 210))
            painter.drawRoundedRect(QtCore.QRectF(x - 18, 11, 12, 12), 3, 3)
            painter.setPen(QtGui.QColor(theme.MUTED))
            painter.drawText(QtCore.QPointF(x, 21), text)

    def _paint_side_overlay(self, painter):
        d = self.data
        p, pose = d.params, d.snap.pose
        j2, th3 = pose.j2, pose.theta3

        if d.ground_z is not None:
            painter.setPen(self._pen(theme.GRID_STRONG, 2))
            ground = d.ground_z + p.h
            painter.drawLine(self.to_px(RANGES[SIDE][0][0], ground), self.to_px(RANGES[SIDE][0][1], ground))
        self._paint_axis_labels(painter)

        shoulder = (0.0, p.h)
        elbow = (p.l1 * math.sin(j2), p.h + p.l1 * math.cos(j2))
        wrist = (elbow[0] + p.l2 * math.cos(th3), elbow[1] - p.l2 * math.sin(th3))
        tcp = (pose.rho, pose.z)

        if d.show_trail and len(d.trail) > 1:
            self._paint_trail(painter, [(math.hypot(x, y), z) for x, y, z in d.trail])

        # angle arcs with a dashed reference line each
        painter.setPen(self._pen(theme.MUTED, 1, QtCore.Qt.DashLine))
        s0 = self.to_px(*shoulder)
        painter.drawLine(s0, s0 + QtCore.QPointF(0, -78))
        e0 = self.to_px(*elbow)
        painter.drawLine(e0, e0 + QtCore.QPointF(72, 0))
        self._arc(painter, s0, 44, 90.0, -math.degrees(j2), theme.BLUE)
        self._arc(painter, e0, 38, 0.0, -math.degrees(th3), theme.GREEN)
        self._label(painter, s0 + QtCore.QPointF(-46, -58), f'J2 {fmt(math.degrees(j2), 1)}°', theme.BLUE, 9, bold=True, pill=True)
        self._label(painter, e0 + QtCore.QPointF(46, -26), f'J3 {fmt(math.degrees(th3), 1)}°', theme.GREEN, 9, bold=True, pill=True)

        # joint markers
        for point, colour in ((shoulder, theme.BLUE), (elbow, theme.GREEN), (wrist, theme.MUTED)):
            painter.setPen(self._pen(theme.PLOT, 1.5))
            painter.setBrush(QtGui.QColor(colour))
            painter.drawEllipse(self.to_px(*point), 4.5, 4.5)

        # TCP crosshair with dashed projections onto the axes
        t0 = self.to_px(*tcp)
        (x0, x1), (y0, y1) = RANGES[SIDE]
        painter.setPen(self._pen(theme.ORANGE, 1, QtCore.Qt.DashLine))
        painter.drawLine(t0, self.to_px(tcp[0], y0))
        painter.drawLine(t0, self.to_px(x1, tcp[1]))
        self._crosshair(painter, t0)
        painter.setBrush(QtCore.Qt.NoBrush)

    def _paint_top_overlay(self, painter):
        d = self.data
        pose = d.snap.pose
        self._paint_axis_labels(painter)
        (x0, x1), _ = RANGES[TOP]

        painter.setPen(self._pen(theme.RED, 1, QtCore.Qt.DotLine))
        painter.drawLine(self.to_px(0, 0), self.to_px(x1, 0))
        o = self.to_px(0, 0)
        self._arc(painter, o, 62, 0.0, math.degrees(pose.j1), theme.VIOLET)
        mid = pose.j1 / 2.0
        self._label(painter, o + QtCore.QPointF(74 * math.cos(mid) - 18, -74 * math.sin(mid) + 4),
                    f'J1 {fmt(math.degrees(pose.j1), 1)}°', theme.VIOLET, 9, bold=True, pill=True)
        painter.setBrush(QtGui.QColor(theme.VIOLET))
        painter.setPen(self._pen(theme.PLOT, 1.5))
        painter.drawEllipse(o, 5, 5)

        if d.show_trail and len(d.trail) > 1:
            self._paint_trail(painter, [(x, y) for x, y, _ in d.trail])

        t0 = self.to_px(pose.x, pose.y)
        yaw = pose.yaw
        direction = QtCore.QPointF(math.cos(yaw), -math.sin(yaw))
        tip = t0 + direction * 44
        painter.setPen(self._pen(theme.PINK, 2))
        painter.drawLine(t0, tip)
        normal = QtCore.QPointF(-direction.y(), direction.x())
        head = QtGui.QPolygonF([tip + direction * 4, tip - direction * 7 + normal * 5, tip - direction * 7 - normal * 5])
        painter.setBrush(QtGui.QColor(theme.PINK))
        painter.drawPolygon(head)
        self._label(painter, tip + QtCore.QPointF(6, -6), f'r {fmt(math.degrees(yaw), 1)}°', theme.PINK, 9, bold=True, pill=True)
        self._crosshair(painter, t0)
        painter.setBrush(QtCore.Qt.NoBrush)

    def _arc(self, painter, centre, radius, start_deg, span_deg, colour):
        painter.setPen(self._pen(colour, 2))
        painter.setBrush(QtCore.Qt.NoBrush)
        rect = QtCore.QRectF(centre.x() - radius, centre.y() - radius, 2 * radius, 2 * radius)
        painter.drawArc(rect, int(start_deg * 16), int(span_deg * 16))

    def _crosshair(self, painter, point):
        painter.setPen(self._pen(theme.ORANGE, 2))
        painter.setBrush(QtCore.Qt.NoBrush)
        painter.drawEllipse(point, 8, 8)
        painter.drawLine(point + QtCore.QPointF(-12, 0), point + QtCore.QPointF(12, 0))
        painter.drawLine(point + QtCore.QPointF(0, -12), point + QtCore.QPointF(0, 12))

    def _paint_trail(self, painter, points):
        pixels = [self.to_px(x, y) for x, y in points]
        for i in range(1, len(pixels)):
            alpha = int(40 + 180 * i / len(pixels))
            colour = QtGui.QColor(theme.ORANGE)
            colour.setAlpha(alpha)
            painter.setPen(self._pen(colour, 1.6))
            painter.drawLine(pixels[i - 1], pixels[i])
