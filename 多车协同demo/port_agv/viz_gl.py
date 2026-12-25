"""三维教学窗口：港口场地、集装箱、OriginBot 和激光雷达。"""

from __future__ import annotations

import math
import sys

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont, QSurfaceFormat
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QRadioButton,
    QTextEdit,
    QVBoxLayout,
    QWidget,
    QOpenGLWidget,
)
from OpenGL.GL import (
    GL_AMBIENT,
    GL_AMBIENT_AND_DIFFUSE,
    GL_COLOR_BUFFER_BIT,
    GL_COLOR_MATERIAL,
    GL_DEPTH_BUFFER_BIT,
    GL_DEPTH_TEST,
    GL_DIFFUSE,
    GL_FRONT_AND_BACK,
    GL_LIGHT0,
    GL_LIGHT_MODEL_AMBIENT,
    GL_LIGHTING,
    GL_LINES,
    GL_MODELVIEW,
    GL_POSITION,
    GL_PROJECTION,
    GL_QUADS,
    GL_SMOOTH,
    GL_COMPILE,
    glBegin,
    glCallList,
    glClear,
    glClearColor,
    glColor3f,
    glColorMaterial,
    glDeleteLists,
    glDisable,
    glEnable,
    glEnd,
    glEndList,
    glGenLists,
    glLightModelfv,
    glLightfv,
    glLineWidth,
    glLoadIdentity,
    glMatrixMode,
    glNewList,
    glNormal3f,
    glPopMatrix,
    glPushMatrix,
    glRotatef,
    glShadeModel,
    glTranslatef,
    glVertex3f,
    glViewport,
)
from OpenGL.GLU import gluLookAt, gluPerspective

from .dispatch import STRATEGIES
from .map_model import default_map_path
from .robot import BODY_LENGTH, BODY_WIDTH
from .world import World

BODY_HEIGHT = 0.147
BOX_HEIGHT = 0.162
WALL_HEIGHT = 0.18
MAP_CHOICES = (
    ("一期 3.6×2.7 m", 1),
    ("二期 5.4×4.2 m", 2),
    ("三期 6.0×4.8 m", 3),
    ("梅山大场景 40.7×19.6 m", 4),
)
ZONE_COLOR = {
    "yard": (0.93, 0.91, 0.86),
    "gate": (0.84, 0.82, 0.76),
    "open": (0.91, 0.89, 0.84),
    "quay": (0.80, 0.77, 0.70),
    "water": (0.45, 0.66, 0.72),
    "zone": (0.94, 0.93, 0.90),
}
OBS_COLOR = {
    "box40": (0.72, 0.33, 0.25),
    "box20": (0.78, 0.63, 0.17),
    "pillar": (0.31, 0.33, 0.35),
    "wall": (0.36, 0.38, 0.40),
}


def _box_height(port) -> float:
    try:
        denom = float(str(port.scale).split(":")[-1])
        return 2.591 / max(denom, 1.0)
    except (TypeError, ValueError):
        return BOX_HEIGHT


def _hex(color: str) -> tuple[float, float, float]:
    color = color.lstrip("#")
    return tuple(int(color[i : i + 2], 16) / 255.0 for i in (0, 2, 4))


def _box(x, y, z, sx, sy, sz, color) -> None:
    glColor3f(*color)
    x0, x1 = x, x + sx
    y0, y1 = y, y + sy
    z0, z1 = z, z + sz
    faces = (
        ((0, 0, 1), ((x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1))),
        ((0, 0, -1), ((x0, y0, z0), (x0, y1, z0), (x1, y1, z0), (x1, y0, z0))),
        ((0, -1, 0), ((x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1))),
        ((0, 1, 0), ((x0, y1, z0), (x0, y1, z1), (x1, y1, z1), (x1, y1, z0))),
        ((-1, 0, 0), ((x0, y0, z0), (x0, y0, z1), (x0, y1, z1), (x0, y1, z0))),
        ((1, 0, 0), ((x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1))),
    )
    glBegin(GL_QUADS)
    for normal, verts in faces:
        glNormal3f(*normal)
        for vx, vy, vz in verts:
            glVertex3f(vx, vy, vz)
    glEnd()


class PortGLWidget(QOpenGLWidget):
    def __init__(self, app_ref: "Demo3DWindow"):
        super().__init__()
        self.app_ref = app_ref
        self.yaw = 42.0
        self.pitch = 38.0
        self.distance = 7.2
        self.last_pos = None
        self.static_list = 0
        self.static_key = None
        self.setMinimumSize(860, 640)

    def initializeGL(self) -> None:
        glClearColor(0.78, 0.82, 0.86, 1.0)
        glEnable(GL_DEPTH_TEST)
        glEnable(GL_LIGHTING)
        glEnable(GL_LIGHT0)
        glEnable(GL_COLOR_MATERIAL)
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE)
        glShadeModel(GL_SMOOTH)
        glLightModelfv(GL_LIGHT_MODEL_AMBIENT, (0.58, 0.58, 0.58, 1.0))
        glLightfv(GL_LIGHT0, GL_AMBIENT, (0.28, 0.28, 0.28, 1.0))
        glLightfv(GL_LIGHT0, GL_DIFFUSE, (0.82, 0.82, 0.82, 1.0))

    def resizeGL(self, w: int, h: int) -> None:
        glViewport(0, 0, max(1, w), max(1, h))

    def paintGL(self) -> None:
        world = self.app_ref.world
        port = world.port
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        aspect = max(0.2, self.width() / max(1, self.height()))
        far = max(80.0, self.distance * 4.0 + max(port.width, port.height) * 2.0)
        gluPerspective(42.0, aspect, 0.05, far)
        glMatrixMode(GL_MODELVIEW)
        glLoadIdentity()
        glLightfv(GL_LIGHT0, GL_POSITION, (0.35, -0.55, 1.0, 0.0))
        cx, cy = port.width / 2.0, port.height / 2.0
        pitch = math.radians(self.pitch)
        yaw = math.radians(self.yaw)
        eye_x = cx + self.distance * math.cos(pitch) * math.cos(yaw)
        eye_y = cy + self.distance * math.cos(pitch) * math.sin(yaw)
        eye_z = 0.35 + self.distance * math.sin(pitch)
        gluLookAt(eye_x, eye_y, eye_z, cx, cy, 0.05, 0.0, 0.0, 1.0)
        self._ensure_static_list(world)
        if self.static_list:
            glCallList(self.static_list)
        self._draw_locks(world)
        if self.app_ref.show_lidar:
            self._draw_lidar(world)
        for robot in world.robots:
            self._draw_robot(robot, world.port.width)

    def _ensure_static_list(self, world: World) -> None:
        key = (world.port.title, len(world.port.obstacles), world.port.width, world.port.height)
        if self.static_list and self.static_key == key:
            return
        if self.static_list:
            glDeleteLists(self.static_list, 1)
        self.static_list = glGenLists(1)
        glNewList(self.static_list, GL_COMPILE)
        self._draw_static_port(world.port)
        glEndList()
        self.static_key = key

    def _draw_static_port(self, port) -> None:
        _box(0.0, 0.0, -0.02, port.width, port.height, 0.02, (0.90, 0.88, 0.83))
        for zone in port.zones:
            height = 0.004 if zone.kind != "water" else 0.012
            z = 0.001 if zone.kind != "water" else 0.002
            _box(zone.x, zone.y, z, zone.w, zone.h, height, ZONE_COLOR.get(zone.kind, (0.9, 0.9, 0.88)))
        for station in port.stations.values():
            sx, sy = port.xy(station.waypoint)
            _box(sx - 0.07, sy - 0.07, 0.008, 0.14, 0.14, 0.01, (0.86, 0.72, 0.28))
        for road in port.roads:
            _box(road.x, road.y, 0.0, road.w, road.h, 0.006, (0.55, 0.58, 0.61))
        for obs in port.obstacles:
            if obs.kind == "wall":
                _box(obs.x, obs.y, 0.006, obs.w, obs.h, WALL_HEIGHT, OBS_COLOR["wall"])
                continue
            if obs.kind == "pillar":
                _box(obs.x, obs.y, 0.006, obs.w, obs.h, 0.12, OBS_COLOR["pillar"])
                continue
            color = OBS_COLOR.get(obs.kind, (0.5, 0.5, 0.5))
            if obs.kind in ("box40", "box20"):
                palette = (
                    (0.72, 0.33, 0.25),
                    (0.25, 0.42, 0.55),
                    (0.78, 0.63, 0.17),
                    (0.28, 0.50, 0.38),
                )
                color = palette[hash(obs.id) % len(palette)]
            box_h = _box_height(port)
            layers = 1 + (hash(obs.id) % 2) if port.width > 10 else 1
            for layer in range(layers):
                shade = 1.0 - 0.08 * layer
                layer_color = tuple(max(0.08, c * shade) for c in color)
                _box(obs.x, obs.y, 0.006 + layer * box_h, obs.w, obs.h, box_h, layer_color)

    def _draw_locks(self, world: World) -> None:
        port = world.port
        glDisable(GL_LIGHTING)
        glLineWidth(2.0)
        glBegin(GL_LINES)
        for item in port.intersections.values():
            ix, iy = port.xy(item.waypoint)
            holder = world.locks.holder(item.id)
            if holder:
                glColor3f(0.75, 0.22, 0.18)
            else:
                glColor3f(0.17, 0.37, 0.54)
            for i in range(12):
                a0 = 2 * math.pi * i / 12
                a1 = 2 * math.pi * (i + 1) / 12
                glVertex3f(ix + item.radius * math.cos(a0), iy + item.radius * math.sin(a0), 0.02)
                glVertex3f(ix + item.radius * math.cos(a1), iy + item.radius * math.sin(a1), 0.02)
        glEnd()
        glEnable(GL_LIGHTING)

    def _draw_lidar(self, world: World) -> None:
        robot = self.app_ref.selected_robot()
        if robot is None or robot.scan is None:
            return
        glDisable(GL_LIGHTING)
        glColor3f(0.88, 0.42, 0.32)
        glLineWidth(1.0)
        glBegin(GL_LINES)
        scan = robot.scan
        step = max(1, len(scan.ranges) // 60)
        z = BODY_HEIGHT + 0.01
        for i in range(0, len(scan.ranges), step):
            rng = scan.ranges[i]
            ang = robot.yaw + scan.angle_min + i * scan.angle_increment
            glVertex3f(robot.x, robot.y, z)
            glVertex3f(robot.x + rng * math.cos(ang), robot.y + rng * math.sin(ang), z)
        glEnd()
        glEnable(GL_LIGHTING)

    def _draw_robot(self, robot, map_width: float) -> None:
        glPushMatrix()
        glTranslatef(robot.x, robot.y, 0.0)
        glRotatef(math.degrees(robot.yaw), 0.0, 0.0, 1.0)
        color = _hex(robot.color)
        if map_width > 10:
            _box(-0.16, -0.16, 0.012, 0.32, 0.32, 0.012, color)
        _box(-BODY_LENGTH / 2, -BODY_WIDTH / 2, 0.02, BODY_LENGTH, BODY_WIDTH, BODY_HEIGHT - 0.02, color)
        _box(BODY_LENGTH / 2 - 0.03, -0.02, 0.05, 0.04, 0.04, 0.03, (0.95, 0.95, 0.95))
        _box(-0.03, -0.03, BODY_HEIGHT, 0.06, 0.06, 0.02, (0.15, 0.16, 0.17))
        mast = 0.55 if map_width > 10 else 0.22
        _box(-0.012, -0.012, BODY_HEIGHT + 0.02, 0.024, 0.024, mast, color)
        _box(-0.05, -0.01, BODY_HEIGHT + mast - 0.02, 0.10, 0.02, 0.06, color)
        if robot.carrying:
            _box(-0.16, -0.076, 0.03, 0.061, 0.151, 0.065, (0.25, 0.42, 0.55))
        glPopMatrix()

    def mousePressEvent(self, event) -> None:
        self.last_pos = event.pos()

    def mouseMoveEvent(self, event) -> None:
        if self.last_pos is None:
            return
        dx = event.x() - self.last_pos.x()
        dy = event.y() - self.last_pos.y()
        if event.buttons() & Qt.LeftButton:
            self.yaw += dx * 0.4
            self.pitch = max(12.0, min(80.0, self.pitch + dy * 0.3))
        self.last_pos = event.pos()
        self.update()

    def wheelEvent(self, event) -> None:
        delta = event.angleDelta().y()
        span = math.hypot(self.app_ref.world.port.width, self.app_ref.world.port.height)
        self.distance = max(2.4, min(max(16.0, span * 1.8), self.distance - delta * 0.008 * max(1.0, span / 8.0)))
        self.update()


class Demo3DWindow(QMainWindow):
    def __init__(self, world: World):
        super().__init__()
        self.world = world
        self.paused = False
        self.speed = 1.0
        self.show_lidar = True
        self.selected = world.robots[0].id if world.robots else None
        self.setWindowTitle("宁波舟山港 · OriginBot 三维多车协同")
        self.resize(1480, 900)
        self._build()
        span = math.hypot(world.port.width, world.port.height)
        self.gl.distance = max(5.4, span * 0.78)
        if world.port.width > 10:
            self.gl.pitch = 52.0
            self.resize(1600, 960)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(50)

    def selected_robot(self):
        for robot in self.world.robots:
            if robot.id == self.selected:
                return robot
        return self.world.robots[0] if self.world.robots else None

    def _build(self) -> None:
        root = QWidget()
        layout = QHBoxLayout(root)
        self.gl = PortGLWidget(self)
        layout.addWidget(self.gl, 1)

        side = QWidget()
        side.setFixedWidth(340)
        col = QVBoxLayout(side)
        title = QLabel(self.world.port.title)
        title.setWordWrap(True)
        title.setFont(QFont("Noto Sans CJK SC", 12, QFont.Bold))
        col.addWidget(title)
        hint = QLabel("左键拖动旋转，滚轮缩放。车到站后原地等待，假装装卸。")
        hint.setWordWrap(True)
        col.addWidget(hint)

        col.addWidget(QLabel("港口地图"))
        self.map_box = QComboBox()
        for name, _phase in MAP_CHOICES:
            self.map_box.addItem(name)
        self.map_box.setCurrentIndex(self._map_index())
        self.map_box.currentIndexChanged.connect(self._on_map)
        col.addWidget(self.map_box)

        row = QHBoxLayout()
        self.pause_btn = QPushButton("暂停")
        self.pause_btn.clicked.connect(self._toggle_pause)
        row.addWidget(self.pause_btn)
        self.speed_box = QComboBox()
        self.speed_box.addItems(["0.5x", "1x", "2x", "4x"])
        self.speed_box.setCurrentText("1x")
        self.speed_box.currentTextChanged.connect(self._on_speed)
        row.addWidget(self.speed_box)
        col.addLayout(row)

        col.addWidget(QLabel("派单策略"))
        self.strategy_buttons = {}
        for key, label in (
            ("sequential", "L0 顺序分配"),
            ("nearest", "L1 最近优先"),
            ("congestion", "L2 拥堵感知"),
        ):
            btn = QRadioButton(label)
            btn.setChecked(self.world.strategy == key)
            btn.toggled.connect(lambda checked, k=key: self._on_strategy(k, checked))
            self.strategy_buttons[key] = btn
            col.addWidget(btn)

        self.lidar_box = QCheckBox("显示激光雷达")
        self.lidar_box.setChecked(True)
        self.lidar_box.toggled.connect(self._on_lidar)
        col.addWidget(self.lidar_box)

        self.status = QLabel()
        self.status.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        self.status.setWordWrap(True)
        self.status.setMaximumHeight(240)
        col.addWidget(self.status)
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        col.addWidget(self.log, 1)
        layout.addWidget(side)
        self.setCentralWidget(root)

    def _map_index(self) -> int:
        title = self.world.port.title
        for i, (name, _phase) in enumerate(MAP_CHOICES):
            if name.split()[0] in title or name[:2] in title:
                return i
        if "梅东" in title or "梅山" in title:
            return 3
        return 2

    def _toggle_pause(self) -> None:
        self.paused = not self.paused
        self.pause_btn.setText("继续" if self.paused else "暂停")

    def _on_speed(self, text: str) -> None:
        self.speed = float(text.replace("x", ""))

    def _on_strategy(self, key: str, checked: bool) -> None:
        if checked:
            self.world.set_strategy(key)

    def _on_lidar(self, checked: bool) -> None:
        self.show_lidar = checked

    def _on_map(self, index: int) -> None:
        phase = MAP_CHOICES[index][1]
        strategy = self.world.strategy
        self.paused = True
        self.status.setText("正在切换地图，请稍候…")
        QApplication.setOverrideCursor(Qt.WaitCursor)
        QApplication.processEvents()
        try:
            self.world = World.from_map(default_map_path(phase), strategy=strategy, robot_count=None)
            self.selected = self.world.robots[0].id if self.world.robots else None
            self.gl.static_key = None
            span = math.hypot(self.world.port.width, self.world.port.height)
            self.gl.distance = max(5.4, span * 0.78)
            self.gl.pitch = 52.0 if self.world.port.width > 10 else 38.0
            self.gl.update()
            QApplication.processEvents()
        finally:
            QApplication.restoreOverrideCursor()
            self.paused = False
            self.pause_btn.setText("暂停")

    def _tick(self) -> None:
        if not self.paused and not self.world.finished:
            steps = max(1, int(self.speed * 2))
            for _ in range(steps):
                # 控制不靠每台车的全向雷达，窗口里只给当前选中车扫一圈，避免大场景卡顿。
                self.world.step(0.05, sense=False)
        if self.show_lidar:
            selected = self.selected_robot()
            if selected is not None:
                selected.sense(self.world.port, self.world.robots, beams=72)
        self.gl.update()
        self._refresh_text()

    def _refresh_text(self) -> None:
        snap = self.world.snapshot()
        lines = [
            f"时间 {snap['time']:.1f}s    碰撞 {snap['collisions']}",
            f"策略 {snap['strategy']}    {'已完成' if snap['finished'] else '运行中'}",
            "",
        ]
        for robot in snap["robots"]:
            task = robot["task_id"] or "-"
            wait = f"  {robot['wait_reason']}" if robot["wait_reason"] else ""
            cargo = "载箱" if robot["carrying"] else "空车"
            lines.append(f"{robot['id']}  {robot['state']}  {task}  {cargo}{wait}")
        lines.append("")
        shown = snap["tasks"][:8]
        for task in shown:
            who = task["assigned_to"] or "-"
            lines.append(f"{task['id']} {task['status']:8} {who}  {task['pickup']}→{task['dropoff']}")
        if len(snap["tasks"]) > len(shown):
            lines.append(f"… 还有 {len(snap['tasks']) - len(shown)} 个任务")
        self.status.setText("\n".join(lines))
        self.log.setPlainText("\n".join(self.world.events[-18:]))
        self.log.verticalScrollBar().setValue(self.log.verticalScrollBar().maximum())


def run_gui(world: World) -> None:
    fmt = QSurfaceFormat()
    fmt.setDepthBufferSize(24)
    fmt.setVersion(2, 1)
    fmt.setProfile(QSurfaceFormat.CompatibilityProfile)
    QSurfaceFormat.setDefaultFormat(fmt)
    app = QApplication.instance() or QApplication(sys.argv)
    window = Demo3DWindow(world)
    window.show()
    app.exec_()
