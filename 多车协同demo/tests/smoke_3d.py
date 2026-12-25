#!/usr/bin/env python3
"""打开三维窗口，跑几秒后截一张图，确认 OpenGL 场景能画出来。"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from PyQt5.QtCore import QTimer
from PyQt5.QtGui import QSurfaceFormat
from PyQt5.QtWidgets import QApplication

from port_agv.map_model import default_map_path
from port_agv.viz_gl import Demo3DWindow
from port_agv.world import World


def main() -> int:
    fmt = QSurfaceFormat()
    fmt.setDepthBufferSize(24)
    fmt.setVersion(2, 1)
    fmt.setProfile(QSurfaceFormat.CompatibilityProfile)
    QSurfaceFormat.setDefaultFormat(fmt)

    app = QApplication(sys.argv)
    world = World.from_map(default_map_path(3), strategy="nearest", robot_count=3)
    window = Demo3DWindow(world)
    window.show()

    out = ROOT / "output" / "phase3_3d.png"

    def capture() -> None:
        for _ in range(40):
            world.step(0.05)
        window.gl.update()
        app.processEvents()
        image = window.gl.grabFramebuffer()
        image.save(str(out))
        print(f"saved {out} size={image.width()}x{image.height()} t={world.time:.1f}")
        window.close()
        app.quit()

    QTimer.singleShot(800, capture)
    app.exec_()
    return 0 if out.exists() and out.stat().st_size > 1000 else 1


if __name__ == "__main__":
    raise SystemExit(main())
