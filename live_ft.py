
import sys
import numpy as np
import pyqtgraph as pg
import rtde_receive

from PyQt6.QtWidgets import QApplication
from PyQt6.QtCore import QTimer

ROBOT_IP = "192.168.2.7"

rtde = rtde_receive.RTDEReceiveInterface(
    ROBOT_IP, 125
)

app = QApplication(sys.argv)

window = pg.GraphicsLayoutWidget(
    show=True,
    title="UR5e Force/Torque Monitor"
)

window.resize(1100, 750)

names = ["Fx", "Fy", "Fz", "Tx", "Ty", "Tz"]
colors = ["r", "g", "b", "r", "g", "b"]

buffers = np.zeros((6, 500))
times = np.full(500, np.nan)
curves = []

start = rtde.getTimestamp()

for i, name in enumerate(names):
    plot = window.addPlot(
        row=i // 3,
        col=i % 3,
        title=name
    )

    plot.setLabel("bottom", "Time", units="s")
    plot.setLabel(
        "left", name,
        units="N" if i < 3 else "Nm"
    )

    plot.showGrid(x=True, y=True)

    curves.append(
        plot.plot(pen=pg.mkPen(colors[i], width=2))
    )

def update():
    global buffers, times

    if not rtde.isConnected():
        timer.stop()
        window.setWindowTitle("RTDE disconnected")
        return

    wrench = rtde.getActualTCPForce()
    t = rtde.getTimestamp() - start

    buffers = np.roll(buffers, -1, axis=1)
    buffers[:, -1] = wrench

    times = np.roll(times, -1)
    times[-1] = t

    valid = np.isfinite(times)

    for i in range(6):
        curves[i].setData(
            times[valid], buffers[i, valid]
        )

timer = QTimer()
timer.timeout.connect(update)
timer.start(20)

app.aboutToQuit.connect(rtde.disconnect)
sys.exit(app.exec())
