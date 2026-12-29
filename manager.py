"""drone-nn app: train a drone to fly in MuJoCo and watch it.

Training runs in its own process (trainers/flight/train.py) that prints JSON lines;
the preview runs in a thread here. Nothing starts on its own, only from the buttons.
"""

from __future__ import annotations

import json
import os
import signal
import sys
import time

# On a laptop with two graphics chips, draw on the NVIDIA one: the live view is far too
# much for the other. DRONE_NN_GPU=default leaves the choice to the system.
if os.environ.get("DRONE_NN_GPU") != "default" and os.path.exists("/proc/driver/nvidia/version"):
    os.environ.setdefault("__NV_PRIME_RENDER_OFFLOAD", "1")
    os.environ.setdefault("__GLX_VENDOR_LIBRARY_NAME", "nvidia")

# The plain preview draws on NVIDIA's driver while the desktop may use its own: without this
# whichever comes first can lock the other one out of the graphics card.
os.environ.setdefault("__GLVND_DISALLOW_PATCHING", "1")

from PySide6.QtCore import QProcess, Qt, QTimer
from PySide6.QtWidgets import (
    QApplication, QHBoxLayout, QLabel, QMessageBox, QScrollArea, QVBoxLayout, QWidget,
)

from drone_nn import drones, model_backup
from drone_nn.config import ROOT, best_path, latest_path, merge_settings, write_live
from gui.common import (
    PageStack, PlayStopButton, TabBar, apply_dark_theme, gpu_available, load_settings,
    read_cpu_sample, read_gpu_percent, save_settings,
)
from gui.environment_tab import EnvironmentTab
from gui.fields import choice, get
from gui.flight_tab import FlightTab
from gui.shuffler_tab import ShufflerTab
from preview.worker import PreviewWorker

TRAIN = os.path.join(ROOT, "trainers", "flight", "train.py")
STOP_GRACE_MS = 8000            # time to save latest.pt before a hard kill
SUBTLE = "#8a8a92"
TABS = ["Trainer", "Play"]


def age_of(path) -> str:
    try:
        age = max(0, int(time.time() - os.path.getmtime(path)))
    except OSError:
        return "--"
    if age < 60:
        return f"{age}s old"
    if age < 3600:
        return f"{age // 60}m old"
    if age < 86400:
        return f"{age // 3600}h {age % 3600 // 60:02d}m old"
    return f"{age // 86400}d {age % 86400 // 3600}h old"


class Manager(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Drone NN")
        self.resize(1000, 760)
        self.setMinimumSize(520, 520)
        self.train_proc = None
        self.train_buf = b""
        self.preview = None
        self.cpu_prev = None

        self.loading = True
        saved = load_settings()
        drones.choose(saved.get("drone", drones.FIRST))
        self._build()
        self._restore(saved)
        self.loading = False
        write_live(self._settings())

        self._every(1500, self._tick_load)
        self._every(1000, self._tick_age)

    def _every(self, ms, slot):
        timer = QTimer(self)
        timer.setInterval(ms)
        timer.timeout.connect(slot)
        timer.start()
        slot()

    # ---- building -------------------------------------------------------- #
    def _build(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        self.topbar = self._build_topbar()
        root.addWidget(self.topbar)

        self.tabs = TabBar(TABS)
        self.play = PlayStopButton(on_click=self._on_play)
        self.environment = EnvironmentTab()
        self.flight = FlightTab(self.play, self.environment)
        self.shuffler = ShufflerTab()
        self.pages = PageStack()
        self.pages.addWidget(self.flight)
        self.pages.addWidget(self.shuffler)
        self.pages.currentChanged.connect(self._fill_height)

        self.tabs.changed.connect(self._on_tab)
        self.flight.changed.connect(self._on_changed)
        self.environment.changed.connect(self._on_changed)
        self.shuffler.changed.connect(self._on_changed)
        self.shuffler.full_changed.connect(self._on_full)
        self.flight.backup_clicked.connect(self._on_backup)
        self.flight.delete_clicked.connect(self._on_delete)
        self.flight.restore_clicked.connect(self._on_restore)
        panel = self.flight.preview
        panel.switched.connect(self._on_preview)
        panel.moved.connect(self._on_moved)
        panel.restart.connect(lambda: self.preview and self.preview.restart())

        body = QWidget()
        col = self.column = QVBoxLayout(body)
        col.setContentsMargins(14, 14, 14, 14)
        col.setSpacing(10)
        col.addWidget(self.tabs)
        col.addWidget(self.pages)
        col.addStretch(1)
        scroll = self.scroll = QScrollArea()
        scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOn)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setWidgetResizable(True)
        scroll.setWidget(body)
        root.addWidget(scroll, 1)

    def _fill_height(self, index):
        """The live view takes all the height there is; the other pages only what they need."""
        fills = self.pages.widget(index) is self.shuffler
        self.column.setStretch(1, int(fills))
        self.column.setStretch(2, int(not fills))

    def _on_full(self, full):
        """The live view over the whole screen: everything around it goes."""
        self.topbar.setVisible(not full)
        self.tabs.setVisible(not full)
        edge = 0 if full else 14
        self.column.setContentsMargins(edge, edge, edge, edge)
        self.scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff if full else Qt.ScrollBarAlwaysOn)
        if full:
            self.before_full = self.windowState()
            self.setWindowState(self.before_full | Qt.WindowFullScreen)
        else:
            self.setWindowState(self.before_full)

    def _build_topbar(self):
        bar = QWidget()
        bar.setObjectName("topbar")
        row = QHBoxLayout(bar)
        row.setContentsMargins(12, 8, 12, 8)
        logo = QLabel('<span style="letter-spacing:2px;color:#e6e6e6;">DRONE&nbsp;</span>'
                      '<span style="letter-spacing:2px;color:#3b82f6;">NN</span>')
        logo.setObjectName("logo")
        row.addWidget(logo)
        word = QLabel("Drone")
        word.setStyleSheet(f"color:{SUBTLE}; font-size:12px;")
        row.addSpacing(8)
        row.addWidget(word)
        self.drone = choice({drones.named(key).NAME: key for key in drones.KEYS}, drones.key())
        self.drone.setMinimumWidth(190)
        self.drone.setFocusPolicy(Qt.NoFocus)   # the keys are for flying
        self.drone.currentIndexChanged.connect(self._on_drone)
        self._allow_drones(True)
        row.addWidget(self.drone)
        row.addStretch(1)
        self.cpu_label, self.gpu_label = QLabel("CPU --%"), QLabel("GPU --%")
        for label in (self.cpu_label, self.gpu_label):
            label.setStyleSheet(f"color:{SUBTLE}; font-size:11px;")
            row.addWidget(label)
        self.gpu_label.setVisible(gpu_available())
        return bar

    # ---- top bar and model age ------------------------------------------- #
    def _tick_load(self):
        sample = read_cpu_sample()
        if sample and self.cpu_prev:
            idle, total = (a - b for a, b in zip(sample, self.cpu_prev))
            if total > 0:
                self.cpu_label.setText(f"CPU {100 * (total - idle) / total:.0f}%")
        self.cpu_prev = sample
        gpu = read_gpu_percent()
        self.gpu_label.setText("GPU --%" if gpu is None else f"GPU {gpu}%")

    def _tick_age(self, *_):
        panel = self.flight.preview
        panel.set_age(age_of(best_path() if panel.wishes.show == "best" else latest_path()))

    # ---- settings --------------------------------------------------------- #
    def _settings(self) -> dict:
        return merge_settings({
            "env": {**self.environment.values(),
                    **self.flight.env_values()},
            "stages": self.flight.stage_settings(),
            "ppo": self.flight.ppo_values()})

    def _on_tab(self, index):
        self.pages.setCurrentIndex(index)
        self._on_changed()

    def _on_changed(self):
        """Save every control, and hand the settings to a running trainer / preview."""
        if self.loading:
            return
        save_settings({"drone": drones.key(), "tab": TABS[self.tabs.index()], "flight": self.flight.persist(),
                       "environment": self.environment.persist(),
                       "shuffler": self.shuffler.persist()})
        settings = self._settings()
        self.flight.preview.set_training(settings["env"])
        write_live(settings)
        if self.preview is not None and self.preview.settings != settings:
            self.preview.settings = settings

    # ---- which drone ---------------------------------------------------------- #
    def _allow_drones(self, on):
        self.drone.setEnabled(on)
        self.drone.setToolTip("Which drone is trained and flown. Each has its own models, backups and training: nothing is lost by changing." if on else
                              "Stop training first: every drone has its own network.")

    def _on_drone(self):
        before, now, panel = drones.key(), get(self.drone), self.flight.preview
        if now == before:
            return
        self.loading, watching = True, self.preview is not None
        self._stop_preview()                    # all that flies, draws or sounds has the old one
        panel.nice.close()
        panel.sound.close()
        drones.choose(now)
        self.flight.set_drone(before, now)
        self.shuffler.set_drone()
        self.flight.set_status("")
        self.loading = False
        self._on_changed()
        self._tick_age()
        if watching:
            self._on_preview(True)

    def _restore(self, saved):
        if "drone" not in saved and "flight" in saved:      # from when there was only the Crazyflie: those numbers and colours are its own
            flight = saved["flight"]
            flight["other_stats"] = {"crazyflie": flight.pop("stats", {})}
            looks = flight.setdefault("preview", {})
            looks["other_colours"] = {"crazyflie": looks.pop("colours", {})}
        self.flight.restore(saved.get("flight", {}))
        self.environment.restore(saved.get("environment", {}))
        self.shuffler.restore(saved.get("shuffler", {}))
        self.flight.preview.set_training(self._settings()["env"])
        if saved.get("tab") == TABS[1]:
            self.tabs.set_index(1)
            self.pages.setCurrentIndex(1)

    # ---- training process -------------------------------------------------- #
    def _on_play(self):
        if self.train_proc is not None:
            self._stop_training()
            return
        self._allow_drones(False)
        self.flight.set_status("Starting...")
        self.train_buf = b""
        proc = self.train_proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.ForwardedErrorChannel)
        proc.readyReadStandardOutput.connect(self._on_train_output)
        proc.finished.connect(self._on_train_finished)
        proc.errorOccurred.connect(self._on_train_error)
        proc.start(sys.executable, [TRAIN, "--settings", json.dumps(self._settings())])
        self.play.set_running(True)

    def _stop_training(self):
        proc = self.train_proc
        self.flight.set_status("Stopping - saving the latest model...")
        proc.terminate()

        def kill_if_stuck():
            if self.train_proc is proc:
                proc.kill()
        QTimer.singleShot(STOP_GRACE_MS, kill_if_stuck)

    def _on_train_output(self):
        if self.train_proc is None:
            return
        self.train_buf += bytes(self.train_proc.readAllStandardOutput())
        *lines, self.train_buf = self.train_buf.split(b"\n")
        for line in lines:
            try:
                msg = json.loads(line)
            except ValueError:
                continue
            if not isinstance(msg, dict):
                continue
            self.flight.set_stats(msg)
            if msg.get("fatal"):
                self.flight.set_status(str(msg.get("status")), invalid=True)

    def _on_train_finished(self, code, status):
        self._on_train_output()                 # anything still waiting
        if self.train_proc is not None:
            self.train_proc.deleteLater()
        self.train_proc = None
        self.play.set_running(False)
        self._allow_drones(True)
        if code == 0 and status == QProcess.NormalExit:
            self.flight.set_status("Stopped - latest model saved")
        elif self.flight.status.property("invalid") != "true":
            self.flight.set_status("Training ended unexpectedly. Start the app from a "
                                   "terminal to see the error.", invalid=True)

    def _on_train_error(self, error):
        if error == QProcess.FailedToStart:     # the only error without "finished"
            self.train_proc = None
            self.play.set_running(False)
            self._allow_drones(True)
            self.flight.set_status("The trainer could not be started.", invalid=True)

    # ---- preview ------------------------------------------------------------ #
    def _on_preview(self, on):
        self._stop_preview()
        if not on:
            return
        panel = self.flight.preview
        worker = self.preview = PreviewWorker(
            panel.wishes, panel.camera, panel.place, self._settings(), self)
        worker.frame_ready.connect(self._on_frame)
        worker.status.connect(panel.show_status)
        worker.flying.connect(panel.set_trained)
        worker.flying.connect(self._tick_age)
        panel.state, panel.heard, panel.points = worker.state, worker.heard, worker.points
        worker.start()

    def _on_moved(self, place):
        if self.preview is not None:
            self.preview.place = place

    def _on_frame(self, image, small, scores):
        if self.sender() is self.preview:       # not one still queued from the last one
            self.flight.preview.show_frame(image, small, scores)

    def _stop_preview(self):
        worker, self.preview = self.preview, None
        if worker is not None:
            worker.stop()
            worker.wait(5000)
            worker.finished.connect(worker.deleteLater)
            if worker.isFinished():
                worker.deleteLater()

    # ---- backups ------------------------------------------------------------- #
    def _busy(self) -> bool:
        if self.train_proc is None:
            return False
        self.flight.set_status("Stop training first.", invalid=True)
        return True

    def _sure(self, title, text) -> bool:
        return QMessageBox.question(self, title, text, QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) == QMessageBox.Yes

    def _on_backup(self):
        if self._busy():
            return
        dest = model_backup.backup()
        self.flight.backups.refresh()
        self.flight.set_status(f"Backed up to {os.path.relpath(dest, ROOT)}" if dest
                               else "There are no models to back up yet.")

    def _on_restore(self, name):
        if not name:
            self.flight.set_status("No backup chosen.", invalid=True)
            return
        if self._busy() or not self._sure(
                "Restore backup", f"Restore {name}?\nIts models replace the current "
                "ones, which are backed up first."):
            return
        count, saved = model_backup.restore(name)
        self.flight.backups.refresh()
        text = f"Restored {count} model(s) from {name}"
        if saved:
            text += f"; the previous ones are in {os.path.relpath(saved, ROOT)}"
        self.flight.set_status(text, invalid=not count)

    def _on_delete(self):
        if self._busy() or not self._sure(
                "Delete latest", "Permanently delete latest.pt?\nThe next training starts "
                "with a new network. The best model is kept."):
            return
        self.flight.set_status("Deleted latest.pt" if model_backup.delete_latest()
                               else "There is no latest.pt to delete.")

    # ---- closing --------------------------------------------------------------- #
    def closeEvent(self, event):
        self.flight.preview.leave_full()
        self._on_changed()
        self._stop_preview()
        self.flight.preview.nice.close()
        self.flight.preview.sound.close()
        self.shuffler.stop()
        proc, self.train_proc = self.train_proc, None
        if proc is not None:
            proc.finished.disconnect(self._on_train_finished)
            proc.terminate()
            if not proc.waitForFinished(STOP_GRACE_MS):
                proc.kill()
                proc.waitForFinished(2000)
        event.accept()


def main():
    app = QApplication(sys.argv)
    apply_dark_theme(app)
    window = Manager()
    window.show()

    # Python only handles signals while it is running, so a timer wakes it regularly.
    signal.signal(signal.SIGTERM, lambda *_: QTimer.singleShot(0, window.close))
    signal.signal(signal.SIGINT, lambda *_: QTimer.singleShot(0, window.close))
    wake = QTimer()
    wake.timeout.connect(lambda: None)
    wake.start(200)

    code = app.exec()
    sys.stdout.flush()
    os._exit(code)              # skip teardown of OpenGL and torch, which can crash


if __name__ == "__main__":
    main()
