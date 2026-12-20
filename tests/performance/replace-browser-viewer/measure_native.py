"""Серия нагрузочных измерений после перехода на штатные окна Gazebo и RViz.

Сценарий повторяет методику `measure_iiwa.py`: прогрев 15 с, затем 60 с
сбора с шагом 1 с, отдельные повторы. Запускается из корня проекта после
`source install/setup.bash`. Имена режимов — через `+`, например:
`headless`, `gazebo`, `rviz`, `both`, `both+no-cameras`, `both+one-camera`,
`both+points-off`, `both+active-consumer`, `headless+no-cameras`,
`headless+no-cameras+empty`.
"""
import json
import os
from pathlib import Path
import subprocess as sp
import sys
import time

import psutil
import yaml
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QPainter
from PyQt5.QtWidgets import QApplication, QWidget
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

now = time.monotonic
out = Path(sys.argv[1]).absolute()
HERE = Path(__file__).resolve().parent
out.mkdir(exist_ok=True, parents=True)
os.environ.update(
    COBOT_STATE_DIR=str(out / "state"),
    ROS_DOMAIN_ID=os.environ.get("COBOT_MEASURE_DOMAIN", "151"),
    GZ_PARTITION="series-iiwa-151",
)


def power():
    base = Path("/sys/class/power_supply")
    return [int((base / name).read_text()) for name in ["AC0/online", "BAT0/capacity", "BAT0/power_now"]]


def text(*args):
    p = sp.run(args, stdout=sp.PIPE, stderr=sp.STDOUT, text=True, timeout=12)
    return p.stdout


class Probe(QWidget):
    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), Qt.blue if len(self.frames) % 2 else Qt.green)
        painter.end()
        self.frames.append(now())


def mode_config(mode):
    """Создаёт вариант настроек для one-camera, points-off и empty."""
    tokens = set(mode.split("+"))
    data = yaml.safe_load((Path.cwd() / "cobot-setting.yaml").read_text(encoding="utf-8"))
    changed = False
    if "one-camera" in tokens:
        for entry in data["digital_twin"]["gazebo"]["cameras"]:
            entry["enabled"] = "d455_top" in entry["path"]
            entry["points_enabled"] = True
        changed = True
    if "points-off" in tokens:
        for entry in data["digital_twin"]["gazebo"]["cameras"]:
            entry["enabled"] = True
            entry["points_enabled"] = False
        changed = True
    if "empty" in tokens:
        data["digital_twin"]["gazebo"]["world"] = "pkg://iiwa_description/gazebo/worlds/empty.sdf"
        changed = True
    if not changed:
        return None
    path = out / f"settings-{mode.replace('+', '_')}.yaml"
    path.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return path


def mode_args(mode):
    tokens = set(mode.split("+"))
    flags = []
    if "headless" in tokens:
        flags.append("--headless")
    if "gazebo" in tokens:
        flags.append("--gui")
    if "rviz" in tokens:
        flags.append("--rviz")
    if "both" in tokens:
        flags.extend(["--gui", "--rviz"])
    if "no-cameras" in tokens:
        flags.append("--no-cameras")
    config = mode_config(mode)
    if config is not None:
        flags.extend(["--settings", str(config)])
    return flags


def stats(roots, cache):
    result = {}
    seen = set()
    for root in roots:
        try:
            procs = [root, *root.children(recursive=True)]
        except psutil.Error:
            continue
        for proc in procs:
            try:
                if proc.pid in seen:
                    continue
                seen.add(proc.pid)
                proc = cache.setdefault(proc.pid, proc)
                gpu = {}
                for fd in Path("/proc", str(proc.pid), "fdinfo").glob("*"):
                    try:
                        for line in fd.read_text().splitlines():
                            if line.startswith("drm-engine-"):
                                name, value = line.split(":")
                                gpu[name] = gpu.get(name, 0) + int(value.split()[0])
                    except OSError:
                        pass
                result[proc.pid] = [proc.name(), proc.cpu_percent(), proc.memory_info().rss, gpu]
            except psutil.Error:
                pass
    return result


def run(mode, repeat):
    name = f"{mode}-{repeat}"
    print(name, power(), flush=True)
    flags = mode_args(mode)
    tokens = set(mode.split("+"))
    consumer = None
    with (out / (name + ".log")).open("w") as log:
        server = sp.Popen(["cobot", "run", "local", "--simulate", *flags], stdout=log, stderr=log)
        try:
            start = now()
            while now() - start < 65:
                if server.poll() is not None:
                    raise RuntimeError(f"Запуск прерван: {log.read_text()[-3000:]}")
                if clock[1] > start:
                    break
                time.sleep(0.5)
            else:
                raise RuntimeError("Нет часов /clock")

            if "active-consumer" in tokens:
                consumer_env = dict(os.environ)
                consumer_env["ROS_DOMAIN_ID"] = os.environ["ROS_DOMAIN_ID"]
                consumer = sp.Popen(
                    [sys.executable, str(HERE / "camera_consumer.py"), "--duration", "150"],
                    stdout=(out / (name + ".consumer.log")).open("w"),
                    stderr=sp.STDOUT,
                    env=consumer_env,
                )

            state = json.loads((out / "state/instance.json").read_text())
            os.environ["GZ_PARTITION"] = state.get("partition", "series-iiwa-151")
            if state.get("requested"):
                deadline = now() + 40
                while True:
                    windows = json.loads(text("cobot", "status", "--json"))["windows"]
                    if all(windows[k]["open"] == v for k, v in state["requested"].items()):
                        break
                    if now() > deadline:
                        raise RuntimeError(f"Окна не открылись: {windows}")
                    time.sleep(0.5)
                tree = text("xwininfo", "-root", "-tree")
                for kind, requested in state["requested"].items():
                    if requested:
                        print([line for line in tree.splitlines() if kind in line.lower()], file=log)
            print(text("gz", "model", "--list"), text("gz", "topic", "-l"), file=log, flush=True)
            roots = [psutil.Process(server.pid)]
            if consumer is not None:
                roots.append(psutil.Process(consumer.pid))
            cache = {}
            start = now()
            with (out / (name + ".jsonl")).open("w") as f:
                for n in range(-15, 61):
                    if n == 0 and state.get("requested"):
                        tree = text("xwininfo", "-root", "-tree")
                        for k, wanted in state["requested"].items():
                            if wanted and k not in tree.lower():
                                raise RuntimeError(f"Нет окна {k}")
                    time.sleep(max(0, start + n + 15 - now()))
                    stamp = now()
                    frames = probe.frames
                    probe.frames = []
                    row = dict(n=n, t=stamp, clock=clock[0], frames=frames, power=power(),
                               mem=psutil.virtual_memory().available, swap=psutil.swap_memory().used,
                               procs=stats(roots, cache), ws={})
                    print(json.dumps(row, separators=(",", ":")), file=f, flush=True)
                    if row["power"][1] <= 25 or row["mem"] < 1200 * 1024**2 or stamp - start - n - 15 > 3:
                        raise RuntimeError("Прерывание по ресурсам")
        finally:
            if consumer is not None:
                consumer.terminate()
                try:
                    consumer.wait(timeout=8)
                except sp.TimeoutExpired:
                    consumer.kill()
            sp.run(["cobot", "stop"], stdout=log, stderr=log, timeout=45)
            try:
                server.wait(timeout=25)
            except sp.TimeoutExpired:
                server.kill()
                server.wait(timeout=8)


def work():
    try:
        for mode in sys.argv[2:]:
            for repeat in range(1, 4):
                if power()[1] <= 25:
                    raise RuntimeError("Заряд батареи")
                run(mode, repeat)
        success.append(True)
    finally:
        app.quit()


if __name__ == "__main__":
    success = []
    with (out / "profile.txt").open("w") as f:
        print(power(), file=f)
        for cmd in [
            "git rev-parse HEAD",
            "git status --short",
            "sha256sum cobot-setting.yaml",
            f"cat /sys/class/power_supply/AC0/online",
            "cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor",
            "glxinfo -B",
            "gz sim --versions",
            "uname -a",
            "xauth list",
        ]:
            print(cmd, text(*cmd.split()), file=f)
    rclpy.init()
    node = rclpy.create_node("load_monitor_native")
    clock = [0, 0]

    def on_clock(msg):
        clock[:] = [msg.clock.sec + 1e-9 * msg.clock.nanosec, now()]

    node.create_subscription(Clock, "/clock", on_clock, qos_profile_sensor_data)
    import threading
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    app = QApplication([])
    probe = Probe()
    probe.frames = []
    probe.setWindowFlags(Qt.WindowStaysOnTopHint | Qt.Tool)
    probe.setGeometry(10, 40, 90, 45)
    probe.show()
    timer = QTimer()
    timer.setTimerType(Qt.PreciseTimer)
    timer.timeout.connect(probe.update)
    timer.start(100)
    worker = threading.Thread(target=work)
    worker.start()
    app.exec()
    worker.join()
    rclpy.shutdown()
    spin.join()
    sys.exit(0 if success else 1)
