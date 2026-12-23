"""Локальная серия на выделенном домене ROS. Запуск из корня проекта."""
import json
import os
from pathlib import Path
import subprocess as sp
import sys
import tempfile
import threading
import time

import psutil
import requests
from websockets.sync.client import connect
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtWidgets import QApplication, QWidget
from PyQt5.QtGui import QPainter
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

now = time.monotonic
out = Path(sys.argv[1]).absolute()
out.mkdir(exist_ok=True, parents=True)
os.environ.update(COBOT_STATE_DIR=str(out/'state'), ROS_DOMAIN_ID='151',
                  GZ_PARTITION='series-iiwa-151', COBOT_NO_BROWSER='1')


def power():
    base = Path('/sys/class/power_supply')
    return [int((base / name).read_text()) for name in
            ['AC0/online','BAT0/capacity','BAT0/power_now']]


def text(*args):
    p = sp.run(args, stdout=sp.PIPE, stderr=sp.STDOUT, text=True, timeout=12)
    return p.stdout


class Probe(QWidget):
    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), Qt.blue if len(self.frames)%2 else Qt.green)
        painter.end()
        self.frames.append(now())


def launch_browser(folder, log):
    return sp.Popen(['google-chrome', '--no-first-run', '--no-default-browser-check',
                     '--window-size=1280,800', '--remote-debugging-port=0',
                     '--user-data-dir='+folder, 'about:blank'], stdout=log, stderr=log)


def instrument(folder):
    portfile = Path(folder)/'DevToolsActivePort'
    for i in range(60):
        if portfile.exists():
            break
        time.sleep(.2)
    base = 'http://127.0.0.1:'+portfile.read_text().splitlines()[0]
    target = next(x for x in requests.get(base+'/json', timeout=2).json() if x['type']=='page')
    ws = connect(target['webSocketDebuggerUrl'],proxy=None)
    def call(method, **params):
        ws.send(json.dumps(dict(id=1,method=method,params=params)))
        while True:
            data = json.loads(ws.recv(timeout=4))
            if data.get('id') == 1:
                return data['result']
    call('Page.enable')
    call('Page.addScriptToEvaluateOnNewDocument', source="""
        window.traffic = {};
        window.WebSocket = class extends WebSocket {
          constructor(...args) {
            super(...args);
            let key = new URL(this.url).pathname;
            let stats = traffic[key] ||= [0,0];
            this.addEventListener('message', ({data}) => {
              stats[0]++;
              stats[1]+=typeof data === 'string' ? data.length : data.size ?? data.byteLength;
            });
          }
        }""")
    call('Page.navigate',url='http://127.0.0.1:8008/')
    def counts():
        return call('Runtime.evaluate',expression='window.traffic',returnByValue=True)['result'].get('value')
    for _ in range(50):
        if counts():
            return counts
        time.sleep(.2)
    raise RuntimeError(call('Runtime.evaluate',expression='[location.href,document.title,typeof traffic]',returnByValue=True))


def stats(roots, cache):
    result = {}
    seen = set()
    for root in roots:
        for proc in [root, *root.children(recursive=True)]:
            try:
                if proc.pid in seen:
                    continue
                seen.add(proc.pid)
                proc = cache.setdefault(proc.pid,proc)
                gpu = {}
                for fd in Path('/proc',str(proc.pid),'fdinfo').glob('*'):
                    try:
                        for line in fd.read_text().splitlines():
                            if line.startswith('drm-engine-'):
                                name,value = line.split(':')
                                gpu[name] = gpu.get(name,0)+int(value.split()[0])
                    except OSError:
                        pass
                result[proc.pid] = [proc.name(),proc.cpu_percent(),proc.memory_info().rss,gpu]
            except psutil.Error:
                pass
    return result


def run(mode, repeat):
    name = f'{mode}-{repeat}'
    print(name, power(), flush=True)
    web = mode.startswith('web')
    flags = ['--'+f for f in mode.split('+')]
    with (out/(name+'.log')).open('w') as log, tempfile.TemporaryDirectory() as folder:
        server = sp.Popen(['cobot','run','local','--simulate',*flags], stdout=log,stderr=log)
        browser = None
        try:
            start = now()
            while now()-start < 65:
                if server.poll() is not None:
                    raise RuntimeError('Запуск прерван')
                if clock[1] > start:
                    if not web:
                        break
                    try:
                        if requests.get('http://127.0.0.1:8008/',timeout=2).ok:
                            break
                    except requests.RequestException:
                        pass
                time.sleep(.5)
            else:
                raise RuntimeError('Нет часов или сцены')
            roots = [psutil.Process(server.pid)]
            traffic = lambda: {}
            if web:
                browser = launch_browser(folder,log)
                roots.append(psutil.Process(browser.pid))
                traffic = instrument(folder)
            state = json.loads((out/'state/instance.json').read_text())
            os.environ["GZ_PARTITION"] = state.get("partition", "series-iiwa-151")
            if state.get("requested"):
                deadline = now()+40
                while True:
                    windows = json.loads(text('cobot','status','--json'))['windows']
                    if all(windows[k]['open'] == v for k,v in state['requested'].items()):
                        break
                    if now() > deadline:
                        raise RuntimeError(windows)
                    time.sleep(.5)
                tree = text("xwininfo","-root","-tree")
                for kind, requested in state["requested"].items():
                    if requested:
                        print([line for line in tree.splitlines() if kind in line.lower()],file=log)
            print(text('gz','model','--list'),text('gz','topic','-l'),file=log,flush=True)
            cache = {}
            start = now()
            with (out/(name+'.jsonl')).open('w') as f:
                for n in range(-15,61):
                    if n == 0 and state.get("requested"):
                        tree = text("xwininfo","-root","-tree")
                        for k, wanted in state["requested"].items():
                            if wanted and k not in tree.lower():
                                raise RuntimeError(f"Нет окна {k}")
                    time.sleep(max(0,start+n+15-now()))
                    stamp = now()
                    frames = probe.frames
                    probe.frames = []
                    row = dict(n=n,t=stamp,clock=clock[0],frames=frames,power=power(),
                               mem=psutil.virtual_memory().available,swap=psutil.swap_memory().used,
                               procs=stats(roots,cache),ws=traffic())
                    print(json.dumps(row,separators=(',',':')),file=f,flush=True)
                    if row['power'][1] <= 25 or row['mem'] < 1200*1024**2 or stamp-start-n-15>3:
                        raise RuntimeError('Прерывание по ресурсам')
        finally:
            if browser:
                browser.terminate()
                browser.wait(timeout=12)
            sp.run(['cobot','stop'], stdout=log,stderr=log,timeout=35)
            server.wait(timeout=20)


def work():
    try:
        for mode in sys.argv[2:]:
            for repeat in range(1,4):
                if power()[1] <= 25:
                    raise RuntimeError('Заряд')
                run(mode,repeat)
        success.append(True)
    finally:
        app.quit()


if __name__ == '__main__':
    success = []
    with (out/'profile.txt').open('w') as f:
        print(power(),file=f)
        for cmd in ['git rev-parse HEAD','git status --short','sha256sum cobot-setting.yaml',
                    'cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor',
                    'glxinfo -B','gz sim --versions','google-chrome --version','uname -a']:
            print(cmd,text(*cmd.split()),file=f)
    rclpy.init()
    node = rclpy.create_node('load_monitor')
    clock = [0,0]
    def on_clock(msg):
        clock[:] = [msg.clock.sec+1e-9*msg.clock.nanosec,now()]
    node.create_subscription(Clock,'/clock',on_clock,qos_profile_sensor_data)
    spin = threading.Thread(target=rclpy.spin,args=(node,),daemon=True)
    spin.start()
    app = QApplication([])
    probe = Probe()
    probe.frames = []
    probe.setWindowFlags(Qt.WindowStaysOnTopHint | Qt.Tool)
    probe.setGeometry(10,40,90,45)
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
