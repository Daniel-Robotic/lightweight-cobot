"""HTTP-сервер интерактивной сцены iiwa_visualization.

Сервер отдаёт локальный клиент Gzweb, проксирует управляющие вызовы /api/v1
этапа 12 и поднимает официальный плагин websocket_server из gz-launch для
чтения сцены. Мост Gzweb допускает только операции чтения сцены и локальные
ресурсы; управление миром и объектами идёт исключительно через /api/v1.
"""

from __future__ import annotations

import asyncio
import glob
import json
import logging
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Optional

import uvicorn
from fastapi import FastAPI, Request, WebSocket
from fastapi.responses import FileResponse, JSONResponse, Response

from .assets import AssetResolver
from .bridge import GzwebBridge
from .config import (
    ApiConfig,
    GzwebConfig,
    ServerConfig,
    VisualizationConfig,
    VisualizationConfigError,
    load_visualization_config,
)

LOGGER = logging.getLogger("iiwa_visualization")


def _free_port() -> int:
    """Возвращает свободный TCP-порт на 127.0.0.1."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _find_web_dir() -> Path:
    """Находит установленный каталог локальных ресурсов web."""
    try:
        from ament_index_python.packages import get_package_share_directory

        candidate = Path(get_package_share_directory("iiwa_visualization")) / "web"
    except Exception:
        candidate = Path(__file__).resolve().parent / "web"
    if not (candidate / "index.html").is_file():
        raise FileNotFoundError(
            f"Не найдены локальные ресурсы клиента iiwa_visualization: {candidate}"
        )
    return candidate


def _find_gz_launch_root(explicit: str = "") -> Path:
    """Находит каталог gz_launch_vendor с плагином websocket_server."""
    candidates = []
    if explicit:
        candidates.append(Path(explicit))
    env_root = os.environ.get("IIWA_GZ_LAUNCH_ROOT", "").strip()
    if env_root:
        candidates.append(Path(env_root))
    candidates.extend(
        [
            Path("/opt/ros/jazzy/opt/gz_launch_vendor"),
            Path("/opt/ros/jazzy/opt/gz_launch7_vendor"),
        ]
    )
    for pattern in ("/opt/ros/*/opt/gz_launch*_vendor",):
        candidates.extend(Path(item) for item in sorted(glob.glob(pattern)))
    seen = set()
    for candidate in candidates:
        text = str(candidate)
        if text in seen:
            continue
        seen.add(text)
        executable = candidate / "lib" / "gz" / "launch7" / "gz-launch"
        plugin = candidate / "lib" / "gz-launch-7" / "plugins" / "libgz-launch-websocket-server.so"
        if executable.is_file() and plugin.is_file():
            return candidate
    raise FileNotFoundError(
        "Не найден установленный gz_launch_vendor с плагином websocket_server; "
        "установите ros-jazzy-gz-launch-vendor или задайте gz_launch_root / IIWA_GZ_LAUNCH_ROOT"
    )


def _gz_launch_child_env(root: Path) -> Dict[str, str]:
    """Готовит окружение gz-launch с библиотеками и плагинами gz_launch_vendor."""
    env = dict(os.environ)
    lib_dirs = [
        str(root / "lib"),
        str(root / "lib" / "gz-launch-7" / "plugins"),
    ]
    for pattern in ("/opt/ros/jazzy/opt/*_vendor/lib",):
        lib_dirs.extend(sorted(glob.glob(pattern)))
    existing = [item for item in env.get("LD_LIBRARY_PATH", "").split(os.pathsep) if item]
    merged: list[str] = []
    for item in [*lib_dirs, *existing]:
        if item and item not in merged and Path(item).is_dir():
            merged.append(item)
    env["LD_LIBRARY_PATH"] = os.pathsep.join(merged)
    plugin_dir = str(root / "lib" / "gz-launch-7" / "plugins")
    plugins = [item for item in env.get("GZ_LAUNCH_PLUGIN_PATH", "").split(os.pathsep) if item]
    if plugin_dir not in plugins:
        plugins.insert(0, plugin_dir)
    env["GZ_LAUNCH_PLUGIN_PATH"] = os.pathsep.join(plugins)
    return env


class GzLaunchWebsocket:
    """Процесс gz-launch с плагином websocket_server только для чтения сцены."""

    def __init__(self, requested_root: str, requested_port: int) -> None:
        self.root = _find_gz_launch_root(requested_root)
        self.plugin_dir = self.root / "lib" / "gz-launch-7" / "plugins"
        self.executable = self.root / "lib" / "gz" / "launch7" / "gz-launch"
        self.version = self._read_version()
        self.port = int(requested_port) if int(requested_port) > 0 else _free_port()
        self.proc: Optional[subprocess.Popen] = None
        self._tmpdir: Optional[Path] = None
        self._ready = False
        self._started_at = 0.0

    def _read_version(self) -> str:
        """Читает версию gz_launch_vendor из package.xml, если она доступна."""
        roots = [
            Path("/opt/ros/jazzy/share/gz_launch_vendor/package.xml"),
        ]
        if len(self.root.parents) > 1:
            roots.insert(
                0,
                self.root.parents[1] / "share" / "gz_launch_vendor" / "package.xml",
            )
        for path in roots:
            if path and path.is_file():
                try:
                    import xml.etree.ElementTree as ET

                    root = ET.parse(path).getroot()
                    version = root.findtext("version")
                    if version:
                        return str(version).strip()
                except Exception:
                    continue
        return "7.1.2"

    def start(self, timeout: float = 10.0) -> None:
        """Запускает gz-launch и ждёт открытия TCP-порта WebSocket."""
        self._tmpdir = Path(tempfile.mkdtemp(prefix="iiwa_gzweb_"))
        config_path = self._tmpdir / "websocket.gzlaunch"
        config_path.write_text(
            "<?xml version='1.0'?>\n"
            "<gz version='1.0'>\n"
            "  <!-- Plugin launched for gzweb read-only scene transport -->\n"
            "  <plugin name=\"gz::launch::WebsocketServer\" "
            "filename=\"gz-launch-websocket-server\">\n"
            "    <publication_hz>30</publication_hz>\n"
            f"    <port>{self.port}</port>\n"
            "    <max_connections>-1</max_connections>\n"
            "  </plugin>\n"
            "</gz>\n",
            encoding="utf-8",
        )
        env = _gz_launch_child_env(self.root)
        env.pop("DISPLAY", None)
        LOGGER.info(
            "Запуск gz-launch %s (порт %s, каталог %s)",
            self.version,
            self.port,
            self.root,
        )
        self.proc = subprocess.Popen(
            [str(self.executable), "-v", "2", str(config_path)],
            env=env,
            stdout=None,
            stderr=None,
        )
        self._started_at = time.monotonic()
        deadline = time.monotonic() + float(timeout)
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                raise RuntimeError(
                    "Процесс gz-launch завершился при запуске плагина websocket_server "
                    f"(код {self.proc.returncode})"
                )
            try:
                with socket.create_connection(("127.0.0.1", self.port), timeout=0.2):
                    self._ready = True
                    return
            except OSError:
                time.sleep(0.15)
        raise RuntimeError(
            f"Плагин websocket_server gz-launch не открыл порт {self.port} за {timeout:.1f} с"
        )

    @property
    def ready(self) -> bool:
        """Признак живого процесса gz-launch с открытым портом."""
        if not self._ready or self.proc is None or self.proc.poll() is not None:
            return False
        try:
            with socket.create_connection(("127.0.0.1", self.port), timeout=0.2):
                return True
        except OSError:
            return False

    def stop(self) -> None:
        """Останавливает группу процессов gz-launch и удаляет временный конфиг."""
        proc = self.proc
        self.proc = None
        self._ready = False
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=4.0)
            except subprocess.TimeoutExpired:
                try:
                    proc.kill()
                except ProcessLookupError:
                    pass
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    pass
        if self._tmpdir is not None:
            shutil.rmtree(self._tmpdir, ignore_errors=True)
            self._tmpdir = None

    def status(self) -> dict:
        """Сведения о плагине для /viewer/health."""
        return {
            "ready": bool(self.ready),
            "root": str(self.root),
            "version": self.version,
            "port": int(self.port),
            "executable": str(self.executable),
            "plugin_dir": str(self.plugin_dir),
        }


@dataclass
class AppState:
    """Состояние приложения визуализации."""

    config: VisualizationConfig
    api: ApiConfig
    bridge: GzwebBridge
    gz_launch: GzLaunchWebsocket
    web_dir: Path
    ui_host: str
    ui_port: int

    def close(self) -> None:
        """Останавливает gz-launch при завершении сервера."""
        self.gz_launch.stop()


def _read_http_response(
    method: str,
    url: str,
    headers: Dict[str, str],
    body: bytes,
    timeout: float,
) -> tuple[int, Dict[str, str], bytes]:
    """Выполняет HTTP-запрос к внутреннему API в рабочем потоке."""
    request = urllib.request.Request(url, data=body if body else None, headers=headers, method=method)
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return (
                int(response.status),
                {key.lower(): value for key, value in response.headers.items()},
                response.read(),
            )
    except urllib.error.HTTPError as exc:
        return (
            int(exc.code),
            {key.lower(): value for key, value in exc.headers.items()},
            exc.read(),
        )


async def _proxy_http(state: AppState, request: Request, path: str) -> Response:
    """Проксирует /api/v1 на сервер iiwa_web этапа 12."""
    query = request.url.query
    url = f"http://{state.api.host}:{state.api.port}/api/v1/{path}"
    if query:
        url = f"{url}?{query}"
    body = await request.body()
    headers: Dict[str, str] = {}
    for name in ("content-type", "accept"):
        value = request.headers.get(name)
        if value:
            headers[name] = value
    try:
        status, response_headers, content = await asyncio.to_thread(
            _read_http_response, request.method, url, headers, body, 60.0
        )
    except Exception as exc:
        payload = {
            "success": False,
            "error": {
                "code": "API_UNAVAILABLE",
                "message": f"API /api/v1 недоступен: {exc}",
            },
        }
        return JSONResponse(status_code=503, content=payload)
    media_type = response_headers.get("content-type", "application/json")
    return Response(content=content, status_code=status, media_type=media_type)


async def _proxy_api_ws(state: AppState, websocket: WebSocket, ws_path: str) -> None:
    """Проксирует WebSocket /api/v1/ws этапа 12 без хранения мутаций."""
    import websockets

    await websocket.accept()
    query_bytes = websocket.scope.get("query_string", b"")
    query = query_bytes.decode("utf-8", errors="replace") if query_bytes else ""
    url = f"ws://{state.api.host}:{state.api.port}/api/v1/ws/{ws_path}"
    if query:
        url = f"{url}?{query}"
    try:
        async with websockets.connect(
            url, max_size=64 * 1024 * 1024, open_timeout=4.0, ping_interval=None
        ) as upstream:
            async def client_to_upstream() -> None:
                while True:
                    event = await websocket.receive()
                    if event.get("type") == "websocket.disconnect":
                        return
                    if event.get("text") is not None:
                        await upstream.send(event["text"])
                    elif event.get("bytes") is not None:
                        await upstream.send(event["bytes"])

            async def upstream_to_client() -> None:
                async for message in upstream:
                    if isinstance(message, (bytes, bytearray)):
                        await websocket.send_bytes(bytes(message))
                    else:
                        await websocket.send_text(str(message))

            tasks = [
                asyncio.create_task(client_to_upstream()),
                asyncio.create_task(upstream_to_client()),
            ]
            done, pending = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in pending:
                task.cancel()
            for task in done:
                try:
                    task.result()
                except Exception:
                    pass
    except Exception as exc:
        LOGGER.info("Прокси WebSocket /api/v1/ws/%s завершён: %s", ws_path, exc)
    finally:
        try:
            await websocket.close(code=1000, reason="Прокси API завершён")
        except Exception:
            pass


def create_app(state: AppState) -> FastAPI:
    """Создаёт FastAPI-приложение клиента и моста Gzweb."""
    app = FastAPI(
        title="Интерактивная сцена iiwa_visualization",
        description=(
            "Локальный клиент Gzweb SceneManager и мост чтения сцены через "
            "WebSocket gz-launch; управление идёт через прокси /api/v1."
        ),
        docs_url=None,
        redoc_url=None,
        openapi_url=None,
    )

    @app.get("/")
    async def index() -> FileResponse:
        """Отдаёт локальную страницу интерактивной сцены."""
        return FileResponse(
            state.web_dir / "index.html",
            media_type="text/html; charset=utf-8",
            headers={"Cache-Control": "no-store"},
        )

    @app.get("/web/{asset_path:path}")
    async def web_asset(asset_path: str) -> Response:
        """Отдаёт локальные скрипты, стили и бандл Gzweb из share пакета."""
        safe = Path(asset_path)
        if safe.is_absolute() or ".." in safe.parts:
            return JSONResponse(
                status_code=404,
                content={"success": False, "error": {"code": "NOT_FOUND", "message": "Ресурс не найден"}},
            )
        target = (state.web_dir / safe).resolve()
        try:
            if not target.is_file() or not target.is_relative_to(state.web_dir.resolve()):
                raise FileNotFoundError(str(target))
        except Exception:
            return JSONResponse(
                status_code=404,
                content={"success": False, "error": {"code": "NOT_FOUND", "message": "Ресурс не найден"}},
            )
        media = "application/octet-stream"
        suffix = target.suffix.lower()
        if suffix == ".js":
            media = "application/javascript; charset=utf-8"
        elif suffix == ".css":
            media = "text/css; charset=utf-8"
        elif suffix == ".html":
            media = "text/html; charset=utf-8"
        elif suffix == ".txt":
            media = "text/plain; charset=utf-8"
        return FileResponse(target, media_type=media, headers={"Cache-Control": "no-store"})

    @app.get("/viewer/config.json")
    async def viewer_config() -> JSONResponse:
        """Отдаёт публичную конфигурацию интерфейса без команд движения."""
        cfg = state.config
        payload = {
            "success": True,
            "motion_commands": cfg.ui.motion_commands,
            "read_only": cfg.gzweb.read_only,
            "websocket_path": "/ws/gzweb",
            "api_base": "",
            "api": {"host": state.api.host, "port": state.api.port},
            "status_poll_ms": cfg.ui.status_poll_ms,
            "trajectory_poll_ms": cfg.ui.trajectory_poll_ms,
            "camera_reconnect_ms": cfg.ui.camera_reconnect_ms,
            "gzweb_library": {
                "name": cfg.gzweb_library.name,
                "version": cfg.gzweb_library.version,
                "gz_launch_version": cfg.gzweb_library.gz_launch_version,
            },
            "allowed_topics": list(cfg.gzweb.allowed_topics),
            "allowed_operations": list(cfg.gzweb.allowed_operations),
            "gui_labels": {
                "title": "Интерактивная сцена Gazebo",
                "connection": "Связь",
                "time": "Время",
                "models": "Модели",
                "objects": "Объекты",
                "cameras": "Камеры",
                "plan_preview": "Предпросмотр плана",
            },
        }
        return JSONResponse(payload)

    @app.get("/viewer/health")
    async def viewer_health() -> JSONResponse:
        """Сообщает состояние сервера, gz-launch и API."""
        gz_status = state.gz_launch.status()
        payload = {
            "ok": True,
            "service": "iiwa_visualization",
            "gz_launch": gz_status,
            "api": {"host": state.api.host, "port": state.api.port},
            "config_path": state.config.source_path,
            "read_only": state.config.gzweb.read_only,
            "motion_commands": state.config.ui.motion_commands,
        }
        return JSONResponse(payload, status_code=200 if gz_status["ready"] else 503)

    @app.websocket("/ws/gzweb")
    async def ws_gzweb(websocket: WebSocket) -> None:
        """Мост чтения сцены Gzweb к WebSocket gz-launch."""
        await state.bridge.handle(websocket)

    @app.websocket("/api/v1/ws/{ws_path:path}")
    async def ws_api_proxy(websocket: WebSocket, ws_path: str) -> None:
        """Прокси потоков телеметрии, камер и статуса из /api/v1/ws."""
        await _proxy_api_ws(state, websocket, ws_path)

    @app.api_route(
        "/api/v1/{path:path}",
        methods=["GET", "POST", "PUT", "DELETE", "PATCH", "OPTIONS"],
    )
    async def api_proxy(request: Request, path: str) -> Response:
        """Проксирует управляющие и читающие вызовы /api/v1 этапа 12."""
        return await _proxy_http(state, request, path)

    return app


def _build_state(
    *,
    host: str,
    port: int,
    config_path: str,
    api_host: str,
    api_port: int,
    gz_launch_root: str,
    gz_launch_port: int,
) -> AppState:
    """Собирает конфигурацию, локальные ресурсы и запускает gz-launch."""
    if not config_path:
        try:
            from ament_index_python.packages import get_package_share_directory

            config_path = str(
                Path(get_package_share_directory("iiwa_config"))
                / "config"
                / "setting.yaml"
            )
        except Exception as exc:
            raise VisualizationConfigError(
                f"Не удалось найти setting.yaml в iiwa_config: {exc}"
            ) from exc
    config = load_visualization_config(config_path)
    resolved_host = host.strip() or config.server.host
    resolved_port = int(port) if int(port) > 0 else config.server.port
    resolved_api_host = api_host.strip() or config.api.host
    resolved_api_port = int(api_port) or config.api.port
    resolved_gz_root = gz_launch_root.strip() or config.gzweb.gz_launch_root
    resolved_gz_port = int(gz_launch_port) if int(gz_launch_port) > 0 else config.gzweb.gz_launch_port

    if not resolved_api_host:
        resolved_api_host = "127.0.0.1"
    if resolved_api_port <= 0 or resolved_api_port > 65535:
        raise VisualizationConfigError(
            f"Некорректный порт API /api/v1: {resolved_api_port}"
        )
    resolver = AssetResolver(config.gzweb.asset_roots)
    gz_launch = GzLaunchWebsocket(resolved_gz_root, resolved_gz_port)
    gz_launch.start()
    bridge = GzwebBridge(
        config.gzweb,
        resolver,
        upstream_port=gz_launch.port,
        upstream_host="127.0.0.1",
    )
    web_dir = _find_web_dir()
    api = ApiConfig(host=resolved_api_host, port=resolved_api_port)
    LOGGER.info(
        "Сервер iiwa_visualization: http://%s:%s, API %s:%s, Gzweb -> gz-launch %s",
        resolved_host,
        resolved_port,
        api.host,
        api.port,
        gz_launch.port,
    )
    return AppState(
        config=config,
        api=api,
        bridge=bridge,
        gz_launch=gz_launch,
        web_dir=web_dir,
        ui_host=resolved_host,
        ui_port=resolved_port,
    )


def main(args: Optional[list[str]] = None) -> int:
    """Точка входа исполняемого файла iiwa_visualization_server."""
    import rclpy
    from rclpy.node import Node

    logging.basicConfig(level=logging.INFO, format="[%(name)s] %(message)s")
    rclpy.init(args=args)
    node = Node("iiwa_visualization")
    node.declare_parameter("host", "")
    node.declare_parameter("port", 0)
    node.declare_parameter("config_path", "")
    node.declare_parameter("api_host", "")
    node.declare_parameter("api_port", 0)
    node.declare_parameter("gz_launch_root", "")
    node.declare_parameter("gz_launch_port", 0)
    state: Optional[AppState] = None
    try:
        state = _build_state(
            host=str(node.get_parameter("host").value or ""),
            port=int(node.get_parameter("port").value or 0),
            config_path=str(node.get_parameter("config_path").value or ""),
            api_host=str(node.get_parameter("api_host").value or ""),
            api_port=int(node.get_parameter("api_port").value or 0),
            gz_launch_root=str(node.get_parameter("gz_launch_root").value or ""),
            gz_launch_port=int(node.get_parameter("gz_launch_port").value or 0),
        )
        app = create_app(state)
        uvicorn.run(
            app,
            host=state.ui_host,
            port=state.ui_port,
            log_level="warning",
            ws_ping_interval=20.0,
            ws_ping_timeout=20.0,
        )
        return 0
    except Exception as exc:
        LOGGER.error("Ошибка запуска iiwa_visualization: %s", exc)
        print(f"Ошибка iiwa_visualization: {exc}", file=sys.stderr)
        return 1
    finally:
        if state is not None:
            state.close()
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    raise SystemExit(main())
