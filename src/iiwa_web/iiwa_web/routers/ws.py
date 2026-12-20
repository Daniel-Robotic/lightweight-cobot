"""WebSocket /api/v1/ws: телеметрия, потоки камер и Servo.

Каждый клиент получает собственную ограниченную очередь глубиной 1:
устаревшие кадры вытесняются свежими, медленный клиент не блокирует
остальных и отключается по таймауту отправки. Потеря соединения Servo
направляет останов в Motion Manager; ROS-владелец останавливает движение
и по собственному таймауту свежести команд даже при отказе HTTP.
"""

from __future__ import annotations

import asyncio
import json
import time
from typing import Any, Optional

from fastapi import APIRouter, WebSocket, WebSocketDisconnect
from pydantic import ValidationError
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2

from iiwa_msgs.msg import MotionStatus, ServoCommand, SimulationStatus

from ..api_common import (
    control_motion,
    motion_status,
    motion_status_dict,
    simulation_status_dict,
    stamp_seconds,
    status_for_ros_code,
)
from ..camera_codec import frame_dict_for_stream
from ..errors import ApiError, _russian_validation_message
from ..models import (
    ServoJointsRequest,
    ServoPoseRequest,
    ServoTwistRequest,
)
from ..ros_node import get_bridge
from ..servo_control import (
    build_joints_command,
    build_pose_command,
    build_twist_command,
    publish_servo_command,
    start_servo,
)

router = APIRouter(prefix="/api/v1/ws", tags=["websocket"])

_CAMERA_STREAMS = {
    "rgb": (Image, "rgb"),
    "depth": (Image, "depth"),
    "points": (PointCloud2, "points"),
    "info": (CameraInfo, "camera_info"),
}


def _safe_close_reason(text: str, limit: int = 120) -> str:
    """Обрезает причину закрытия до допустимой длины WebSocket в байтах."""
    raw = str(text or "Соединение закрыто").encode("utf-8")
    if len(raw) <= limit:
        return str(text or "Соединение закрыто")
    cut = raw[:limit]
    while cut:
        try:
            return cut.decode("utf-8")
        except UnicodeDecodeError:
            cut = cut[:-1]
    return "Соединение закрыто"


def _enqueue_latest(queue: asyncio.Queue, item: Any, state: dict) -> None:
    """Кладёт самый свежий элемент в очередь глубины 1, отбрасывая старый."""
    if queue.full():
        try:
            queue.get_nowait()
            state["dropped"] = int(state.get("dropped", 0)) + 1
        except asyncio.QueueEmpty:
            pass
    try:
        queue.put_nowait(item)
    except asyncio.QueueFull:
        state["dropped"] = int(state.get("dropped", 0)) + 1


async def _send_payload(ws: WebSocket, payload: dict, timeout: float = 2.0) -> None:
    """Отправляет JSON-кадр с таймаутом; медленный клиент получает таймаут."""
    await asyncio.wait_for(ws.send_json(payload), timeout=timeout)


async def _send_error_and_close(
    ws: WebSocket, code: str, message: str, *, close_code: int = 1008
) -> None:
    """Отправляет явную ошибку клиенту и закрывает соединение с русской причиной."""
    error = {
        "type": "error",
        "code": str(code),
        "message": str(message),
    }
    try:
        await asyncio.wait_for(ws.send_json(error), timeout=0.8)
    except Exception:
        pass
    try:
        await asyncio.wait_for(
            ws.close(code=close_code, reason=_safe_close_reason(message)),
            timeout=0.8,
        )
    except Exception:
        pass


def _telemetry_frame(dropped: int) -> Optional[dict[str, Any]]:
    """Собирает кадр телеметрии; до первых /joint_states кадр не отправляется."""
    bridge = get_bridge()
    joint_msg = bridge.get_latest("/joint_states")
    motion_msg = bridge.get_latest("/motion/state")
    simulation_msg = bridge.get_latest("/simulation/state")
    if not isinstance(joint_msg, JointState):
        return None
    names = [str(v) for v in joint_msg.name]
    positions = [float(v) for v in joint_msg.position]
    if not names or len(positions) < 7:
        return None
    header = joint_msg.header
    stamp = stamp_seconds(header.stamp)
    frame_id = str(header.frame_id or "base_link")
    velocities = [float(v) for v in joint_msg.velocity]
    efforts = [float(v) for v in joint_msg.effort]
    motion_data = (
        motion_status_dict(motion_msg)
        if isinstance(motion_msg, MotionStatus)
        else {}
    )
    simulation_data = (
        simulation_status_dict(simulation_msg)
        if isinstance(simulation_msg, SimulationStatus)
        else {}
    )
    return {
        "type": "telemetry",
        "stamp": stamp,
        "frame_id": frame_id,
        "joint_names": names,
        "positions": positions,
        "velocities": velocities,
        "efforts": efforts,
        "units": {"position": "рад", "velocity": "рад/с", "effort": "Н·м"},
        "motion": motion_data,
        "simulation": simulation_data,
        "server_time": bridge.now_seconds(),
        "queue_dropped": int(dropped),
    }


@router.websocket("/telemetry")
async def ws_telemetry(ws: WebSocket):
    """Поток телеметрии с ограниченной очередью и отбрасыванием старых кадров."""
    await ws.accept()
    bridge = get_bridge()
    loop = asyncio.get_running_loop()
    queue: asyncio.Queue = asyncio.Queue(maxsize=1)
    state = {"dropped": 0}
    removers: list = []

    def _enqueue(_msg=None) -> None:
        loop.call_soon_threadsafe(_enqueue_latest, queue, "tick", state)

    try:
        removers.append(
            bridge.add_topic_callback(
                "/joint_states", JointState, _enqueue, latched=False
            )
        )
        removers.append(
            bridge.add_topic_callback(
                "/motion/state", MotionStatus, _enqueue, latched=True
            )
        )
        removers.append(
            bridge.add_topic_callback(
                "/simulation/state",
                SimulationStatus,
                _enqueue,
                latched=True,
            )
        )
        bridge.subscribe("/joint_states", JointState)
        bridge.subscribe("/motion/state", MotionStatus, latched=True)
        bridge.subscribe("/simulation/state", SimulationStatus, latched=True)
        # Отправляем актуальный снимок сразу после подключения.
        _enqueue_latest(queue, "tick", state)
        while True:
            try:
                await asyncio.wait_for(queue.get(), timeout=1.0)
            except asyncio.TimeoutError:
                continue
            frame = _telemetry_frame(int(state.get("dropped", 0)))
            if frame is None:
                continue
            try:
                await _send_payload(ws, frame, timeout=2.0)
            except asyncio.TimeoutError:
                await _send_error_and_close(
                    ws,
                    "SLOW_CLIENT",
                    "Медленный клиент телеметрии отключён: истёк таймаут отправки кадра",
                    close_code=1013,
                )
                break
            except Exception:
                break
    except WebSocketDisconnect:
        pass
    except Exception:
        pass
    finally:
        for remove in removers:
            try:
                remove()
            except Exception:
                pass


@router.websocket("/cameras/{camera_id}/{stream}")
async def ws_camera_stream(ws: WebSocket, camera_id: str, stream: str):
    """Поток кадров камеры; при выключенной камере закрывается с русской причиной."""
    await ws.accept()
    if stream not in _CAMERA_STREAMS:
        await _send_error_and_close(
            ws,
            "INVALID_STREAM",
            f"Неизвестный поток камеры '{stream}': допустимы rgb, depth, points, info",
        )
        return
    try:
        from .cameras import _ensure_stream_available

        await asyncio.to_thread(_ensure_stream_available, str(camera_id), stream)
    except ApiError as exc:
        await _send_error_and_close(ws, exc.code, exc.message)
        return
    except Exception as exc:
        await _send_error_and_close(
            ws,
            "CAMERA_UNAVAILABLE",
            f"Камера '{camera_id}' недоступна: {exc}",
        )
        return

    bridge = get_bridge()
    loop = asyncio.get_running_loop()
    queue: asyncio.Queue = asyncio.Queue(maxsize=1)
    state = {"dropped": 0}
    msg_type, suffix = _CAMERA_STREAMS[stream]
    topic = f"/cameras/{camera_id}/{suffix}"

    def _on_message(message) -> None:
        loop.call_soon_threadsafe(_enqueue_latest, queue, message, state)

    async def watch_disconnect():
        while (await ws.receive())["type"] != "websocket.disconnect":
            pass

    remove = bridge.add_topic_callback(topic, msg_type, _on_message, latched=False)
    disconnect = asyncio.create_task(watch_disconnect())
    pending = asyncio.create_task(queue.get())
    try:
        while True:
            try:
                done, _ = await asyncio.wait((disconnect, pending), timeout=1.0,
                                             return_when=asyncio.FIRST_COMPLETED)
                if disconnect in done:
                    break
                if not done:
                    raise asyncio.TimeoutError
                message = pending.result()
            except asyncio.TimeoutError:
                # Проверяем, не выключена ли камера или поток во время ожидания.
                try:
                    from .cameras import _ensure_stream_available

                    await asyncio.to_thread(
                        _ensure_stream_available, str(camera_id), stream
                    )
                except ApiError as exc:
                    await _send_error_and_close(ws, exc.code, exc.message)
                    break
                except Exception:
                    pass
                continue
            try:
                frame = await asyncio.to_thread(
                    frame_dict_for_stream, stream, message, str(camera_id)
                )
            except Exception as exc:
                await _send_error_and_close(
                    ws,
                    "CAMERA_FRAME_ERROR",
                    f"Не удалось закодировать кадр '{stream}' камеры '{camera_id}': {exc}",
                )
                break
            frame["queue_dropped"] = int(state.get("dropped", 0))
            try:
                await _send_payload(ws, frame, timeout=2.0)
                pending = asyncio.create_task(queue.get())
            except asyncio.TimeoutError:
                await _send_error_and_close(
                    ws,
                    "SLOW_CLIENT",
                    "Медленный клиент потока камеры отключён: истёк таймаут отправки кадра",
                    close_code=1013,
                )
                break
            except Exception:
                break
    except WebSocketDisconnect:
        pass
    except Exception:
        pass
    finally:
        remove()
        disconnect.cancel()
        pending.cancel()
        await asyncio.gather(disconnect, pending, return_exceptions=True)


async def _servo_disconnect_stop() -> None:
    """Направляет останов после потери связи, не снимая защёлку LOCKED."""
    try:
        status = await asyncio.to_thread(lambda: motion_status().status)
    except Exception:
        return
    if bool(status.locked) or str(status.state) == "LOCKED":
        return
    if str(status.state) in ("SERVO", "PLANNING", "EXECUTING"):
        try:
            await asyncio.to_thread(
                control_motion,
                "stop",
                "Потеря соединения WebSocket Servo: контролируемый останов Motion Manager",
            )
        except Exception:
            # ROS-владелец остановит движение по таймауту свежести команд.
            pass


@router.websocket("/servo")
async def ws_servo(ws: WebSocket):
    """Поток команд Servo с проверкой sequence/ttl и остановом при потере связи."""
    await ws.accept()
    query = ws.query_params
    requested_stream = str(query.get("stream_id", "") or "").strip()
    try:
        timeout_value = float(query.get("timeout", "1.2") or "1.2")
    except ValueError:
        timeout_value = 1.2
    if timeout_value <= 0.0 or timeout_value > 2.0:
        await _send_error_and_close(
            ws,
            "VALIDATION_ERROR",
            "Таймаут сессии Servo должен быть в диапазоне (0, 2] с",
        )
        return
    try:
        response = await asyncio.to_thread(
            start_servo, requested_stream, timeout_value, "web:ws:servo"
        )
    except ApiError as exc:
        await _send_error_and_close(ws, exc.code, exc.message)
        return
    except Exception as exc:
        await _send_error_and_close(
            ws,
            "SERVO_UNAVAILABLE",
            f"Не удалось запустить сессию Servo: {exc}",
        )
        return

    status = response.status
    stream_id = str(status.servo_stream_id)
    last_sequence = int(status.servo_sequence)
    deadline = time.monotonic() + timeout_value
    timeout_reported = False
    try:
        await _send_payload(
            ws,
            {
                "type": "ready",
                "stream_id": stream_id,
                "timeout": timeout_value,
                "state": str(status.state),
                "sequence": last_sequence,
            },
            timeout=2.0,
        )
        while True:
            try:
                raw = await asyncio.wait_for(ws.receive_text(), timeout=0.15)
            except asyncio.TimeoutError:
                if time.monotonic() > deadline and not timeout_reported:
                    timeout_reported = True
                    await _send_error_and_close(
                        ws,
                        "SERVO_TIMEOUT",
                        "Потеря свежих команд Servo: истёк срок действия ttl, Motion Manager выполняет контролируемый останов",
                    )
                    break
                continue
            try:
                payload = json.loads(raw)
            except Exception:
                await _send_payload(
                    ws,
                    {
                        "type": "error",
                        "code": "INVALID_JSON",
                        "message": "Команда Servo должна быть корректным JSON-объектом",
                    },
                )
                continue
            if not isinstance(payload, dict):
                await _send_payload(
                    ws,
                    {
                        "type": "error",
                        "code": "INVALID_COMMAND",
                        "message": "Команда Servo должна быть JSON-объектом",
                    },
                )
                continue
            command_type = str(payload.get("type", "") or "").strip().lower()
            if command_type == "ping":
                await _send_payload(ws, {"type": "pong", "time": time.monotonic()})
                continue
            if command_type == "stop":
                await asyncio.to_thread(
                    control_motion,
                    "stop",
                    str(payload.get("reason") or "Останов Servo из WebSocket"),
                )
                await _send_payload(
                    ws,
                    {
                        "type": "stopped",
                        "stream_id": stream_id,
                        "message": "Останов Servo направлен в Motion Manager",
                    },
                )
                break
            if command_type not in ("joints", "twist", "pose"):
                await _send_payload(
                    ws,
                    {
                        "type": "error",
                        "code": "INVALID_COMMAND",
                        "message": "Неизвестный тип команды Servo: допустимы joints, twist, pose",
                    },
                )
                continue
            data = dict(payload)
            data.pop("type", None)
            data.setdefault("stream_id", stream_id)
            if "ttl" not in data:
                data["ttl"] = timeout_value
            try:
                if command_type == "joints":
                    model = ServoJointsRequest.model_validate(data)
                elif command_type == "twist":
                    model = ServoTwistRequest.model_validate(data)
                else:
                    model = ServoPoseRequest.model_validate(data)
            except ValidationError as exc:
                messages = [_russian_validation_message(item) for item in exc.errors()]
                await _send_payload(
                    ws,
                    {
                        "type": "error",
                        "code": "VALIDATION_ERROR",
                        "message": "; ".join(messages) or "Некорректная команда Servo",
                    },
                )
                continue
            if str(model.stream_id) != stream_id:
                await _send_payload(
                    ws,
                    {
                        "type": "error",
                        "code": "SERVO_STREAM_MISMATCH",
                        "message": (
                            f"Поток '{model.stream_id}' не владеет сессией; "
                            f"активен поток '{stream_id}'"
                        ),
                    },
                )
                continue
            if int(model.sequence) <= last_sequence:
                await _send_payload(
                    ws,
                    {
                        "type": "error",
                        "code": "SERVO_STALE_SEQUENCE",
                        "message": (
                            "Устаревшая или повторная команда Servo отклонена: "
                            f"sequence {int(model.sequence)} <= последней {last_sequence}"
                        ),
                    },
                )
                continue
            now = time.monotonic()
            if now > deadline:
                await _send_error_and_close(
                    ws,
                    "SERVO_TIMEOUT",
                    "Команда Servo устарела: срок действия предыдущей команды истёк",
                )
                break
            try:
                current = await asyncio.to_thread(lambda: motion_status().status)
            except ApiError as exc:
                await _send_error_and_close(ws, exc.code, exc.message)
                break
            if bool(current.locked) or str(current.state) == "LOCKED":
                await _send_error_and_close(
                    ws,
                    "MOTION_LOCKED",
                    "Команда Servo отклонена: движение заблокировано Motion Manager",
                )
                break
            if str(current.state) != "SERVO" or not bool(current.servo_active):
                await _send_error_and_close(
                    ws,
                    "SERVO_NOT_ACTIVE",
                    "Сессия Servo остановлена: требуется новое подключение",
                )
                break
            if str(current.servo_stream_id) != str(model.stream_id):
                await _send_error_and_close(
                    ws,
                    "SERVO_STREAM_MISMATCH",
                    "Поток больше не владеет движением Servo",
                )
                break
            if command_type == "joints":
                message = build_joints_command(
                    stream_id=model.stream_id,
                    sequence=model.sequence,
                    ttl=model.ttl,
                    joint_names=model.joint_names,
                    velocities=model.velocities,
                    displacements=model.displacements,
                    duration=model.duration,
                )
            elif command_type == "twist":
                message = build_twist_command(
                    stream_id=model.stream_id,
                    sequence=model.sequence,
                    ttl=model.ttl,
                    linear=model.linear.model_dump(),
                    angular=model.angular.model_dump(),
                    frame_id=model.frame_id,
                )
            else:
                message = build_pose_command(
                    stream_id=model.stream_id,
                    sequence=model.sequence,
                    ttl=model.ttl,
                    target=model.target,
                    frame_id=model.frame_id,
                )
            await asyncio.to_thread(publish_servo_command, message)
            last_sequence = int(model.sequence)
            deadline = time.monotonic() + float(model.ttl)
            timeout_reported = False
            await _send_payload(
                ws,
                {
                    "type": "ack",
                    "stream_id": stream_id,
                    "sequence": last_sequence,
                    "state": "SERVO",
                    "time": time.monotonic(),
                },
            )
    except WebSocketDisconnect:
        pass
    except asyncio.TimeoutError:
        await _send_error_and_close(
            ws,
            "SLOW_CLIENT",
            "Медленный клиент Servo отключён: истёк таймаут отправки ответа",
            close_code=1013,
        )
    except Exception:
        pass
    finally:
        await _servo_disconnect_stop()
