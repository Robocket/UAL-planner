import asyncio
import contextlib
import json
import os
import uuid
from pathlib import Path

import rclpy
from aiohttp import web, WSMsgType

from .vio import Viewer, history
from .remote import RemoteControl
from .web_access import direct_host_access


STATIC = Path(__file__).parent / "static"


def make_app(bridge, port):
    clients = {}
    viewer = Viewer()
    control = bridge

    app = web.Application(middlewares=[direct_host_access])

    async def index(request):
        return web.FileResponse(STATIC / "index.html")

    async def status(request):
        return web.json_response({**control.state(), "topics": bridge.topics,
                                  "domain": os.environ.get("ROS_DOMAIN_ID", "83")})

    async def websocket(request):
        ws = web.WebSocketResponse(max_msg_size=4096, heartbeat=5)
        await ws.prepare(request)
        client = uuid.uuid4().hex
        clients[client] = ws
        try:
            async for message in ws:
                if message.type != WSMsgType.TEXT:
                    continue
                request_id = None
                try:
                    data = json.loads(message.data)
                    if not isinstance(data, dict):
                        raise ValueError("指令必须为 JSON 对象")
                    request_id = data.get("id")
                    if data.get("type") == "claim":
                        await control.request(client, data)
                    elif data.get("type") == "heartbeat":
                        control.heartbeat(client, data)
                        continue
                    elif data.get("type") == "command":
                        await control.request(client, data)
                    else:
                        raise ValueError("未知请求")
                    await ws.send_json({"type": "result", "id": request_id, "ok": True})
                except (ValueError, TypeError) as error:
                    await ws.send_json({"type": "result", "id": request_id, "ok": False, "error": str(error)})
        finally:
            clients.pop(client, None)
            control.disconnect(client)
        return ws

    async def lifecycle(application):
        async def spin():
            while True:
                rclpy.spin_once(bridge, timeout_sec=0)
                await asyncio.sleep(0.002)

        async def broadcast():
            while True:
                state = {**control.state(), "topics": bridge.topics,
                         "domain": os.environ.get("ROS_DOMAIN_ID", "83")}
                for client, ws in list(clients.items()):
                    try:
                        await asyncio.wait_for(ws.send_json({"type": "state", "state": state,
                                                            "owner": state.get("owner") == client}), 0.1)
                    except (ConnectionError, asyncio.TimeoutError, RuntimeError):
                        control.disconnect(client)
                        clients.pop(client, None)
                await asyncio.sleep(0.1)

        tasks = [asyncio.create_task(spin()), asyncio.create_task(broadcast())]
        yield
        await viewer.close()
        for ws in list(clients.values()):
            await ws.close()
        for task in tasks:
            task.cancel()
        for task in tasks:
            with contextlib.suppress(asyncio.CancelledError):
                await task

    app.cleanup_ctx.append(lifecycle)
    app.router.add_get("/", index)
    app.router.add_get("/api/status", status)
    app.router.add_get("/api/vio", viewer.status)
    app.router.add_get("/api/vio/history", history)
    app.router.add_get("/ws", websocket)
    app.router.add_static("/static/", STATIC)
    return app


def main():
    os.environ["ROS_DOMAIN_ID"] = os.environ.get("UAL_CONTROL_DOMAIN_ID", "84")
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = os.environ.get("UAL_CONTROL_DISCOVERY_RANGE", "SUBNET")
    port = int(os.environ.get("UAL_WEB_PORT", "8765"))
    host = os.environ.get("UAL_WEB_HOST", "0.0.0.0")
    rclpy.init(args=[])
    bridge = RemoteControl()
    try:
        web.run_app(make_app(bridge, port), host=host, port=port, shutdown_timeout=2)
    finally:
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
