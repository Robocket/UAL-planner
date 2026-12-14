import sys
import unittest
from pathlib import Path

from aiohttp import ClientSession, WSServerHandshakeError, web
from aiohttp.test_utils import TestServer

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'PX4_Control'))
from px4_web_control.web_access import direct_host_access


class WebAccessTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        async def index(_request):
            return web.Response(text="ready")

        async def websocket(request):
            ws = web.WebSocketResponse()
            await ws.prepare(request)
            await ws.send_json({"connected": True})
            await ws.close()
            return ws

        app = web.Application(middlewares=[direct_host_access])
        app.router.add_get("/", index)
        app.router.add_get("/ws", websocket)
        self.server = TestServer(app)
        await self.server.start_server()
        self.client = ClientSession()
        self.url = str(self.server.make_url("/")).rstrip("/")

    async def asyncTearDown(self):
        await self.client.close()
        await self.server.close()

    async def test_direct_address_serves_page_and_websocket(self):
        async with self.client.get(self.url) as response:
            self.assertEqual(response.status, 200)
            self.assertIn("frame-ancestors 'none'", response.headers["Content-Security-Policy"])
        async with self.client.ws_connect(self.url + "/ws", origin=self.url) as ws:
            self.assertTrue((await ws.receive_json())["connected"])

    async def test_localhost_alias_remains_available(self):
        host = f"localhost:{self.server.port}"
        async with self.client.get(self.url, headers={"Host": host}) as response:
            self.assertEqual(response.status, 200)
        async with self.client.ws_connect(self.url + "/ws", headers={"Host": host}, origin="http://" + host) as ws:
            self.assertTrue((await ws.receive_json())["connected"])

    async def test_unrelated_host_and_spoofed_forwarded_host_are_rejected(self):
        for headers in ({"Host": "untrusted.invalid"},
                        {"Host": "untrusted.invalid", "X-Forwarded-Host": f"127.0.0.1:{self.server.port}"},
                        {"Host": f"192.168.1.139:{self.server.port}"}):
            async with self.client.get(self.url, headers=headers) as response:
                self.assertEqual(response.status, 403)

    async def test_missing_and_cross_origin_websockets_are_rejected(self):
        for origin in (None, "http://untrusted.invalid", f"http://localhost:{self.server.port}", "null"):
            with self.assertRaises(WSServerHandshakeError) as error:
                await self.client.ws_connect(self.url + "/ws", origin=origin)
            self.assertEqual(error.exception.status, 403)
