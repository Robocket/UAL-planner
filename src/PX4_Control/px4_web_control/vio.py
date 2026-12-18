"""A single on-demand SSH channel to the NX loopback monitor. No command path."""
import asyncio
import csv
import json
import math
import os
import time
from pathlib import Path
from aiohttp import web


class Viewer:
    def __init__(self):
        self.lock = asyncio.Lock()
        self.process = None
        self.retry = 0
        self.host = os.getenv('UAL_VIO_SSH','orin-nx')

    async def close(self):
        process, self.process = self.process, None
        if process:
            if process.returncode is None:
                try:
                    process.kill()
                except ProcessLookupError:
                    pass
            await process.wait()

    async def fetch(self, preview):
        if self.process is None or self.process.returncode is not None:
            self.process = await asyncio.create_subprocess_exec(
                'ssh','-S','none','-oBatchMode=yes','-oClearAllForwardings=yes',
                '-oConnectTimeout=3','-W','127.0.0.1:18765','--',self.host,
                stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.DEVNULL,limit=256*1024)
        self.process.stdin.write(b'P' if preview else b'S')
        await self.process.stdin.drain()
        packet = json.loads(await self.process.stdout.readline())
        if not isinstance(packet,dict) or not isinstance(packet.get('path'),list):
            raise ValueError('Invalid VIO snapshot')
        return packet

    async def status(self, request):
        if request.headers.get('X-UAL-View') != 'vio':
            raise web.HTTPForbidden()
        async with self.lock:
            if self.host and time.monotonic() >= self.retry:
                try:
                    result = await asyncio.wait_for(self.fetch(request.query.get('preview')=='1'),3)
                    return web.json_response(result)
                except (ValueError, OSError, asyncio.TimeoutError):
                    self.retry = time.monotonic()+2
                    await self.close()
        return web.json_response({'status':'offline','path':[]})


async def history(request):
    """Explicitly selected, local trajectory only. Never substitute it for live data."""
    file = os.getenv('UAL_VIO_HISTORY')
    if not file:
        raise web.HTTPNotFound()
    path = Path(file)
    points = []
    try:
        with path.open() as f:
            for row in csv.reader(f):
                xyz = list(map(float,row[1:4]))
                if len(xyz)==3 and all(map(math.isfinite,xyz)):
                    points.append(xyz)
    except (OSError, ValueError):
        raise web.HTTPNotFound()
    if not points:
        raise web.HTTPNotFound()
    return web.json_response(dict(status='history',session=path.parent.name,
                                  path=points[::max(1,len(points)//1500)]+[points[-1]]))
