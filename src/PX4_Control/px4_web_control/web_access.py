"""Allow direct local/LAN URLs while retaining Host and WebSocket origin checks."""
import ipaddress

from aiohttp import web


@web.middleware
async def direct_host_access(request, handler):
    # Validate against the interface which accepted this connection, not an
    # arbitrary DNS name or an address supplied by the client/proxy headers.
    sockname = request.transport.get_extra_info("sockname") if request.transport else None
    if not sockname:
        raise web.HTTPForbidden(text="Direct connection required")
    address, port = sockname[:2]
    ip = ipaddress.ip_address(address)
    literal = f"[{ip}]" if ip.version == 6 else str(ip)
    hosts = {f"{literal}:{port}"}
    if port == 80:
        hosts.add(literal)
    if ip.is_loopback:
        hosts.add(f"localhost:{port}")
        if port == 80:
            hosts.add("localhost")
    if request.host not in hosts:
        raise web.HTTPForbidden(text="Use this computer's IP address or localhost")
    if request.path == "/ws" and request.headers.get("Origin") != f"{request.scheme}://{request.host}":
        raise web.HTTPForbidden(text="Same-origin WebSocket required")
    response = await handler(request)
    if not isinstance(response, web.WebSocketResponse):
        response.headers["Cache-Control"] = "no-store"
        response.headers["Content-Security-Policy"] = "default-src 'self'; connect-src 'self'; style-src 'self'; frame-ancestors 'none'"
        response.headers["X-Content-Type-Options"] = "nosniff"
    return response
