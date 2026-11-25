# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Physica backend: REST + WebSocket API for the Control Center dashboard.

    PHYSICA_BRIDGE=ros  uvicorn physica_backend.app:app --host 127.0.0.1 --port 8000
    PHYSICA_BRIDGE=fake uvicorn physica_backend.app:app           # no ROS (development)

Serves the built dashboard (dashboard/dist) at / when present.
SECURITY: no authentication. Bind to localhost (default). Anyone who can reach the port can
drive the robot.
"""

import asyncio
import os
import time
from contextlib import asynccontextmanager
from typing import Optional

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles

from physica_backend.bridge_base import MODE_NAMES, SAFETY_NAMES, BridgeBase
from physica_backend.models import (EstopRequest, FollowRequest, GoalRequest, MissionRequest, ModeRequest,
                                    ResetRequest, VelocityCommand)

DIST = os.environ.get('PHYSICA_DASHBOARD_DIST',
                      os.path.join(os.path.dirname(__file__), '..', '..', 'dashboard', 'dist'))
PUSH_HZ = float(os.environ.get('PHYSICA_PUSH_HZ', '10'))


def make_bridge() -> BridgeBase:
    kind = os.environ.get('PHYSICA_BRIDGE', 'ros')
    if kind == 'fake':
        from physica_backend.fake_bridge import FakeBridge
        return FakeBridge()
    from physica_backend.ros_bridge import RosBridge
    # Wall time by default: tracking Gazebo's 250 Hz /clock costs rclpy ~1 core (measured).
    return RosBridge(use_sim_time=os.environ.get('PHYSICA_USE_SIM_TIME', 'false') == 'true')


def create_app(bridge: Optional[BridgeBase] = None) -> FastAPI:

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        b = bridge or make_bridge()
        app.state.bridge = b
        b.attach_loop(asyncio.get_running_loop())
        b.start()
        app.state.started = time.time()
        yield
        b.stop()

    app = FastAPI(title='Physica Control Center API', version='0.1.0', lifespan=lifespan)

    def br(request_app=None) -> BridgeBase:
        return app.state.bridge

    def result(ok_msg):
        ok, msg = ok_msg
        if not ok:
            raise HTTPException(status_code=409, detail=msg)
        return {'ok': True, 'message': msg}

    @app.get('/api/health')
    def health():
        s = br().snapshot()
        return {'ok': True, 'bridge': br().kind, 'robot_connected': s['connected'],
                'last_update_age_s': (time.time() - s['last_update']) if s['last_update'] else None,
                'uptime_s': time.time() - app.state.started}

    @app.get('/api/state')
    def state():
        s = br().snapshot()
        s['mode_names'], s['safety_names'] = MODE_NAMES, SAFETY_NAMES
        return s

    @app.get('/api/map')
    def get_map():
        b = br()
        if b.map is None:
            raise HTTPException(status_code=404, detail='no map received yet')
        return dict(b.map, version=b.map_version)

    @app.get('/api/logs')
    def logs(limit: int = Query(200, ge=1, le=1000), level: Optional[str] = None):
        return br().get_logs(limit, level)

    @app.get('/api/metrics/history')
    def metrics_history():
        return br().get_metric_history()

    @app.get('/api/camera.jpg')
    def camera():
        b = br()
        if hasattr(b, 'camera_requested_until'):
            b.camera_requested_until = time.time() + 3.0
        if not b.camera_jpeg:
            return Response(status_code=204)
        return Response(b.camera_jpeg, media_type='image/jpeg', headers={'Cache-Control': 'no-store'})

    @app.post('/api/mode')
    def set_mode(req: ModeRequest):
        return result(br().set_mode(req.mode))

    @app.post('/api/cmd')
    def cmd(req: VelocityCommand):
        return result(br().velocity(req.linear, req.angular))

    @app.post('/api/estop')
    def estop(req: EstopRequest):
        return result(br().estop(req.reason))

    @app.post('/api/reset')
    def reset(req: ResetRequest):
        if req.confirmation != 'RESET':
            raise HTTPException(status_code=400, detail='confirmation must be exactly "RESET"')
        return result(br().reset(req.confirmation))

    @app.post('/api/navigate')
    def navigate(req: GoalRequest):
        return result(br().navigate(req.x, req.y, req.tolerance))

    @app.post('/api/mission')
    def mission(req: MissionRequest):
        return result(br().mission([(w.x, w.y) for w in req.waypoints], req.loop))

    @app.post('/api/cancel')
    def cancel():
        return result(br().cancel())

    @app.post('/api/follow')
    def follow(req: FollowRequest):
        return result(br().follow(req.target.strip().lower()))

    @app.websocket('/ws')
    async def ws(socket: WebSocket):
        await socket.accept()
        b = br()
        q = b.subscribe()
        try:
            await socket.send_json({'type': 'hello', 'data': {'bridge': b.kind}})
            period = 1.0 / PUSH_HZ
            while True:
                deadline = asyncio.get_running_loop().time() + period
                events = []
                while True:
                    timeout = deadline - asyncio.get_running_loop().time()
                    if timeout <= 0:
                        break
                    try:
                        events.append(await asyncio.wait_for(q.get(), timeout))
                    except asyncio.TimeoutError:
                        break
                await socket.send_json({'type': 'state', 'data': b.snapshot(), 'events': events})
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            b.unsubscribe(q)

    if os.path.isdir(DIST):
        app.mount('/assets', StaticFiles(directory=os.path.join(DIST, 'assets')), name='assets')

        @app.get('/{path:path}', include_in_schema=False)
        def spa(path: str):
            f = os.path.join(DIST, path)
            if path and os.path.isfile(f) and os.path.realpath(f).startswith(os.path.realpath(DIST)):
                return FileResponse(f)
            return FileResponse(os.path.join(DIST, 'index.html'))
    else:
        @app.get('/', include_in_schema=False)
        def root():
            return JSONResponse({'message': 'dashboard not built: cd dashboard && npm ci && npm run build',
                                 'api_docs': '/docs'})
    return app


app = create_app()
