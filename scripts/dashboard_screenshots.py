#!/usr/bin/env python3
# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Capture dashboard screenshots through the Chrome DevTools Protocol, waiting in real time
for live WebSocket data (Chrome's --screenshot flag captures before data arrives).

    google-chrome --headless=new --remote-debugging-port=9222 --user-data-dir=/tmp/x about:blank &
    python3 scripts/dashboard_screenshots.py --url http://127.0.0.1:8000 --out docs/images
Requires the `websockets` package (installed with uvicorn[standard]).
"""

import argparse
import asyncio
import base64
import json
import os
import urllib.request

import websockets


async def capture(ws_url, url, pages, out, wait_s, width, height, prefix='dashboard'):
    async with websockets.connect(ws_url, max_size=50_000_000) as ws:
        msg_id = 0

        async def call(method, **params):
            nonlocal msg_id
            msg_id += 1
            await ws.send(json.dumps({'id': msg_id, 'method': method, 'params': params}))
            while True:
                r = json.loads(await ws.recv())
                if r.get('id') == msg_id:
                    return r.get('result', {})

        await call('Emulation.setDeviceMetricsOverride', width=width, height=height, deviceScaleFactor=1, mobile=False)
        os.makedirs(out, exist_ok=True)
        for page in pages:
            await call('Page.navigate', url=f'{url}/#{page}')
            await call('Runtime.evaluate', expression='location.reload()')  # hash change alone keeps state
            await asyncio.sleep(wait_s)
            shot = await call('Page.captureScreenshot', format='png')
            path = os.path.join(out, f'{prefix}_{page}.png')
            with open(path, 'wb') as f:
                f.write(base64.b64decode(shot['data']))
            print('wrote', path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--url', default='http://127.0.0.1:8000')
    ap.add_argument('--devtools', default='http://127.0.0.1:9222')
    ap.add_argument('--pages', default='overview,control,env,perf,logs,arch')
    ap.add_argument('--out', default='docs/images')
    ap.add_argument('--wait', type=float, default=4.0)
    ap.add_argument('--prefix', default='dashboard')
    a = ap.parse_args()
    targets = json.load(urllib.request.urlopen(f'{a.devtools}/json'))
    ws_url = next(t['webSocketDebuggerUrl'] for t in targets if t.get('type') == 'page')
    asyncio.run(capture(ws_url, a.url, a.pages.split(','), a.out, a.wait, 1400, 900, a.prefix))


if __name__ == '__main__':
    main()
