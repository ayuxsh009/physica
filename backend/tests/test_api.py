# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""API tests against the FakeBridge (no ROS)."""

import time

import pytest
from fastapi.testclient import TestClient

from physica_backend.app import create_app
from physica_backend.fake_bridge import FakeBridge


@pytest.fixture()
def client():
    app = create_app(FakeBridge(rate_hz=50))
    with TestClient(app) as c:
        yield c


def wait(pred, timeout=3.0):
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        time.sleep(0.02)
    return False


def test_health_reports_fake_bridge(client):
    r = client.get('/api/health').json()
    assert r['ok'] and r['bridge'] == 'fake'


def test_state_and_map(client):
    assert wait(lambda: client.get('/api/state').json()['telemetry'] is not None)
    s = client.get('/api/state').json()
    assert s['mode_names'][3] == 'EXTERNAL'
    m = client.get('/api/map').json()
    assert m['width'] == 100 and m['resolution'] == 0.1


def test_manual_drive(client):
    assert client.post('/api/mode', json={'mode': 1}).json()['ok']
    for _ in range(20):
        client.post('/api/cmd', json={'linear': 0.5, 'angular': 0.0})
        time.sleep(0.02)
    assert client.get('/api/state').json()['telemetry']['x'] > 0.05


def test_validation_rejects_out_of_range(client):
    assert client.post('/api/cmd', json={'linear': 5.0, 'angular': 0.0}).status_code == 422
    assert client.post('/api/mode', json={'mode': 7}).status_code == 422
    assert client.post('/api/mission', json={'waypoints': []}).status_code == 422


def test_estop_latch_and_reset(client):
    client.post('/api/mode', json={'mode': 1})
    assert client.post('/api/estop', json={'reason': 't'}).json()['ok']
    assert wait(lambda: (client.get('/api/state').json()['safety'] or {}).get('estop'))
    r = client.post('/api/mode', json={'mode': 1})
    assert r.status_code == 409
    assert client.post('/api/reset', json={'confirmation': 'reset'}).status_code == 400
    assert client.post('/api/reset', json={'confirmation': 'RESET'}).json()['ok']
    assert wait(lambda: (client.get('/api/state').json()['safety'] or {}).get('estop') is False)


def test_navigation_reaches_goal(client):
    assert client.post('/api/navigate', json={'x': 1.0, 'y': 0.0}).json()['ok']
    assert wait(lambda: (client.get('/api/state').json()['navigation']['result'] or {}).get('success'), 10)


def test_logs_endpoint(client):
    client.post('/api/estop', json={'reason': 'log me'})
    logs = client.get('/api/logs?level=WARN').json()
    assert any('log me' in entry['msg'] for entry in logs)


def test_websocket_pushes_state_and_log_events(client):
    with client.websocket_connect('/ws') as ws:
        assert ws.receive_json()['type'] == 'hello'
        client.post('/api/estop', json={'reason': 'ws event'})
        got_event = False
        for _ in range(20):
            msg = ws.receive_json()
            assert msg['type'] == 'state'
            if any(e['type'] == 'log' and 'ws event' in e['data']['msg'] for e in msg['events']):
                got_event = True
                break
        assert got_event


def test_camera_no_content_without_image(client):
    assert client.get('/api/camera.jpg').status_code == 204
