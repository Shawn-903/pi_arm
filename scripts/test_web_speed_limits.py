#!/usr/bin/env python3
"""Offline UI speed contract: intercept every WebSocket; no ROS or CAN commands."""
import json
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import threading
from playwright.sync_api import sync_playwright
from test_web_viewer import fixture


class Quiet(SimpleHTTPRequestHandler):
    def log_message(self, *args): pass


def main():
    server = ThreadingHTTPServer(('127.0.0.1', 0), partial(
        Quiet, directory=str(Path(__file__).resolve().parents[1] / 'web')))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        with sync_playwright() as pw:
            browser = pw.chromium.launch(headless=True, args=['--enable-unsafe-swiftshader'])
            page = browser.new_page(viewport=dict(width=1440, height=1100))
            sent, errors = [], []
            page.on('pageerror', lambda error: errors.append(str(error)))
            def route(socket):
                def receive(raw):
                    request = json.loads(raw)
                    sent.append(request)
                    socket.send(json.dumps(dict(type='rsp', msg_id=request['msg_id'], code=0,
                                                ms='ok', data=dict(cmd=request['cmd']))))
                socket.on_message(receive)
            page.route_web_socket('**/*', route)
            page.goto(f'http://127.0.0.1:{server.server_port}/control.html')
            for width, zoom in [(1440, 1), (390, 1), (320, 1), (1024, 2)]:
                page.set_viewport_size(dict(width=width, height=844))
                page.evaluate('s => document.body.style.zoom = s', zoom)
                buttons = page.locator('.header-presets button, #globalStop').all()
                packing, zero, stop = [b.bounding_box() for b in buttons]
                assert 0 <= packing['x'] and packing['x'] + packing['width'] <= zero['x']
                assert zero['x'] + zero['width'] <= stop['x'] and stop['x'] + stop['width'] <= width
                assert all(max(b['y'], stop['y']) < min(b['y'] + b['height'], stop['y'] + stop['height'])
                           for b in (packing, zero)), (width, zoom)
            page.evaluate('document.body.style.zoom = 1')
            page.set_viewport_size(dict(width=1440, height=1100))
            page.locator('#connectBtn').click()
            state = fixture([0]*6)
            page.evaluate('s=>{window.fake=s;window.tick=setInterval(()=>handleMessage(fake),100);handleMessage(s)}', state)
            page.wait_for_function('!document.getElementById("moveZeroPose").disabled')
            page.locator('#teachTab-target').click()
            page.locator('#targetUtilities > summary').click()
            ids = ['outputSpeedLimit', 'multiSpeed', 'presetSpeed', 'repeatSpeed', 'repeatOutputSpeed',
                   'motorTestSpeed', 'jointTestSpeed', 'jogSpeed', 'jogOutput', *[f'speed{i}' for i in range(1, 7)]]
            fields = [(name, 20, 20) for name in ids] + [
                ('angularSpeed', 10, 20), ('endSpeed', 10, 200), ('repeatLinearSpeed', 10, 200)]
            for name, default, maximum in fields:
                control = page.locator('#'+name)
                assert control.input_value() == str(default), name
                assert control.get_attribute('max') == str(maximum), name
                assert control.evaluate('''input => {
                    const copy = input.cloneNode();
                    copy.value = input.max;
                    if (!copy.checkValidity()) return false;
                    copy.value = Number(input.max) + .001;
                    return copy.validity.rangeOverflow;
                }'''), name
            for name, speed, limit, area in [
                ('packing', 20, 20, '.header-presets'), ('zero', 20, 20, '.header-presets'),
                ('packing', 4, 7, '#presetPosePanel'), ('zero', 4, 7, '.header-presets'),
            ]:
                if area == '#presetPosePanel':
                    page.locator('#presetSpeed').fill(str(speed))
                    page.locator('#outputSpeedLimit').fill(str(limit))
                page.locator(f'{area} [data-preset="{name}"]').click()
                page.wait_for_function('pending.size===0')
                assert sent[-1]['cmd'] == 'move_preset'
                params = dict(sent[-1]['params'])
                assert isinstance(params.pop('request_id'), str)
                assert params == dict(preset=name, max_speed=speed, output_speed_limit=limit)
            before = len(sent)
            page.locator('#presetSpeed').fill('20.001')
            page.locator('#moveZeroPose').click()
            assert len(sent) == before
            page.locator('#presetSpeed').fill('5')
            page.locator('#outputSpeedLimit').fill('20.001')
            page.locator('.header-presets [data-preset="zero"]').click()
            assert len(sent) == before
            page.evaluate("fake.preset_poses.packing.available=false;handleMessage(fake)")
            assert all(b.is_disabled() for b in page.locator('[data-preset="packing"]').all())
            assert all(b.is_enabled() for b in page.locator('[data-preset="zero"]').all())
            page.locator('[data-view-target="programs"]').click()
            for kind, expected in [
                ('move', [[20, '20'], [20, '20']]),
                ('movej', [[20, '20'], [5, ''], [20, '20']]),
                ('movel', [[20, '200'], [20, ''], [4, '20'], [5, ''], [20, '20']]),
            ]:
                page.locator(f'[data-program-add="{kind}"]').click()
                values = page.locator('#programInspector .program-params input').evaluate_all(
                    'inputs => inputs.map(i => [i.valueAsNumber, i.max])')
                assert values == expected, (kind, values)
            assert not errors, errors
            browser.close()
    finally:
        server.shutdown()
        server.server_close()
    print('PASS joint and output defaults 20/20, adjustable packing/zero payload, over-limit rejection; no robot commands')


if __name__ == '__main__':
    main()
