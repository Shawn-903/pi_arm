#!/usr/bin/env python3
"""Browser tests against vcan0, never real CAN."""
import argparse
import json
from pathlib import Path

from playwright.sync_api import sync_playwright


def check_torque(page, normal=False):
    """Exercise the production hold-to-run UI on the fixed-load virtual motor."""
    if not page.evaluate('n => lastState.commissioning === !n && lastState.can_interface === "vcan0"', normal):
        raise RuntimeError("wrong mode or interface")
    page.locator('[data-view-target="commissioning"]').click()
    for motor_id, sign, nm, expected in [(3, 1, "6.3", 62), (4, -1, "0.96", -62)]:
        page.locator("#testMotorId").select_option(str(motor_id))
        if not page.evaluate("i => lastState.motor_enabled[lastState.motor_ids.indexOf(i)]", motor_id):
            page.locator("#testEnableMotor").click()
        control = page.locator(f'[data-torque-sign="{sign}"]')
        page.locator("#torqueNm").fill("41")
        assert control.is_disabled()
        page.locator("#torqueNm").fill(nm)
        page.wait_for_function("sign => !document.querySelector('[data-torque-sign=\"' + sign + '\"]').disabled",
                               arg=sign)
        control.hover()
        page.mouse.down()
        try:
            page.wait_for_function(
                """([id,raw]) => {
                  const t=lastState.torque;
                  return t.streaming && t.motor_id===id && t.target_raw===raw &&
                    t.iq_raw[lastState.motor_ids.indexOf(id)]===raw;
                }""", arg=[motor_id, expected])
            assert page.locator("#testMotorId").is_disabled()
            page.wait_for_timeout(550)
            assert page.evaluate("lastState.torque.streaming")
            readings = page.evaluate("""() => ['torqueFeedback', 'torqueEstimate'].map(
                id => document.getElementById(id).textContent.split(' ')[0])""")
        finally:
            page.mouse.up()
        page.wait_for_function("!lastState.torque.active && lastState.torque.iq_raw.every(i=>i===0)")
        assert page.evaluate("!lastState.motion_stop_failed")
        assert f"CAN {motor_id} " in page.locator("#trendStatus").inner_text()
        for selector, value in zip(("#trendAmps", "#trendNm"), readings, strict=True):
            assert float(value) * sign > 0 and value in page.locator(selector).inner_text()


def check_pretension(page, normal=False):
    """Save an individual drum preset, reload the page, then exercise it on vcan."""
    if not page.evaluate('n => lastState.commissioning === !n && lastState.can_interface === "vcan0"', normal):
        raise RuntimeError("wrong mode or interface")
    assert page.locator("#pretensionRows tr").count() == 6
    row = page.locator('[data-pretension-motor="4"]')
    hold = row.locator('[data-field="hold"]')
    direction = row.locator('[data-field="direction"]')
    value = row.locator('[data-field="amount"]')
    value.fill("100")
    assert hold.is_disabled()
    direction.select_option("-1")
    sixth = page.locator('[data-pretension-motor="6"]')
    sixth.locator('[data-field="direction"]').select_option("1")
    sixth.locator('[data-field="amount"]').fill("50")
    assert sixth.locator('[data-field="branch"]').input_value() == ""
    assert sixth.locator('[data-field="hold"]').is_disabled()
    page.reload()
    page.locator("#connectBtn").click()
    page.wait_for_function("lastState !== null")
    if not page.evaluate('n => lastState.commissioning === !n && lastState.can_interface === "vcan0"', normal):
        raise RuntimeError("wrong mode or interface")
    page.locator('[data-view-target="commissioning"]').click()
    assert direction.input_value() == "-1" and value.input_value() == "100"
    assert page.evaluate("!lastState.axis_test.active")
    if not page.evaluate("lastState.motor_enabled[lastState.motor_ids.indexOf(4)]"):
        row.locator('[data-field="enable"]').click()
    page.wait_for_function("""!document.querySelector('[data-pretension-motor="4"] [data-field="hold"]').disabled""")
    hold.hover()
    page.mouse.down()
    try:
        page.wait_for_function("lastState.torque.streaming")
        assert page.evaluate("""() => {
          const t = lastState.torque, i = lastState.motor_ids.indexOf(4);
          const radius = t.drums.find(d => d.motor_id === 4).radii_mm[0];
          return t.motor_id === 4 && t.target_raw ===
            Math.trunc(-100 * radius / 1000 / (t.amps_per_count * t.nm_per_amp[i]));
        }""")
        assert direction.is_disabled() and page.locator('#testMotorId').input_value() == "4"
    finally:
        page.mouse.up()
    page.wait_for_function("!lastState.torque.active && lastState.torque.iq_raw.every(i=>i===0)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--browser-path")
    parser.add_argument("--stall", action="store_true", help="emulator --freeze-motion")
    parser.add_argument("--normal", action="store_true", help="normal vcan backend, six motors enabled")
    args = parser.parse_args()
    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True, executable_path=args.browser_path)
        page = browser.new_page()
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto("http://127.0.0.1:8001/control.html?ws=ws://127.0.0.1:8766")
        page.locator("#connectBtn").click()
        page.wait_for_function("lastState !== null")
        if args.normal:
            if not page.evaluate('!lastState.commissioning && lastState.can_interface === "vcan0"'):
                raise RuntimeError("normal vcan0 only")
            page.locator('[data-view-target="commissioning"]').click()
            for field, value in zip(page.locator("#jointTorqueInputs input").all(), "123111", strict=True):
                field.fill(value)
            page.wait_for_function("!document.getElementById('jointTorqueHold').disabled", timeout=5000)
            page.locator("#jointTorqueHold").hover()
            page.mouse.down()
            try:
                page.wait_for_function("lastState.torque.joint_active && lastState.torque.streaming", timeout=3000)
                page.wait_for_timeout(550)
                info = page.evaluate("lastState.torque")
                assert info["streaming"] and info["targets_raw"] == info["iq_raw"] == [-8,-20,18,61,-61,-64], info
            finally:
                page.mouse.up()
            page.wait_for_function("!lastState.torque.active && lastState.torque.iq_raw.every(i=>i===0)")
            check_torque(page, normal=True)
            check_pretension(page, normal=True)
            assert not errors, errors
            print("PASS normal six-axis torque, single motor and pretension")
            return
        assert page.evaluate('lastState.commissioning && lastState.can_interface === "vcan0"')
        page.locator('#connectionToggle').click()
        page.locator('#viewRole').select_option('developer')
        page.locator('#connectionToggle').click()
        page.locator('[data-view-target="commissioning"]').click()
        assert page.locator('#motorTestStep').input_value() == '5'
        assert page.locator('#motorTestStep').get_attribute('max') == '5'
        assert page.locator('#motorTestSpeed').input_value() == '20'
        assert page.locator('#motorTestSpeed').get_attribute('max') == '20'
        page.locator("#testMotorId").select_option("3")
        page.locator("#testEnableMotor").click()
        positive = page.locator('[data-axis-test="motor"][data-sign="1"]')
        page.wait_for_function('!document.querySelector(\'[data-axis-test="motor"][data-sign="1"]\').disabled')
        before = page.evaluate("lastState.axis_test.test_id")
        positive.click()
        if args.stall:
            page.wait_for_function("lastState.axis_test.active")
            page.wait_for_timeout(1300)
            assert page.evaluate("lastState.axis_test.active"), "browser heartbeat must keep test alive"
            page.locator("#axisTestStop").click()
        page.wait_for_function("id => lastState.axis_test.test_id > id && !lastState.axis_test.active", arg=before)
        page.wait_for_function("axisTestRecords.at(-1)?.after !== undefined")
        status = page.locator("#axisTestStatus").inner_text()
        if args.stall:
            assert "stopped: operator request" in status and "positions held" in status, status
        else:
            assert "succeeded" in status and "0x81 acknowledged" in status, status
        assert page.evaluate('lastState.motion_stop_failed === false')
        page.locator("#axisObservation").fill("VCAN TEST: observed direction placeholder")
        page.locator("#saveAxisObservation").click()
        page.locator('[data-view-target="diagnostics"]').click()
        with page.expect_download() as download:
            page.locator("#exportDiagnosticBtn").click()
        snapshot = json.loads(Path(download.value.path()).read_text())
        record = snapshot["axis_tests"][-1]
        assert record["request"]["space"] == "motor" and record["request"]["axis_id"] == 3
        assert record['request']['delta_deg'] == 5 and record['request']['speed_deg_s'] == 20
        if not args.stall:
            assert 'succeeded' in record['after']['axis_test']['status']
            before_angles = record['before']['raw_protocol_positions_deg']
            after_angles = record['after']['raw_protocol_positions_deg']
            assert abs(after_angles[2] - before_angles[2] - 180) < .02
        assert "VCAN TEST" in record["observation"]
        assert record["after"]["axis_test"]["active"] is False
        if args.stall:
            page.locator('[data-view-target="commissioning"]').click()
            before = page.evaluate("lastState.axis_test.test_id")
            positive.click()
            page.wait_for_function("lastState.axis_test.active")
            page.locator('#connectionToggle').click()
            page.locator("#disconnectBtn").click()
            page.wait_for_function('connectionState === "closed"')
            page.wait_for_timeout(1000)
            page.locator("#connectBtn").click()
            page.wait_for_function("id => lastState?.axis_test.test_id > id && !lastState.axis_test.active", arg=before)
            status = page.locator("#axisTestStatus").inner_text()
            assert "stopped" in status and "positions held" in status, status
            assert page.evaluate('lastState.motion_stop_failed === false')
        if not args.stall:
            check_torque(page)
            check_pretension(page)
        assert not errors, errors
        browser.close()
    print("PASS axis UI, explicit motor selection, feedback record, observation/export" + (", heartbeat/stop/disconnect" if args.stall else ""))


if __name__ == "__main__":
    main()
