#!/usr/bin/env python3
"""示教步进及程序主从编辑检查；拦截 WebSocket，只在树莓派运行。"""

from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
import re
from pathlib import Path
import threading
from playwright.sync_api import sync_playwright
from test_web_viewer import fixture


class Quiet(SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


def check_feedback_layout(page):
    """A stale manual error or a moving bit must not move the next click."""
    for width, height in ((1536, 930), (1120, 800), (915, 820), (390, 844)):
        page.set_viewport_size(dict(width=width, height=height))
        result = page.evaluate("""() => {
          const $ = id => document.getElementById(id);
          const state = {...fake, hardware_type:'real', controller_instance_id:'layout-check',
            cable_profile:{name:'test',j2:true,backlash:false},
            task:{...fake.task,task_id:9,status:2,arrival_state:'reached'},
            motor_in_motion:[false,false,true,false,false,false]};
          const coords = () => [...document.querySelectorAll(
            '#globalStop,#powerActions button,[data-step-axis],#teachTab-step,#inspectNotice'
          )].flatMap(x=>{const r=x.getBoundingClientRect();return [r.left,r.top,r.width,r.height]});
          const failure = {run_id:'previous-'+innerWidth,mode:'manual',name:'有限步进',
            status:'FAILED',message:'等待控制器确认静止并就绪'};
          handleMessage(state);
          const start=coords();
          for (let i=0;i<16;i++) {
            const moving=!!(i%2);
            handleMessage({...state, robot_state:moving?'RUNNING':'READY',
              in_motion:[false,false,moving,false,false,false],
              execution:i%4===0 ? {...failure,status:'SUCCEEDED',message:''} : failure});
            const after=coords();
            if (start.some((v,j)=>Math.abs(v-after[j])>.1)) return ['button moved',i,start,after];
            if (document.querySelector('[data-step-axis]').disabled !== moving) return ['gate',i];
            if (moving && !$('operatorHint').textContent.includes('J3')) return ['reason',i];
            if ($('globalStop').disabled || !document.querySelector('.execution-bar').hidden)
              return ['stop or banner',i];
          }
          if ($('manualNotice').hidden || !$('manualNotice').textContent.includes('上次步进'))
            return ['missing failure'];
          $('dismissManual').click();
          handleMessage({...state,execution:failure});
          if (!$('manualNotice').hidden) return ['dismissed error reappeared'];
          handleMessage({...state,execution:{...failure,run_id:'new'}});
          if ($('manualNotice').hidden) return ['new failure missing'];
          handleMessage({...state,execution:{...failure,stop_unconfirmed:true}});
          if (document.querySelector('.execution-bar').hidden || $('globalStop').disabled ||
              !document.querySelector('[data-step-axis]').disabled) return ['unconfirmed stop'];
          handleMessage(fake);
          return document.documentElement.scrollWidth>innerWidth ? ['overflow'] : [];
        }""")
        assert result == [], (width, result)
    page.set_viewport_size(dict(width=1440, height=1000))


def check_step_click(page, sent, socket):
    """Hold the ACK between two feedback frames and check every part of a real click."""
    page.set_viewport_size(dict(width=1699, height=888))
    page.evaluate("""() => {
      window.originalStepFixture = fake;
      fake = {...fake, hardware_type:'real', controller_instance_id:'click-test',
        cable_profile:{name:'test',j2:true,backlash:false}, current_joint_angles:[0,0,0,0,0,0],
        task:{...fake.task, task_id:29, status:2, arrival_state:'reached'},
        execution:{run_id:'prior',mode:'manual',name:'有限步进',status:'SUCCEEDED'}};
      handleMessage(fake);
    }""")
    page.locator("#stepDelta").fill("60")
    button = page.get_by_role("button", name="J2 增加一步")
    button.scroll_into_view_if_needed()
    box = button.bounding_box()
    page.mouse.move(box["x"] + box["width"] / 2, box["y"] + box["height"] / 2)

    def layout():
        return page.evaluate("""() => {
          const boxes = [...document.querySelectorAll(
            '.command-dock,#viewContent,.teach-controls,.viewer-stage,#globalStop,[data-step-axis]'
          )].map(el => {
            const {left,top,width,height}=el.getBoundingClientRect();
            return [left,top,width,height];
          });
          return [scrollY, document.getElementById('teach-step').scrollTop, ...boxes];
        }""")

    initial = layout()
    count = len(sent)
    page.mouse.down()
    assert layout() == initial, "press moved the step button"
    page.mouse.up()
    page.wait_for_function("pending.size===1")
    assert layout() == initial, "submission moved the workbench"
    assert len(sent) == count + 1 and sent[-1]["cmd"] == "step_move"
    request = sent[-1]
    assert request["params"]["delta"] == 60 and request["params"]["axis"] == 1
    socket.send(json.dumps(dict(type="rsp", msg_id=request["msg_id"], code=0, ms="ok",
                                data=dict(step_id="j2", run_id="new-step"))))
    page.wait_for_function("pending.size===0")
    # The preceding task still reports READY until the next controller frame.
    assert button.is_disabled() and layout() == initial, "ACK moved the workbench"
    for phase in ("tracking", "settling", "reached", "done"):
        page.evaluate("""phase => {
          const running = phase==='tracking' || phase==='settling';
          fake.robot_state = running ? 'RUNNING' : 'READY';
          fake.task = {...fake.task,task_id:30,status:running?1:2,arrival_state:running?phase:'reached',
            target_joint_angles_deg:[0,60,0,0,0,0],error_joint_angles_deg:[0,running?0.1:0,0,0,0,0]};
          fake.execution = {...fake.execution,run_id:'new-step',status:phase==='done'?'SUCCEEDED':'RUNNING'};
          handleMessage(fake);
        }""", phase)
        assert button.is_disabled() == (phase != "done")
        assert layout() == initial, phase
    assert len(sent) == count + 1
    # A newer page may be available while a controller connection remains open.
    hint = page.locator("#pageUpdate")
    assert hint.is_hidden()
    updated = page.content().replace("assets/pendant.css?v=", "assets/pendant.css?v=next-")
    page.route("**/control.html", lambda route: route.fulfill(content_type="text/html", body=updated))
    page.evaluate("document.dispatchEvent(new Event('visibilitychange'))")
    hint.wait_for(state="visible")
    page.unroute("**/control.html")
    assert layout() == initial and page.locator("#stepDelta").input_value() == "60"
    assert len(sent) == count + 1
    page.locator("#stepDelta").fill("1")
    page.evaluate("fake=originalStepFixture;delete window.originalStepFixture;handleMessage(fake)")
    page.set_viewport_size(dict(width=1440, height=1000))


def main():
    root = Path(__file__).resolve().parents[1]
    server = ThreadingHTTPServer(
        ("127.0.0.1", 0), partial(Quiet, directory=str(root / "web"))
    )
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        with sync_playwright() as pw:
            browser = pw.chromium.launch(
                headless=True, args=["--enable-unsafe-swiftshader"]
            )
            page = browser.new_page(viewport=dict(width=1440, height=1000))
            page.add_init_script(
                "Object.defineProperty(Crypto.prototype, 'randomUUID', {value: undefined})"
            )
            sent, errors, sockets = [], [], []
            page.on("pageerror", lambda e: errors.append(str(e)))

            def route(socket):
                sockets.append(socket)
                socket.on_message(lambda raw: sent.append(json.loads(raw)))

            page.route_web_socket("**/*", route)
            page.goto(f"http://127.0.0.1:{server.server_port}/control.html")
            page.locator("#connectBtn").click()
            state = fixture([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
            page.evaluate(
                "s=>{window.fake=s;window.tick=setInterval(()=>handleMessage(fake),100);handleMessage(fake)}",
                state,
            )
            page.wait_for_function(
                '!document.querySelector("[data-step-axis]").disabled'
            )
            assert "0.20" in page.locator('[data-step-feedback="1"]').inner_text()
            check_feedback_layout(page)
            checked = page.evaluate("""() => {
              const bounds = [[-181,181],[-101.7,101.7],[-172.2,172.2],[-61,61],[-121,121],[-181,181]];
              fake.model = {hold_tolerance_deg: 0.5, joint_roundoff_deg: 0.0000000573,
                joints: bounds.map((limits_deg,i) => ({name:fake.joint_names[i],limits_deg}))};
              fake.current_joint_angles[2] = -172.202;
              handleMessage(fake); copyCurrentTargets();
              const limited = document.getElementById('target3').valueAsNumber;
              fake.current_joint_angles[2] = -172.8;
              document.getElementById('target1').value = '17';
              handleMessage(fake); copyCurrentTargets();
              return [limited, document.getElementById('target1').valueAsNumber];
            }""")
            assert checked == [-172.2, 17]
            assert not any(row["cmd"] in ("move", "motor_move", "step_move") for row in sent)
            check_step_click(page, sent, sockets[0])
            for confirmed in (False, True):
                page.locator("#globalStop").click()
                page.wait_for_function("pending.size===1")
                request = sent[-1]
                assert request["cmd"] == "stop_motion"
                sockets[0].send(json.dumps(dict(
                    type="rsp", msg_id=request["msg_id"], code=0, ms="ok",
                    data=dict(stop_confirmed=confirmed, message="" if confirmed else "保持反馈超时"),
                )))
                page.wait_for_function("pending.size===0")
                warning = page.locator("#stopWarning")
                assert warning.is_visible() == (not confirmed)
                if not confirmed:
                    assert "保持反馈超时" in warning.inner_text()
                    assert "停止失败" in page.locator("#commandLog").text_content()
            reference_hint, enable_hint = page.evaluate("""() => {
              const hint = document.getElementById('operatorHint');
              handleMessage({...fake, kinematics_valid:false, motion_stop_failed:true,
                kinematics_error:{code:'OUTPUT_POSITION_LIMIT',axis:3}});
              const reference = hint.textContent;
              handleMessage({...fake, robot_state:'DISABLED', control_permitted:false,
                motor_enabled:[true,true,true,true,true,false]});
              const enable = hint.textContent;
              handleMessage(fake);
              return [reference, enable];
            }""")
            assert "CAN 3" in reference_hint and "打包" in reference_hint
            assert "使能" in enable_hint
            for space, axis, sign, delta in [
                ("joint", 4, 1, 0.2),
                ("position", 1, -1, 0.5),
                ("orientation", 2, 1, 0.3),
            ]:
                page.locator("#stepSpace").select_option(space)
                page.locator("#stepDelta").fill(str(delta))
                page.locator(
                    f'[data-step-axis="{axis}"][data-step-sign="{sign}"]'
                ).click()
                page.wait_for_function("pending.size===1")
                assert page.locator("[data-step-axis]").first.is_disabled()
                request = sent[-1]
                assert request["cmd"] == "step_move"
                params = dict(request["params"])
                assert re.fullmatch(
                    r"[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}",
                    params.pop("request_id"),
                )
                expected = dict(space=space, axis=axis, delta=sign * delta, output_speed_limit=20)
                if space == "joint":
                    expected["max_speed"] = 20
                assert params == expected
                run_id = "run-" + str(request["msg_id"])
                sockets[0].send(
                    json.dumps(
                        dict(
                            type="rsp",
                            msg_id=request["msg_id"],
                            code=0,
                            ms="ok",
                            data=dict(step_id="step-test", run_id=run_id),
                        )
                    )
                )
                page.wait_for_function("pending.size===0")
                assert page.locator("[data-step-axis]").first.is_disabled(), (
                    "Accepted motion waits for its terminal state"
                )
                page.evaluate(
                    'id=>{fake.execution={run_id:id,status:"SUCCEEDED",mode:"manual"};handleMessage(fake)}',
                    run_id,
                )
                page.wait_for_function(
                    '!document.querySelector("[data-step-axis]").disabled'
                )
            before = len(sent)
            page.locator("#stepDelta").fill("")
            page.locator('[data-step-axis="0"][data-step-sign="1"]').click()
            assert len(sent) == before
            assert page.locator("#stepDelta").get_attribute("aria-invalid") == "true"
            page.evaluate("fake.read_only=true;handleMessage(fake)")
            assert page.locator("[data-step-axis]").first.is_disabled()
            page.evaluate(
                'fake.read_only=false;fake.execution={run_id:"owner",status:"PAUSED",mode:"sdk",name:"script"};handleMessage(fake)'
            )
            assert page.locator("[data-step-axis]").first.is_disabled()
            page.evaluate(
                "delete fake.execution;clearInterval(tick);lastStateAt=Date.now()-2500;refreshControlGate()"
            )
            assert "—" in page.locator('[data-step-feedback="0"]').inner_text()
            assert page.locator("[data-step-axis]").first.is_disabled()
            assert page.locator("#globalStop").is_enabled()
            page.locator('[data-view-target="programs"]').click()
            page.locator('[data-program-add="movej"]').click()
            page.locator("#programInspector input").first.fill("12.3456789")
            page.locator("#programAdd").click()
            page.locator("#programInspector input").fill("2.5")
            page.locator('[data-program-add="repeat"]').click()
            page.locator("#programInspector input").fill("3")
            page.locator("#programInspector button").filter(
                has_text="添加循环内步骤"
            ).click()
            page.locator("#programInspector input").fill("4")
            page.locator("#programOutline .program-row").first.click()
            assert (
                page.locator("#programInspector input").first.input_value()
                == "12.3456789"
            )
            page.locator("#programInspector button").filter(has_text="下移").click()
            page.locator("#programOutline .program-row").first.click()
            assert page.locator("#programInspector input").input_value() == "2.5"
            page.locator("#programInspector input").fill("")
            page.locator("#programOutline .program-row").nth(1).click()
            page.locator("#programExport").click()
            assert (
                page.locator("#programInspector input").get_attribute("aria-invalid")
                == "true"
            )
            page.locator("#programInspector input").fill("2.5")
            with page.expect_download() as download:
                page.locator("#programExport").click()
            doc = json.loads(Path(download.value.path()).read_text())
            assert [row["type"] for row in doc["steps"]] == ["wait", "movej", "repeat"]
            assert doc["steps"][1]["params"]["target"][0] == 12.3456789
            assert (
                doc["steps"][2]["count"] == 3
                and doc["steps"][2]["steps"][1]["seconds"] == 4
            )
            assert len(sent) == before, (
                "Editing and exporting must not dispatch commands"
            )
            assert not errors, errors
            browser.close()
    finally:
        server.shutdown()
        server.server_close()
    print(
        "PASS step press/ACK/motion/arrival layout, three-space steps, gates, program editing and validation"
    )


if __name__ == "__main__":
    main()
