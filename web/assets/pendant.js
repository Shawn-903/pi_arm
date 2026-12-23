/* 示教页的视图切换和有限步进。 */
(() => {
  const $ = id => document.getElementById(id);
  let state = null,
    gate = {},
    sending = false;
  const spaceNames = {
    joint: ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'],
    position: ['X', 'Y', 'Z'],
    orientation: ['Rx', 'Ry', 'Rz']
  };
  $('teach-step').innerHTML = `<div class="finite-step">
    <div class="step-settings"><label>示教空间<select id="stepSpace"><option value="joint">关节</option><option value="position">基坐标位置</option><option value="orientation">绕基坐标轴旋转</option></select></label>
      <label><span id="stepUnit">步长（°）</span><input id="stepDelta" type="number" min="0.001" step="any" value="1"></label></div>
    <div class="step-presets" aria-label="常用步长">
      <button data-delta="0.1">0.1°</button><button data-delta="1">1°</button><button data-delta="5">5°</button><button data-delta="10">10°</button>
    </div>
    <div class="step-settings step-limits">
      <label id="jogSpeedLabel">六轴关节限速 (°/s)<input id="jogSpeed" type="number" min="0.01" max="20" step="any"></label>
      <label>输出轴限速 (°/s)<input id="jogOutput" type="number" min="0.16666666666666666" max="20" step="any"></label>
    </div>
    <div class="step-caption"><span>关节</span><span>当前反馈</span><span>单步调整</span></div>
    <div id="jogAxes"></div>
    <details class="panel-fold"><summary>指定轴步进</summary><div class="step-quick"><select id="stepAxis" aria-label="步进轴"></select><button id="stepMinus">− 一步</button><button id="stepPlus">＋ 一步</button></div></details>
    <p id="stepStatus" role="status">J3、J4、J5 显示两级总角。步长 1° 时每级转 0.5°。</p>
  </div>`;

  const speeds = Array.from({length:6}, (_,i)=>$('speed'+(i+1)));
  function syncSpeeds() {
    const same = speeds.every(x=>x.value === speeds[0].value);
    if (document.activeElement !== $('jogSpeed')) $('jogSpeed').value = same ? speeds[0].value : '';
    $('jogSpeed').placeholder = same ? '请设置' : '各轴独立';
    $('jogSpeed').title = speeds.map((x,i)=>`J${i+1}  ${x.value || '—'}°/s`).join(' · ');
    if (document.activeElement !== $('jogOutput')) $('jogOutput').value = $('outputSpeedLimit').value;
  }
  for (const input of [...speeds,$('outputSpeedLimit')]) input.addEventListener('input',syncSpeeds);
  for (const [name,targets] of [['jogSpeed',speeds],['jogOutput',[$('outputSpeedLimit')]]]) {
    $(name).oninput = () => {
      for (const target of targets) target.value = $(name).value;
      targets[0].dispatchEvent(new Event('input',{bubbles:true}));
    };
  }
  syncSpeeds();
  function presets() {
    const unit = $('stepSpace').value === 'position' ? ' mm' : '°';
    for (const b of document.querySelectorAll('[data-delta]')) {
      b.textContent = b.dataset.delta + unit;
      b.setAttribute('aria-pressed',String(Number(b.dataset.delta) === $('stepDelta').valueAsNumber));
    }
  }
  for (const b of document.querySelectorAll('[data-delta]')) b.onclick = () => {
    $('stepDelta').value = b.dataset.delta;
    $('stepDelta').removeAttribute('aria-invalid');
    presets();
  };
  $('stepDelta').oninput = presets;
  function showTeach(tab) {
    if ($('teachTab-' + tab).getAttribute('aria-selected') !== 'true') {
      window.PiArmInteractive?.cancelActions('已切换示教方式，松手执行已关闭');
    }
    for (const button of document.querySelectorAll('[data-teach-tab]')) {
      const active = button.dataset.teachTab === tab;
      button.setAttribute('aria-selected', String(active));
      button.tabIndex = active ? 0 : -1;
      $('teach-' + button.dataset.teachTab).hidden = !active;
    }
  }
  const teachTabs = [...document.querySelectorAll('[data-teach-tab]')];
  teachTabs.forEach((button, i) => {
    button.onclick = () => showTeach(button.dataset.teachTab);
    button.onkeydown = event => {
      if (!['ArrowLeft', 'ArrowRight', 'Home', 'End'].includes(event.key)) return;
      event.preventDefault();
      const index = event.key === 'Home' ? 0 : event.key === 'End' ? teachTabs.length - 1 :
        (i + (event.key === 'ArrowRight' ? 1 : -1) + teachTabs.length) % teachTabs.length;
      teachTabs[index].click();
      teachTabs[index].focus();
    };
  });
  document.querySelectorAll('[data-tab]').forEach(button => button.addEventListener('click', () =>
    showTeach('target')));
  $('openPoints').onclick = () => {
    window.PiArmConsole.showView('points');
    $('pointName').focus();
  };

  function renderAxes() {
    const space = $('stepSpace').value;
    $('stepUnit').textContent = space === 'position' ? '步长（mm）' : '步长（°）';
    presets();
    $('jogSpeedLabel').hidden = space !== 'joint';
    document.querySelector('.step-caption span').textContent = space === 'joint' ? '关节' : '坐标';
    $('stepStatus').textContent = space === 'joint' ? 'J3、J4、J5 使用两级总角。' : '单步调整使用基坐标系。';
    $('stepAxis').replaceChildren();
    $('jogAxes').replaceChildren();
    spaceNames[space].forEach((name, axis) => {
      $('stepAxis').add(new Option(name, axis));
      const row = document.createElement('div');
      row.className = 'jog-row';
      row.innerHTML =
        `<button class="axis-select" aria-label="查看 ${name}">${name}</button><button data-step-axis="${axis}" data-step-sign="-1" aria-label="${name} 减少一步">−</button><div class="jog-value"><output data-step-feedback="${axis}">—</output><div class="limit-gauge" hidden><i></i></div><small class="limit-left" hidden></small></div><button data-step-axis="${axis}" data-step-sign="1" aria-label="${name} 增加一步">＋</button>`;
      const axisButton = row.querySelector('.axis-select');
      axisButton.disabled = space !== 'joint';
      axisButton.onclick = () => $('viewerJoints').children[axis]?.click();
      row.querySelectorAll('[data-step-axis]').forEach(button => button.onclick = () => step(axis, Number(button
        .dataset.stepSign)));
      $('jogAxes').append(row);
    });
    refresh(state, gate);
  }

  async function step(axis, sign) {
    if (sending || !gate.permitted) return;
    const input = $('stepDelta');
    if (!input.value.trim() || !input.checkValidity() || !Number.isFinite(Number(input.value))) {
      input.setAttribute('aria-invalid', 'true');
      input.focus();
      $('stepStatus').textContent = '请填写大于零的步长。';
      return;
    }
    input.setAttribute('aria-invalid', 'false');
    const field = !$('jogOutput').checkValidity() || !$('jogOutput').value ? $('jogOutput') :
      $('stepSpace').value === 'joint' && (!speeds[axis].value || !speeds[axis].checkValidity()) ? $('jogSpeed') : null;
    if (field) {
      field.focus();
      $('stepStatus').textContent = '请核对速度设置，最高 20°/s。';
      return;
    }
    $('stepStatus').removeAttribute('title');
    window.PiArmConsole.stepResult();
    $('stepStatus').textContent = '正在提交步进请求…';
    $('stepStatus').className = '';
    sending = true;
    refresh(state, gate);
    try {
      const space = $('stepSpace').value;
      const result = await window.PiArmControl.request('step_move', {
        space,
        output_speed_limit: readPositiveFloat('outputSpeedLimit'),
        ...(space === 'joint' ? { max_speed: readPositiveFloat('speed' + (axis + 1)) } : {}),
        axis,
        delta: sign * Number(input.value),
        request_id: window.PiArmControl.requestId()
      });
      $('stepStatus').textContent = '步进已受理，详见任务结果。';
      $('stepStatus').title = result.step_id || '';
      $('stepStatus').className = '';
    } catch (error) {
      window.PiArmConsole.stepResult(error.message);
      $('stepStatus').textContent = error.message;
      $('stepStatus').className = 'status-error';
    } finally {
      sending = false;
      refresh(state, gate);
    }
  }

  function refresh(next, nextGate) {
    state = next;
    gate = nextGate || {};
    document.body.dataset.connected = String(gate.connectionState === 'connected');
    const space = $('stepSpace').value;
    const values = next?.current_joint_angles;
    // 末端反馈沿用控制器已换算好的显示值，姿态步进仍由后端生成目标。
    const poseIds = space === 'position' ? ['endX', 'endY', 'endZ'] : ['endRx', 'endRy', 'endRz'];
    document.querySelectorAll('[data-step-feedback]').forEach(output => {
      const axis = Number(output.dataset.stepFeedback);
      const value = space === 'joint' ? values?.[axis] : Number($(poseIds[axis]).value);
      const valid = gate.fresh && next?.state_available !== false && next?.kinematics_valid &&
        next?.motor_fresh?.length === 6 && next.motor_fresh.every(Boolean) && Number.isFinite(value);
      const bounds = next?.model?.joints?.[axis]?.limits_deg;
      const gauge = output.nextElementSibling, note = gauge.nextElementSibling;
      gauge.hidden = space !== 'joint' || bounds?.length !== 2 || !bounds.every(Number.isFinite) || bounds[1] <= bounds[0];
      note.hidden = true;
      if (!gauge.hidden) {
        const [lo,hi] = bounds;
        const left = Math.min(value-lo,hi-value);
        gauge.firstChild.hidden = !valid;
        if (valid) gauge.firstChild.style.left = Math.min(100,Math.max(0,(value-lo)/(hi-lo)*100)) + '%';
        output.title = `关节范围 ${lo.toFixed(1)}° ～ ${hi.toFixed(1)}°`;
        if (valid && left <= Math.max(2, $('stepDelta').valueAsNumber || 0)) {
          note.hidden = false;
          note.textContent = left < -0.02 ? `超出 ${(-left).toFixed(2)}°` : `余量 ${Math.max(0,left).toFixed(2)}°`;
        }
      }
      output.replaceChildren(document.createTextNode(valid ? window.PiArmWorkspace.deg(value) : '—'));
      const unit = document.createElement('small');
      unit.textContent = space === 'position' ? 'mm' : '°';
      output.append(unit);
    });
    document.querySelectorAll('[data-step-axis],#stepMinus,#stepPlus').forEach(button => button.disabled =
      sending || !gate.permitted);
  }
  $('stepSpace').onchange = renderAxes;
  $('stepMinus').onclick = () => step(Number($('stepAxis').value), -1);
  $('stepPlus').onclick = () => step(Number($('stepAxis').value), 1);
  window.PiArmPendant = {
    showTeach,
    refresh
  };
  showTeach('step');
  renderAxes();
})();
