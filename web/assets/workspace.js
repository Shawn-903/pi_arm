/* 操作台的连接设置、操作提示与任务摘要。 */
(() => {
  const $ = id => document.getElementById(id);
  const icons = {
    workbench: 'M3 21h14M6 21v-4h8v4M8 17l4-7m3 1-3 6M10 7 6 5l-3 4 4 3 3-5Zm0 0 5-3 4 3-4 4-5-4ZM19 7l2 2m-3 3 3-3',
    programs: 'M4 4h16v16H4zM7 9l3 3-3 3m6 0h4',
    points: 'M12 2v4m0 12v4M2 12h4m12 0h4M20 12a8 8 0 1 1-16 0 8 8 0 1 1 16 0ZM14 12a2 2 0 1 1-4 0 2 2 0 1 1 4 0Z',
    records: 'M3 11a9 9 0 1 1 2 7M3 5v6h6m3-5v6l4 2',
    settings: 'M4 6h8m4 0h4M4 12h3m4 0h9M4 18h10m4 0h2M12 4v4m-5 2v4m7 2v4',
    diagnostics: 'M3 3h18v18H3zM5 13h4l2-6 3 10 2-4h3',
    commissioning: 'M12 3v18M3 12h18M9 6l3-3 3 3M6 9l-3 3 3 3m12-6 3 3-3 3M9 18l3 3 3-3',
    network: 'M5 12h14M8 12V6h8v6M5 12v5m14-5v5M2 17h6v4H2zM16 17h6v4h-6zM9 3h6v6H9z',
    activity: 'M2 12h5l3-8 4 16 3-8h5',
    trace: 'M5 18h11c7 0 6-7 0-7H8c-6 0-6-6 0-6h11m-3-3 3 3-3 3M7 18a2 2 0 1 1-4 0 2 2 0 1 1 4 0Z',
    expand: 'M3 9V3h6M15 3h6v6M21 15v6h-6m-6 0H3v-6',
    shrink: 'M9 3v6H3m12-6v6h6m-6 12v-6h6M9 21v-6H3',
    packing: 'm3 7 9-5 9 5v10l-9 5-9-5zM3 7l9 5 9-5m-9 5v10M8 4l9 5',
    zero: 'm3 11 9-8 9 8m-2-1v10h-5v-6h-4v6H5V10'
  };
  function icon(name) {
    const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
    svg.setAttribute('viewBox','0 0 24 24');
    svg.setAttribute('aria-hidden','true');
    const path = document.createElementNS(svg.namespaceURI, 'path');
    path.setAttribute('d', icons[name]);
    svg.append(path);
    return svg;
  }
  document.querySelectorAll('[data-icon]').forEach(el=>el.prepend(icon(el.dataset.icon)));
  document.querySelectorAll('.header-presets button').forEach(el=>el.prepend(icon(el.dataset.preset)));
  $('homeLink').onclick = () => window.PiArmConsole.showView('workbench');
  document.addEventListener('DOMContentLoaded', () => {
    document.querySelectorAll('[data-view-target]').forEach(el=>
      el.querySelector('.nav-icon')?.replaceChildren(icon(el.dataset.viewTarget)));
  });
  function settings(open) {
    $('connectSettings').hidden = !open;
    for (const id of ['connectionToggle','settingsOpen']) $(id).setAttribute('aria-expanded',String(open));
  }
  for (const id of ['connectionToggle','settingsOpen']) $(id).onclick = () => settings($('connectSettings').hidden);
  let settle = null;
  function dismiss(ok = false) {
    $('inlineConfirm').hidden = true;
    settle?.(ok);
    settle = null;
  }
  function confirm(message, label) {
    dismiss();
    $('inlineConfirm').querySelector('span').textContent = message;
    $('inlineConfirm').hidden = false;
    $('acceptAction').textContent = label;
    $('declineAction').focus();
    return new Promise(resolve => { settle = resolve; });
  }
  $('acceptAction').onclick = () => dismiss(true);
  $('declineAction').onclick = () => dismiss();
  const warn = text => {
    $('actionNotice').querySelector('span').textContent = text;
    $('actionNotice').hidden = !text;
  };
  $('clearAction').onclick = () => warn('');
  function expand(on) {
    document.body.classList.toggle('view-expanded', on);
    $('expandModel').setAttribute('aria-pressed', String(on));
    $('expandModel').title = on ? '恢复布局' : '展开视图';
    $('expandModel').setAttribute('aria-label', $('expandModel').title);
    $('expandModel').replaceChildren(icon(on ? 'shrink' : 'expand'));
    window.PiArmInteractive?.cancelActions('视图已切换，松手执行已关闭');
  }
  $('modelOptions').addEventListener('toggle', () => {
    if (!$('modelOptions').open && $('releaseExecute').checked) {
      window.PiArmInteractive?.cancelActions('模型设置已收起，松手执行已关闭');
    }
  });
  $('expandModel').onclick = () => expand(!document.body.classList.contains('view-expanded'));
  function collapseModel() {
    if (document.body.classList.contains('view-expanded')) expand(false);
  }
  document.addEventListener('keydown', e=>{
    if (e.key !== 'Escape') return;
    dismiss();
    collapseModel();
    window.PiArmTeaching?.closeEditor?.();
  });
  $('taskToggle').onclick = () => {
    $('taskInfo').hidden = !$('taskInfo').hidden;
    $('taskToggle').setAttribute('aria-expanded', String(!$('taskInfo').hidden));
    $('taskToggle').textContent = $('taskInfo').hidden ? '任务详情' : '收起详情';
  };
  const deg = x => Math.abs(x) < 0.005 ? '0.00' : x.toFixed(2);
  let previous, taskKey, began, duration;
  // 长期开着的标签页不会自动采用新脚本。仅检查静态页面，不自动刷新或重连。
  let checkingPage = false;
  async function checkPageVersion() {
    const hint = $('pageUpdate');
    if (!hint || checkingPage || !hint.hidden || document.hidden || !/^https?:$/.test(location.protocol)) return;
    checkingPage = true;
    try {
      const response = await fetch(location.pathname, {cache:'no-store', mode:'same-origin'});
      if (!response.ok) return;
      const html = await response.text();
      if (!html.includes('id="operatorNotice"')) return;
      const assets = document.querySelectorAll('script[src^="assets/"],link[rel="stylesheet"][href^="assets/"]');
      hint.hidden = [...assets].every(el => html.includes('"' + (el.getAttribute('src') || el.getAttribute('href')) + '"'));
    } catch {
      // 静态文件服务器暂不可达时，继续显示当前控制器的状态。
    } finally {
      checkingPage = false;
    }
  }
  document.addEventListener('visibilitychange', checkPageVersion);
  function refreshModel(state, fresh) {
    const model = $('activeModel');
    model.hidden = !fresh || state?.hardware_type !== 'real' || state.hardware_connected === false;
    if (model.hidden) {
      model.textContent = model.title = '';
      return;
    }
    const p = state.cable_profile;
    const known = state.controller_instance_id && typeof p?.name === 'string' && p.name.trim() &&
      typeof p.j2 === 'boolean' && typeof p.backlash === 'boolean';
    const j2 = known && (p.j2 ? 'J2 已补偿' : 'J2 未补偿');
    model.title = known ? [p.name, j2, 'J3–J5 回差补偿' + (p.backlash ? '已启用' : '未启用')].join('\n') :
      '当前控制器未上报模型名称和补偿开关';
    if (state.calibration_id) model.title += '\n标定 ID ' + state.calibration_id;
    if (state.calibrated === false) model.textContent = '绳索未标定';
    else if (state.kinematics_valid === false) model.textContent = '绳索解算异常';
    else if (known) model.textContent = (p.backlash ? '回差模型' : '绳索模型') + ' · ' + j2;
    else model.textContent = state.kinematics_valid === true ? '绳索解算正常' : '等待绳索反馈';
  }
  function refresh(state, gate) {
    const online = gate.connectionState === 'connected';
    const connecting = gate.connectionState === 'connecting';
    if (previous !== gate.connectionState) {
      settings(!online);
      if (online) {
        warn('');
        checkPageVersion();
      }
      previous = gate.connectionState;
    }
    refreshModel(state, gate.fresh);
    $('connectBtn').disabled = connecting || online;
    $('connectBtn').textContent = connecting ? '连接中…' : online ? '已连接' : '连接';
    $('disconnectBtn').disabled = !online;
    $('wsUrl').readOnly = online || connecting;
    document.body.dataset.health = !gate.fresh ? (online ? 'stale' : 'offline') :
      state.any_error || !state.kinematics_valid || state.hold_error || state.motion_stop_failed ||
      state.execution?.stop_unconfirmed ? 'fault' : state.motor_fresh?.filter(Boolean).length === 6 ? 'online' : 'stale';
    if (gate.fresh && state.motor_enabled?.length === 6) {
      const count = state.motor_enabled.filter(Boolean).length;
      $('powerActions').dataset.enabled = String(count === 6);
      $('powerActions').title = `${count} / 6 台电机已使能`;
    } else {
      delete $('powerActions').dataset.enabled;
      $('powerActions').title = '使能状态未知';
    }
  }
  function arrival(state, fresh) {
    const task = fresh ? state.task : null;
    const key = task?.task_id ? state.controller_instance_id + '/' + task.task_id : null;
    if (!key || key !== taskKey) {
      taskKey = key;
      began = task?.status === 1 ? performance.now() : null;
      duration = null;
    }
    if (began !== null && task?.status !== 1 && duration === null) duration = performance.now() - began;
    const phases = {planning:'规划中',tracking:'运动中',settling:'核验停稳',verifying_hold:'核验保持',
      verifying_after_stop:'核验停止',reached:'已到位',not_reached:'未到位',canceled:'已取消',failed:'运动失败'};
    const errors = task?.error_joint_angles_deg || [];
    const max = errors.reduce((best,x,i)=>Number.isFinite(x) && (best < 0 || Math.abs(x)>Math.abs(errors[best])) ? i : best,-1);
    $('arrivalBrief').textContent = !fresh ? '等待有效反馈' : !key ? '暂无运动任务' :
      task.status === 4 ? '运动失败' : task.status === 3 ? '已取消' :
      phases[task.arrival_state] || ['待机','运动中','已完成'][task.status] || '等待结果';
    const feedback = fresh && state.kinematics_valid && state.joint_fresh?.[max] ? state.current_joint_angles?.[max] : null;
    $('arrivalValue').textContent = task?.status === 4 ? task.message || '查看任务详情' :
      max>=0 && task.target_joint_angles_deg?.length === 6 && Number.isFinite(task.target_joint_angles_deg[max]) ?
      `最大误差 J${max+1}  ${Math.abs(errors[max]).toFixed(3)}°   ·   目标 ${deg(task.target_joint_angles_deg[max])}°` +
        (Number.isFinite(feedback) ? `   ·   当前 ${deg(feedback)}°` : '') :
      key ? `任务 #${task.task_id}` : '';
    $('arrivalValue').title = $('arrivalValue').textContent;
    $('arrivalTime').textContent = began === null ? '' : `网页计时 ${((duration ?? (performance.now()-began))/1000).toFixed(1)} s`;
    $('arrivalBrief').parentElement.dataset.status = task?.status ?? 0;
  }
  window.PiArmWorkspace = { refresh, arrival, confirm, dismiss, warn, collapseModel, deg };
})();
