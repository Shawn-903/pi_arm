// Diagnostic rendering and export share the control page's state and formatters.
function stopRecoveryHint(state) {
  const missing = state.motor_ids?.filter((_, i) => state.motor_fresh?.[i] !== true);
  if (missing?.length) {
    const wait = `等待 CAN ${missing.join("、")} 恢复反馈`;
    return state.motion_stop_failed ? `${wait}后，点击“停止运动”重试停止。` : `${wait}，再点“停止运动”。`;
  }
  const { code, axis } = state.kinematics_error || {};
  if (!state.kinematics_valid && state.motor_fresh?.length === 6 && state.motor_fresh.every(Boolean)) {
    const reason = {
      OUTPUT_POSITION_LIMIT: `CAN ${axis} 输出轴反馈超限`,
      JOINT_POSITION_LIMIT: `J${axis} 关节反馈超限`,
      REBOOT_REFERENCE_UNVERIFIED: "上电后的位置参考待核对",
      CALIBRATION_INVALID: "软件零点无效",
      ASIN_DOMAIN: "绳索反馈超出关节换算范围",
    }[code];
    if (reason) return `${reason}。请核对实物姿态和位置参考。参考已变时，将整臂按打包标记支撑好，重新采集软件零点。`;
    return "请查看运动学诊断，恢复有效的关节反馈后再确认停止。";
  }
  return "六轴反馈恢复并稳定后，点“停止运动”确认当前状态。";
}

let feedbackHistory;
function buildFeedbackHistory() {
  const board = document.createElement('div');
  board.id = 'feedbackMatrix';
  document.getElementById('diagnosticSummary').before(board);
  const rows = motorIds.map(id => {
    const el = document.createElement('article');
    el.innerHTML = `<strong>CAN ${id}</strong><span></span><canvas width="240" height="62" aria-label="最近六十帧反馈年龄"></canvas><small></small>`;
    board.append(el);
    return {el, data:[], ctx:el.querySelector('canvas').getContext('2d')};
  });
  let previous, controller;
  return (state, fresh) => {
    if (previous===state && fresh) return;
    previous = state;
    if (!fresh || state?.controller_instance_id !== controller) rows.forEach(r=>r.data.length=0);
    controller = state?.controller_instance_id;
    rows.forEach(({el, data, ctx},i)=>{
      const j=state?.motor_ids?.indexOf(i+1);
      const age=state?.motor_ages_sec?.[j];
      const ok=fresh && state.motor_fresh?.[j] && Number.isFinite(age);
      const code=state?.motor_error_codes?.[j];
      const cause=!ok?'反馈过期':code?'电机错误 '+code:!state.kinematics_valid?'位置解算异常':
        state.motor_in_motion?.[j]?'运动中':state.motor_enabled?.[j]?'已使能':'未使能';
      el.dataset.problem=String(!ok || Boolean(code) || !state?.kinematics_valid);
      el.querySelector('span').textContent=fresh?cause:'等待反馈';
      if (fresh) data.push(ok ? age*1000 : null);
      if (data.length>60) data.shift();
      const range=Math.max(100,...data);
      el.querySelector('small').textContent=ok ? `反馈 ${Math.round(age*1000)} ms · 峰值 ${Math.round(Math.max(...data))} ms` : '反馈不可用';
      ctx.clearRect(0,0,240,62);
      ctx.strokeStyle='#147c99';
      ctx.lineWidth=2;
      ctx.beginPath();
      data.forEach((v,k)=>{
        if(v===null) return;
        ctx[data[k-1]==null?'moveTo':'lineTo'](k*4,60-57*v/range);
      });
      ctx.stroke();
    });
  };
}
function updateDiagnostics(state, fresh) {
  feedbackHistory ??= buildFeedbackHistory();
  feedbackHistory(state,fresh);
  const summary = document.getElementById("diagnosticSummary");
  if (!state) {
    summary.textContent =
      "尚未收到状态。网页连接与机械臂运动许可相互独立，硬件故障时仍可连接查看。";
  } else {
    const reasons = [];
    if (!fresh) reasons.push("网页状态已过期，以下为最后收到的快照");
    if (!state.state_available)
      reasons.push("未收到新的硬件状态：检查监控进程、CAN 接口和启动终端日志");
    if (state.read_only)
      reasons.push("只读排查模式：控制服务关闭，故障不影响查看反馈");
    if (state.state_available) {
      if (state.motion_stop_pending)
        reasons.push("正在等待电机停止确认，暂不允许新运动");
      if (state.motion_stop_failed)
        reasons.push(`停止未确认。${stopRecoveryHint(state)}`);
      if (!state.hardware_connected) reasons.push("硬件连接异常");
      if (!state.calibrated)
        reasons.push("标定无效：仍可查看原始电机反馈，模型角可能不可用");
      if (!state.kinematics_valid)
        reasons.push("运动学无效：关节角和末端姿态不作为有效反馈显示");
      if (
        state.kinematics_valid &&
        state.kinematics_error?.code === "JOINT_COMMAND_LIMIT_WARNING"
      ) {
        reasons.push(
          "反馈角超过运动指令限位，仍在解算容差内；显示原始反解角度，目标与运动路径仍受指令限位约束",
        );
      }
      const staleIds =
        state.motor_ids?.filter((id, i) => state.motor_fresh?.[i] !== true) ||
        [];
      if (staleIds.length)
        reasons.push(`反馈缺失或过期的 CAN ID：${staleIds.join(", ")}`);
      if (!state.control_permitted)
        reasons.push(
          state.commissioning
            ? "普通控制关闭；独立电机/关节点动权限见测试区"
            : "硬件未授予运动许可",
        );
    }
    const error = state.kinematics_error || {};
    summary.textContent = [
      `后端：${state.hardware_type} ${state.can_interface || ""} / ${state.read_only ? "只读排查" : state.commissioning ? "方向测试" : "控制模式"} / 状态：${state.robot_state}`,
      `驱动：${state.driver_mode || "--"} / 标定有效：${boolText(state.calibrated)} / 运动学有效：${boolText(state.kinematics_valid)} / 控制许可：${boolText(state.control_permitted)}`,
      `标定 ID：${state.calibration_id || "--"}`,
      `运动学诊断：${error.code || "--"} / 轴序号：${error.axis ?? "--"} / 值：${error.value ?? "--"}`,
      error.message || "",
      state.diagnostic || "",
      ...reasons,
    ]
      .filter(Boolean)
      .join("\n");
  }
  motorIds.forEach((id) => {
    const index = state?.motor_ids?.indexOf(id) ?? -1;
    const row = document.querySelector(`[data-coordinate-row="${id}"]`);
    [
      "raw_protocol_positions_deg",
      "raw_output_positions_rad",
      "software_output_offsets_rad",
      "model_output_positions_rad",
      "motor_error_codes",
      "motor_ages_sec",
    ].forEach((field) => {
      row.querySelector(`[data-coordinate="${field}"]`).textContent =
        formatNumber(
          state?.[field]?.[index],
          field === "motor_error_codes" ? 0 : 9,
        );
    });
    const valid = fresh && state?.motor_fresh?.[index] === true;
    row.querySelector("[data-coordinate='fresh']").textContent = valid
      ? "是"
      : "缺失/过期";
    row.querySelector("[data-coordinate='fresh']").className = valid
      ? "status-ok"
      : "status-error";
  });
}

function exportDiagnostics() {
  if (!lastState) return;
  const snapshot = {
    captured_at: new Date(lastStateAt).toISOString(),
    exported_at: new Date().toISOString(),
    state_age_ms: Date.now() - lastStateAt,
    websocket_url: els.wsUrl.value,
    state: lastState,
    axis_tests: axisTestRecords,
  };
  const url = URL.createObjectURL(
    new Blob([JSON.stringify(snapshot, null, 2)], { type: "application/json" }),
  );
  const link = document.createElement("a");
  link.href = url;
  link.download = `pi-arm-diagnostic-${Date.now()}.json`;
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
