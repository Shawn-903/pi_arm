/* Presentation only. All motion commands remain in control.js and the ROS gate. */
(() => {
  const titles = {
    workbench: "机械臂示教",
    points: "点位管理",
    records: "运行记录",
    programs: "在线编程",
    diagnostics: "开发诊断",
    commissioning: "力矩与方向",
  };
  const role = document.getElementById("viewRole");
  const names = [
    "joint_01",
    "joint_02",
    "joint_04",
    "joint_05",
    "joint_06",
    "joint_09",
  ];
  const overview = document.getElementById("jointOverview");
  overview.innerHTML = names
    .map(
      (name, i) =>
        `<article class="joint-tile unavailable" data-overview-axis="${i}"><header><strong>J${i + 1}</strong><span>等待模型限位</span></header><div class="joint-value"><span>--</span><small>°</small></div><div class="angle-track" aria-hidden="true"><span></span></div></article>`,
    )
    .join("");
  function showView(view) {
    if (!(view in titles)) return;
    window.PiArmWorkspace.dismiss();
    window.PiArmWorkspace.collapseModel();
    if (view !== 'points') window.PiArmTeaching?.closeEditor?.();
    if (document.body.dataset.view !== view) window.scrollTo(0, 0);
    window.PiArmViewer?.setView(view);
    if (
      ["diagnostics"].includes(view) &&
      role.value !== "developer"
    ) {
      role.value = "developer";
      updateRole();
    }
    document.body.dataset.view = view;
    document.getElementById("pageTitle").textContent = titles[view];
    document
      .querySelectorAll("[data-view-panel]")
      .forEach((el) => (el.hidden = el.dataset.viewPanel !== view));
    document.querySelectorAll("[data-view-target]").forEach((el) => {
      const active = el.dataset.viewTarget === view;
      el.classList.toggle("active", active);
      if (active) el.setAttribute("aria-current", "page");
      else el.removeAttribute("aria-current");
    });
  }
  function updateRole() {
    document.body.dataset.role = role.value;
    document
      .querySelectorAll("[data-developer]")
      .forEach((el) => (el.hidden = role.value !== "developer"));
    if (
      role.value !== "developer" &&
      ["diagnostics"].includes(document.body.dataset.view)
    )
      showView("workbench");
  }
  role.addEventListener("change", updateRole);
  document.querySelectorAll("[data-view-target]").forEach((el) => {
    el.title = titles[el.dataset.viewTarget];
    el.setAttribute("aria-label", titles[el.dataset.viewTarget]);
    el.addEventListener("click", () => showView(el.dataset.viewTarget));
  });
  document
    .getElementById("inspectNotice")
    .addEventListener("click", () => showView("diagnostics"));
  document
    .getElementById("clearLog")
    .addEventListener("click", () =>
      document.getElementById("commandLog").replaceChildren(),
    );
  const text = (id, value) => {
    const el = document.getElementById(id);
    if (el.textContent !== value) el.textContent = value;
  };
  const manual = document.getElementById("manualNotice");
  const dismiss = document.getElementById("dismissManual");
  let dismissedRun, pendingError;
  function showManual(message = "") {
    text("manualNotice", message);
    manual.title = message;
    manual.hidden = dismiss.hidden = !message;
  }
  dismiss.onclick = () => {
    dismissedRun = lastState?.execution?.run_id;
    pendingError = null;
    showManual();
  };
  function stepResult(error = "") {
    pendingError = error ? { message: error, run: lastState?.execution?.run_id } : null;
    if (error) showManual("步进请求未完成 · " + error);
    else showManual();
  }
  function refreshManual(state, fresh, urgent) {
    const run = state?.execution;
    if (!fresh || (pendingError && pendingError.run !== run?.run_id)) pendingError = null;
    if (!fresh || urgent || run?.stop_unconfirmed) return showManual();
    if (run?.mode === "manual" && run.run_id && ["FAILED", "INTERRUPTED"].includes(run.status)) {
      pendingError = null;
      if (dismissedRun === run.run_id) return showManual();
      const label = run.name === "有限步进" ? "步进" : "单次运动";
      const result = run.status === "FAILED" ? "失败" : "中断";
      return showManual(`上次${label}${result}${run.message ? " · " + run.message : ""}`);
    }
    showManual(pendingError ? "步进请求未完成 · " + pendingError.message : "");
  }
  function settlingHint(state) {
    const names = [];
    state.in_motion?.forEach((moving, i) => { if (moving) names.push("J" + (i + 1)); });
    state.motor_in_motion?.forEach((moving, i) => {
      if (moving) names.push("CAN " + (state.motor_ids?.[i] ?? i + 1));
    });
    return names.length ? `正在核验停稳，${names.join("、")} 仍有运动反馈。` :
      "正在核验停稳，等待连续反馈。";
  }
  const number = (value) => typeof value === "number" && Number.isFinite(value);
  // 仅用于打包姿态的提示，原始反馈和控制器限位保持不变。
  const packingWarningMarginDeg = 0.02;
  function isPackingLimitNoise(state) {
    if (state.kinematics_error?.code !== "JOINT_COMMAND_LIMIT_WARNING" ||
        state.robot_state !== "READY" || state.any_in_motion || state.any_error ||
        state.motor_fresh?.length !== 6 || !state.motor_fresh.every(Boolean)) return false;
    const packing = state.preset_poses?.packing?.target_joint_angles_deg;
    const angles = state.current_joint_angles;
    const model = state.model;
    if (packing?.length !== 6 || angles?.length !== 6 ||
        !number(model?.hold_tolerance_deg)) return false;
    // 驱动只上报首个越界轴，其他轴的较大偏差也要保留提示。
    return angles.every((q, i) => {
      const bounds = model.joints?.[i]?.limits_deg;
      return number(q) && number(packing[i]) &&
        Math.abs(q - packing[i]) <= model.hold_tolerance_deg &&
        bounds?.length === 2 && bounds.every(number) && bounds[0] < bounds[1] &&
        q >= bounds[0] - packingWarningMarginDeg && q <= bounds[1] + packingWarningMarginDeg;
    });
  }
  function refresh(state, { fresh, permitted, connectionState, occupied, launching, stopping }) {
    fresh = Boolean(fresh && state?.state_available !== false);
    const connected = connectionState === "connected";
    const valid = Boolean(fresh && state?.kinematics_valid);
    const mode = !fresh
      ? connected
        ? "等待状态"
        : "未连接"
      : state.read_only
        ? "只读排查"
        : state.commissioning
          ? "方向测试"
          : state.hardware_type === "mock"
            ? "模拟运行 · MOCK"
            : "实机控制 · CAN";
    text("consoleMode", mode);
    const states = {
      READY: "就绪",
      DISABLED: "未使能",
      MOVING: "运动中",
      RUNNING: "运行中",
      DISCONNECTED: "反馈断开",
      BUSY: "执行中",
      FAULT: "故障",
      ERROR: "故障",
      ESTOP: "停止锁定",
    };
    const settling = fresh && state.robot_state === "RUNNING" && state.task?.status !== 1 &&
      !occupied && !stopping && !launching;
    text(
      "consoleRobotState",
      settling ? "核验停稳" : fresh
        ? (state.robot_state === "READY" && state.motor_enabled?.length === 6 && state.motor_enabled.every(Boolean)
            ? "就绪 · 已使能" : states[state.robot_state] || state.robot_state || "未知")
        : "等待反馈",
    );
    text(
      "consoleFreshness",
      fresh
        ? state.motor_fresh?.length === 6 &&
          state.motor_fresh.every((value) => value === true)
          ? "六轴在线"
          : "检查轴反馈"
        : connected
          ? "等待 / 已过期"
          : "暂无数据",
    );
    const fault = Boolean(
      fresh &&
        (state.any_error || state.hold_error ||
          !state.kinematics_valid ||
          state.motion_stop_failed || state.execution?.stop_unconfirmed),
    );
    const packingNoise = valid && !fault && isPackingLimitNoise(state);
    window.PiArmViewer?.refresh(state, { fresh, connectionState, packingNoise });
    const problem = fresh && !packingNoise &&
      state.kinematics_error?.code && state.kinematics_error.code !== "NONE";
    const notice = document.getElementById("operatorNotice");
    notice.className =
      "notice " +
      (fault ? "error" : problem ? "warn" : permitted ? "ready" : "");
    let hint;
    if (!connected) {
      hint = "连接机械臂后查看状态；使能并就绪后可发送运动。";
    } else if (!fresh) {
      hint = "状态未更新，已禁止新运动。请检查连接和后端服务。";
    } else if (state.motion_stop_failed || state.execution?.stop_unconfirmed || (!state.kinematics_valid && problem)) {
      hint = stopRecoveryHint(state);
    } else if (state.motion_stop_pending || state.execution?.status === "STOPPING") {
      hint = "正在核验停止，请等待电机反馈。";
    } else if (state.hold_error) {
      hint = `保持异常，已禁止下一步。原因为 ${state.hold_error}`;
    } else if (state.any_error || state.robot_state === "FAULT") {
      hint = "机械臂报告故障，请查看诊断中的电机状态和故障码。";
    } else if (state.read_only) {
      hint = "只读排查模式，可以查看反馈和导出诊断。";
    } else if (state.commissioning) {
      hint = "方向测试模式，请打开「力矩与方向」。";
    } else if (state.torque?.active) {
      hint = "力矩输出中，松开按钮可撤力。";
    } else if (state.robot_state === "DISABLED" && state.kinematics_valid &&
      state.motor_fresh?.length === 6 && state.motor_fresh.every(Boolean) && state.motor_enabled?.includes(false)) {
      hint = "核对实物姿态后点“使能”，显示“就绪”时可发送新的运动。";
    } else if (problem) {
      hint = `${state.kinematics_error.code === "JOINT_COMMAND_LIMIT_WARNING" ? "反馈在容差范围内，运动目标仍须满足标准限位。" : "运动学反馈异常，请查看诊断。"} ${state.kinematics_error.code}`;
    } else if (state.teaching_active) {
      hint = "拖拽示教中，电机保持力已释放。请支撑机械臂。";
    } else if (stopping) {
      hint = "停止请求已发送，等待控制器核验。";
    } else if (launching) {
      hint = "正在等待控制器受理。";
    } else if (occupied) {
      const action = {PAUSED:"已暂停", PAUSING:"本步到位后暂停", STOPPING:"正在停止"}[state.execution.status] ||
        (state.execution.phase === "wait" ? "正在等待" : "执行中");
      hint = `${state.execution.name || "当前任务"}${action}，控制权已占用。`;
    } else if (permitted) {
      hint = "机械臂已就绪，可以发送新运动。";
    } else if (state.task?.status === 1) {
      hint = "任务执行中。新的运动请求已锁定，可随时请求停止。";
    } else if (settling) {
      hint = settlingHint(state);
    } else if (state.motor_fresh?.some(value => !value)) {
      hint = "部分电机的反馈已过期，请查看诊断。";
    } else if (state.robot_state === "READY" && state.control_permitted) {
      hint = "请求已提交，等待本次运动结果。";
    } else {
      hint = state.calibrated === false ? "标定无效，请查看诊断。" : "等待控制器允许新运动。";
    }
    text("operatorHint", hint);
    refreshManual(state, fresh, fault || stopping || occupied || launching || state?.task?.status === 1);
    window.PiArmWorkspace.arrival(state, fresh);
    text(
      "consoleCalibration",
      fresh ? state.calibration_id || "未加载" : "等待新鲜状态",
    );
    text(
      "overviewState",
      valid ? "实时关节反馈 · 绳索模型反解" : "角度不可用 · 等待有效反馈",
    );
    text(
      "lastFeedbackTime",
      fresh ? "状态更新 " + new Date(lastStateAt).toLocaleTimeString() : "暂无新鲜反馈",
    );
    document.querySelectorAll("[data-overview-axis]").forEach((el) => {
      const i = Number(el.dataset.overviewAxis),
        q = state?.current_joint_angles?.[i];
      const bounds = state?.model?.joints?.[i]?.limits_deg;
      const bounded = bounds?.length === 2 && bounds.every(Number.isFinite) && bounds[0] < bounds[1];
      if (bounded) {
        el.querySelector('header>span').textContent = `${bounds[0].toFixed(1)}～${bounds[1].toFixed(1)}°`;
        el.title = state.model.joints[i].name;
        for (const prefix of ['target', 'multiJoint']) {
          const input = document.getElementById(prefix+(i+1));
          if (input) { input.min = bounds[0]; input.max = bounds[1]; }
        }
      }
      const usable = valid && number(q);
      el.classList.toggle("unavailable", !usable);
      const roundoff = state?.model?.joint_roundoff_deg || 0;
      el.classList.toggle("warn", usable && bounded && !packingNoise &&
        (q < bounds[0] - roundoff || q > bounds[1] + roundoff));
      el.querySelector(".joint-value>span").textContent = usable
        ? window.PiArmWorkspace.deg(q)
        : "--";
      el.querySelector(".angle-track>span").style.left = usable && bounded
        ? `${Math.max(0, Math.min(100, 100 * (q - bounds[0]) / (bounds[1] - bounds[0])))}%`
        : "50%";
    });
    const task = fresh ? state.task : null;
    const status = task?.status || 0;
    const badge = document.getElementById("taskBadge");
    badge.textContent = !fresh
      ? "未连接"
      : { 0: "待机", 1: "执行中", 2: "已完成", 3: "已取消", 4: "失败" }[
          status
        ] || "待机";
    badge.className =
      "pill " + (status === 4 ? "error" : status === 2 ? "success" : "");
    text(
      "taskSummary",
      !fresh
        ? "等待实时任务反馈"
        : task?.task_id
          ? `#${task.task_id} · ${task.command || "运动任务"}`
          : "暂无运动任务",
    );
    text("taskCaption", task?.message || "以控制器最终结果为准");
    const arrivalLabels = {
      planning: "规划中",
      tracking: "跟随中",
      settling: "终点收敛中",
      verifying_after_stop: "停止后核验",
      verifying_hold: "位置保持核验",
      reached: "到位已核验",
      not_reached: "未到位",
      canceled: "已取消",
      failed: "任务失败",
    };
    text(
      "arrivalSummary",
      fresh && task?.arrival_state
        ? `到位状态：${arrivalLabels[task.arrival_state] || task.arrival_state} · 容差 ±${Number(task.goal_tolerance_deg).toFixed(2)}°`
        : "到位状态：尚未验证",
    );
    const arrivalErrors = document.getElementById("arrivalErrors");
    arrivalErrors.replaceChildren();
    if (fresh && task?.target_joint_angles_deg?.length === 6) {
      task.target_joint_angles_deg.forEach((target, i) => {
        const error = task.error_joint_angles_deg?.[i];
        const row = document.createElement("div");
        row.className =
          number(error) && Math.abs(error) > task.goal_tolerance_deg
            ? "status-error"
            : "";
        row.textContent = `J${i + 1} 目标 ${number(target) ? target.toFixed(2) : "--"}° · 末次核验误差 ${number(error) ? error.toFixed(3) : "--"}°`;
        arrivalErrors.appendChild(row);
      });
    }
    const progress = number(task?.progress)
      ? Math.max(0, Math.min(100, task.progress * 100))
      : 0;
    document
      .getElementById("taskProgress")
      .setAttribute("aria-valuenow", String(progress));
    document.querySelector("#taskProgress>span").style.width = progress + "%";
    document.getElementById("commissioningUnavailable").hidden = Boolean(
      fresh && (state.commissioning || state.torque),
    );
    // 反馈过期或断连时，将实时数值清为占位符。
    if (!fresh) {
      document
        .querySelectorAll(
          '[data-status-row] [data-field="angle"],[data-status-row] [data-field="speed"]',
        )
        .forEach((el) => (el.textContent = "--"));
      ["endX", "endY", "endZ", "endRx", "endRy", "endRz"].forEach(
        (id) => (document.getElementById(id).value = "--"),
      );
    }
  }
  window.PiArmConsole = { refresh, showView, stepResult };
})();
