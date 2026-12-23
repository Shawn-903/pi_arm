// 预紧参数只用于生成一次单电机恒力矩请求。编辑、恢复设置时不发电机指令。
const pretensionPanel = (() => {
  const panel = document.getElementById("pretensionPanel");
  const table = document.getElementById("pretensionRows");
  const status = document.getElementById("pretensionStorage");
  let storageKey = null;
  let rows = [];

  function report(message, failed = false) {
    status.textContent = message;
    status.classList.toggle("status-error", failed);
  }

  function save() {
    try {
      const settings = Object.fromEntries(rows.map(row => [row.motorId, row.settings()]));
      localStorage.setItem(storageKey, JSON.stringify(settings));
      report("已保存到此浏览器");
    } catch {
      report("浏览器无法保存，当前设置仅本页有效", true);
    }
  }

  function makeRow({ joint, motor_id: motorId, radii_mm: radii }, saved = {}) {
    const row = document.getElementById("pretensionRow").content.firstElementChild.cloneNode(true);
    row.dataset.pretensionMotor = motorId;
    row.querySelector("th strong").textContent = `J${joint}`;
    row.querySelector("th span").textContent = `CAN ${motorId}`;
    function field(name, label) {
      const element = row.querySelector(`[data-field="${name}"]`);
      element.setAttribute("aria-label", `J${joint} CAN ${motorId} ${label}`);
      return element;
    }
    const direction = field("direction", "预紧方向");
    const amount = field("amount", "预紧默认值");
    const unit = field("unit", "预紧单位");
    const branch = field("branch", "受力绳槽半径 (mm)");
    const enable = field("enable", "使能电机");
    const hold = field("hold", "按住预紧");
    const radiusText = row.querySelector('[data-field="radiusText"]');
    const target = row.querySelector('[data-field="target"]');
    branch.add(new Option("选绳槽", ""));
    radii.forEach((radius, i) => branch.add(new Option(`${i === 0 ? "A" : "B"} · ${radius}`, String(i))));
    direction.value = saved.direction ?? "";
    unit.value = saved.unit === "N·m" ? "N·m" : "N";
    branch.value = saved.branch ?? "";
    if (Number.isFinite(saved.amount)) amount.valueAsNumber = saved.amount;

    function settings() {
      return { direction: direction.value, unit: unit.value, branch: branch.value, amount: amount.valueAsNumber };
    }

    function torque() {
      const value = amount.valueAsNumber;
      const radius = radii.length === 1 ? radii[0] : radii[branch.value];
      const magnitude = unit.value === "N" ? value * radius / 1000 : value;
      return value > 0 ? Number(direction.value) * magnitude : NaN;
    }

    row.addEventListener("input", event => {
      // Switching units must never reinterpret a force as the same number of N·m.
      if (event.target === unit) amount.value = "";
      save();
      refreshControlGate();
    });
    enable.addEventListener("click", () => {
      if (enable.disabled) return;
      document.getElementById("testMotorId").value = String(motorId);
      sendCommand("enable_motor", { motor_id: motorId });
    });
    bindTorqueButton(hold, () => ({ motorId, nm: torque() }));
    table.append(row);

    function refresh(info, ready, locked) {
      const index = lastState.motor_ids.indexOf(motorId);
      const enabled = lastState.motor_enabled[index] === true;
      const force = unit.value === "N";
      branch.hidden = !force || radii.length === 1;
      radiusText.textContent = !force ? "—" : radii.length === 1 ? String(radii[0]) : "";
      for (const element of [direction, amount, unit, branch]) element.disabled = locked;
      enable.disabled = locked || !ready || enabled || index < 0;
      enable.textContent = enabled ? "已使能" : "使能";
      const nm = torque();
      const step = info.nm_per_amp[index] * info.amps_per_count;
      const peak = info.peak_nm[index];
      const valid = Number.isFinite(nm) && step > 0 && Math.abs(nm) >= step && Math.abs(nm) <= peak;
      const pulse = valid && Math.abs(nm) > info.rated_nm[index];
      const held = hold === torquePress?.button;
      hold.disabled = !held && (locked || !ready || !enabled || !valid);
      row.classList.toggle("is-held", held);
      const nonPositive = amount.valueAsNumber <= 0;
      target.classList.toggle("status-error", nonPositive || (!valid && Number.isFinite(nm) && nm !== 0));
      target.classList.toggle("status-warn", pulse);
      target.textContent = nonPositive ? "请填正数" : !Number.isFinite(nm) || !nm ? "—" :
        !valid ? `范围 ${Math.ceil(step * 1000) / 1000}–${peak}` :
        `${nm > 0 ? "+" : ""}${nm.toFixed(3)}${pulse ? " · 1 秒" : ""}`;
    }
    return { motorId, settings, refresh };
  }

  function refresh(info, ready, locked) {
    panel.hidden = info.drums?.length !== MOTOR_COUNT;
    if (panel.hidden) return;
    // Bind settings to the connected controller and physical cable layout, never the editable URL.
    const key = "pi-arm.pretension.v1." + JSON.stringify([
      ws.url, lastState.hardware_type, lastState.can_interface, info.drums,
    ]);
    if (storageKey !== key) {
      storageKey = key;
      let settings = {};
      try {
        const data = localStorage.getItem(key);
        if (data) settings = JSON.parse(data) ?? {};
        report(data ? "已加载此浏览器的设置" : "修改后自动保存到此浏览器");
      } catch {
        report("无法读取预紧设置，请重新填写", true);
      }
      table.replaceChildren();
      rows = info.drums.map(drum => makeRow(drum, settings[drum.motor_id] ?? {}));
    }
    for (const row of rows) row.refresh(info, ready, locked);
  }
  return { refresh };
})();
