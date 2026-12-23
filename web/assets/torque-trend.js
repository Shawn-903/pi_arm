// Display only. The control page supplies the same readings as its numeric indicators.
window.PiArmTorqueTrend = (() => {
  const panel = document.getElementById("torqueTrend");
  const status = document.getElementById("trendStatus");
  const duration = document.getElementById("trendWindow");
  const freeze = document.getElementById("trendFreeze");
  const charts = [
    { canvas: document.getElementById("trendCurrent"), label: document.getElementById("trendAmps"), key: "amps" },
    { canvas: document.getElementById("trendTorque"), label: document.getElementById("trendNm"), key: "nm" },
  ];
  const gapMs = 500;
  const left = 43, right = 12;
  let motor, source, lastAt, frame, cursor;
  let samples = [], snapshot = null;

  function redraw() {
    if (!frame) frame = requestAnimationFrame(render);
  }

  function reset() {
    if (motor === undefined) return;
    samples = [];
    snapshot = null;
    motor = source = lastAt = cursor = undefined;
    redraw();
  }

  function sample(id, controller, receivedAt, measured, factor) {
    if (motor !== id || source !== controller || receivedAt < lastAt) reset();
    motor = id;
    source = controller;
    const valid = Number.isFinite(measured) && Number.isFinite(factor) && factor > 0;
    // UI events also refresh the controls. Don't resample the last state on each event.
    if (receivedAt === lastAt && valid) return;
    lastAt = receivedAt;
    const t = valid ? receivedAt : Date.now();
    samples.push(valid ? { t, amps: measured, nm: measured * factor } : { t });
    while (samples[0].t < t - 60000 || samples.length > 6100) samples.shift();
    if (!snapshot) redraw();
  }

  function limit(peak) {
    const span = Math.max(0.01, peak * 1.08);
    const base = 10 ** Math.floor(Math.log10(span));
    return base * [1, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10].find(step => step * base >= span);
  }

  function render() {
    frame = null;
    const data = snapshot ?? samples;
    const end = data.at(-1);
    const width = charts[0].canvas.clientWidth;
    if (width <= left + right) return;
    const seconds = Number(duration.value);
    const range = seconds * 1000;
    const start = (end?.t ?? 0) - range;
    const visible = data.filter(point => point.t >= start);
    const points = visible.filter(point => point.amps !== undefined);
    const x = t => left + (t - start) / range * (width - left - right);
    const time = start + cursor * range;
    let focus;
    for (const point of points) {
      const distance = Math.abs(point.t - time);
      if (distance < gapMs / 2 && (!focus || distance < Math.abs(focus.t - time))) focus = point;
    }
    const mode = snapshot ? "曲线已冻结" : end?.amps === undefined ? "等待反馈" : "实时反馈";
    status.textContent = motor ? `CAN ${motor} · ${mode}` : mode;
    freeze.disabled = !points.length && !snapshot;
    freeze.textContent = snapshot ? "恢复实时" : "冻结曲线";
    freeze.setAttribute("aria-pressed", String(Boolean(snapshot)));
    for (const { canvas, label, key } of charts) {
      const values = points.map(point => point[key]);
      const min = Math.min(...values), max = Math.max(...values);
      label.textContent = focus
        ? `${((focus.t - end.t) / 1000).toFixed(2)} s · ${focus[key].toFixed(3)}`
        : points.length ? `最小 ${min.toFixed(3)}　最大 ${max.toFixed(3)}` : "—";
      const bound = limit(points.length ? Math.max(Math.abs(min), Math.abs(max)) : 0.1);
      const axis = key === "nm";
      const height = canvas.clientHeight;
      const plotHeight = height - (axis ? 19 : 0);
      const y = value => plotHeight / 2 - value / bound * (plotHeight / 2 - 7);
      const ctx = canvas.getContext("2d");
      const scale = window.devicePixelRatio || 1;
      if (canvas.width !== Math.round(width * scale) || canvas.height !== Math.round(height * scale)) {
        canvas.width = Math.round(width * scale);
        canvas.height = Math.round(height * scale);
      }
      ctx.setTransform(scale, 0, 0, scale, 0, 0);
      ctx.clearRect(0, 0, width, height);
      ctx.font = "11px system-ui, sans-serif";
      ctx.fillStyle = "#526580";
      ctx.textBaseline = "middle";
      ctx.textAlign = "right";
      for (const tick of [bound, 0, -bound]) {
        ctx.fillText(String(Number(tick.toFixed(3))), left - 7, y(tick));
        ctx.fillStyle = tick ? "#e6ecf5" : "#b7c8dd";
        ctx.fillRect(left, y(tick), width - left - right, 1);
        ctx.fillStyle = "#526580";
      }
      ctx.textAlign = "center";
      const divisions = width < 340 ? 2 : 5;
      for (let i = 0; i <= divisions; i++) {
        const offset = seconds * (i / divisions - 1);
        const px = x(start + range * i / divisions);
        ctx.fillStyle = "#e6ecf5";
        ctx.fillRect(px, y(bound), 1, plotHeight - 14);
        ctx.fillStyle = "#526580";
        if (axis) ctx.fillText(`${Math.round(offset)} s`, px, plotHeight + 9);
      }
      ctx.fillStyle = ctx.strokeStyle = getComputedStyle(canvas).getPropertyValue("--trace");
      ctx.lineWidth = 1.7;
      ctx.lineJoin = "round";
      ctx.beginPath();
      let prev;
      for (const point of visible) {
        if (point[key] !== undefined) {
          if (prev?.[key] === undefined || point.t - prev.t > gapMs) {
            ctx.moveTo(x(point.t), y(point[key]));
            ctx.fillRect(x(point.t) - 1, y(point[key]) - 1, 2, 2);
          } else {
            ctx.lineTo(x(point.t), y(point[key]));
          }
        }
        prev = point;
      }
      ctx.stroke();
      if (focus) ctx.fillRect(x(focus.t), 0, 1, plotHeight);
      const dot = focus ?? end;
      if (dot?.[key] !== undefined) {
        ctx.beginPath();
        ctx.arc(x(dot.t), y(dot[key]), 3, 0, Math.PI * 2);
        ctx.fill();
      }
    }
  }

  for (const { canvas } of charts) {
    canvas.addEventListener("pointermove", event => {
      cursor = (event.offsetX - left) / (canvas.clientWidth - left - right);
      redraw();
    });
    canvas.addEventListener("pointerleave", () => {
      cursor = undefined;
      redraw();
    });
  }
  freeze.addEventListener("click", () => {
    snapshot = snapshot ? null : samples.slice();
    redraw();
  });
  duration.addEventListener("change", redraw);
  new ResizeObserver(redraw).observe(panel);
  panel.hidden = false;
  return { sample, reset };
})();
