/* 步骤编辑与服务端执行状态。 */
(() => {
  const $ = id => document.getElementById(id);
  const rpc = (cmd, params = {}) => window.PiArmControl.request(cmd, params);
  const terminal = new Set(['SUCCEEDED', 'CANCELED', 'FAILED', 'INTERRUPTED']);
  let state = null,
    gate = {},
    programs = [],
    points = [],
    runSnapshot = null,
    snapshotRequest = '',
    retrySnapshotAt = 0,
    renderedRun = '';
  let program = {
      schema_version: 2,
      name: '新程序',
      steps: []
    },
    revision = 0;
  const nav = document.createElement('button');
  nav.className = 'nav-item';
  nav.dataset.viewTarget = 'programs';
  nav.innerHTML = '<span class="nav-icon" aria-hidden="true">▤</span>在线编程';
  nav.title = '在线编程';
  nav.setAttribute('aria-label', '在线编程');
  document.querySelector('[data-view-target="workbench"]').after(nav);
  nav.addEventListener('click', () => window.PiArmConsole.showView('programs'));
  const panel = document.createElement('section');
  panel.className = 'view-panel';
  panel.dataset.viewPanel = 'programs';
  panel.hidden = true;
  panel.innerHTML = `<div id="programRunning" class="card" hidden></div>
    <div class="card program-editor">
      <div class="program-filebar">
        <select id="programSelect" aria-label="已保存程序"><option value="">已保存程序</option></select>
        <button id="programRefresh">刷新</button><button id="programLoad">打开</button>
        <button id="programNew">新建</button><button id="programSave">保存</button><button id="programDelete">删除</button>
        <label class="file-label">导入 JSON<input id="programImport" type="file" accept=".json,application/json" aria-label="导入程序"></label>
        <button id="programExport">导出 JSON</button>
      </div>
      <div class="program-titlebar"><label>程序<input id="programName" maxlength="80" value="新程序"></label><span id="programStepCount">0 个步骤</span></div>
      <div class="edit-actions">
      <button id="undoEdit" disabled>撤销</button><button id="copySteps">复制步骤</button>
      <button id="deleteSteps">删除选中</button><span id="editSelection">按住 Ctrl 多选同层步骤</span>
    </div>
    <div class="program-studio">
        <aside class="instruction-palette" aria-label="添加指令"><h3>指令</h3>
          <button data-program-add="move">＋ 关节直接运动</button><button data-program-add="movej">＋ MoveJ</button>
          <button data-program-add="movel">＋ MoveL</button>
          <button data-program-add="joint_relative">＋ 关节相对运动</button>
          <button data-program-add="joint_absolute">＋ 单关节绝对运动</button>
          <button data-program-add="joint_sweep">＋ 等间距往返</button>
          <button id="programAdd">＋ 等待</button>
          <button data-program-add="repeat">＋ 有限循环</button><p>点击添加指令，再选择步骤编辑参数。</p>
        </aside>
        <div id="programSteps"><div id="programOutline" class="program-outline" aria-label="程序步骤"></div>
          <section id="programInspector" class="program-inspector" aria-label="步骤参数"></section></div>
      </div>
      <div class="program-runbar"><button class="btn-primary" id="programStart">▶ 启动程序</button><button id="programValidate">校验程序</button>
        <p>相对运动和往返在执行到该步时取起点。网页断开后程序继续执行。</p></div>
      <p id="programStatus" role="status">从左侧添加指令，或打开已保存的程序。</p>
    </div>`;
  document.querySelector('[data-view-panel="points"]').after(panel);
  const execution = document.createElement('section');
  execution.className = 'execution-bar';
  execution.innerHTML = `<div><strong id="executionName">无程序或脚本运行</strong><span id="executionDetail"></span></div>
    <div><button id="executionPause" disabled>暂停</button><button id="executionResume" disabled>继续</button>
    <button id="executionStop" class="btn-red">停止</button></div>`;
  $('viewContent').before(execution);
  const progress = document.createElement('progress');
  progress.setAttribute('aria-label','已完成步骤');
  execution.firstChild.append(progress);
  let lastRun, timing, timePlan;
  const activeRun = run => Boolean(run?.run_id && !terminal.has(run.status));
  execution.hidden = true;
  const history = document.createElement('div');
  history.className = 'card history-card';
  history.innerHTML =
    `<div class="history-heading"><h3>运行历史</h3><button id="historyRefresh">刷新记录</button></div>
    <div class="history-workspace"><div id="historyList" class="program-history"><p>刷新后显示树莓派保存的运行记录。</p></div><div id="historyDetail">选择一条记录查看步骤、结果和停止确认。</div></div>`;
  document.querySelector('[data-view-panel="records"]').prepend(history);
  const labels = {
    move: '关节直接运动',
    movej: 'MoveJ 关节运动',
    movel: 'MoveL 直线运动',
    joint_relative: '关节相对运动',
    joint_absolute: '单关节绝对运动',
    joint_sweep: '等间距往返',
    log: '脚本输出',
    wait: '等待',
    repeat: '有限循环'
  };
  const statuses = {
    STARTING: '正在启动',
    RUNNING: '运行中',
    PAUSING: '本步完成后暂停',
    PAUSED: '已暂停',
    STOPPING: '正在停止',
    SUCCEEDED: '已完成',
    CANCELED: '已停止',
    FAILED: '失败',
    INTERRUPTED: '已中断'
  };

  let validatedDraft = '';
  function message(text, error = false) {
    validatedDraft = '';
    $('programStatus').textContent = text;
    $('programStatus').className = error ? 'status-error' : '';
  }

  function field(title, value, change, {
    min = null,
    max = null,
    step = 'any',
    nonzero = false
  } = {}) {
    const label = document.createElement('label');
    label.textContent = title;
    const input = document.createElement('input');
    input.type = 'number';
    input.step = step;
    input.value = value;
    if (min !== null) input.min = min;
    if (max !== null) input.max = max;
    const validate = () => {
      input.setCustomValidity(nonzero && input.valueAsNumber === 0 ? '步长不能为零' : '');
      const valid = input.value.trim() && input.checkValidity();
      input.setAttribute('aria-invalid', valid ? 'false' : 'true');
    };
    validate();
    input.addEventListener('input', () => {
      validate();
      change(input.value.trim() ? Number(input.value) : NaN);
      renderOutline();
    });
    label.append(input);
    return label;
  }
  const speedLimits = {
    max_speed: 20,
    vel: 20,
    angular_vel: 20,
    output_speed_limit: 20,
    linear_vel: 200
  };
  const jointTypes = new Set(['joint_relative','joint_absolute','joint_sweep']);
  const newRow = type => jointTypes.has(type) ? {
    type,
    params: {
      joint_id: 1, max_speed: 2, output_speed_limit: speedLimits.output_speed_limit,
      ...(type === 'joint_absolute' ? {target_angle: null} : {delta: 2}),
      ...(type === 'joint_sweep' ? {count: 5, cycles: 1, dwell_s: 1} : {})
    }
  } : type === 'wait' ? {
    type,
    seconds: 1
  } : type === 'repeat' ? {
    type,
    count: 2,
    steps: [newRow('wait')]
  } : {
    type,
    params: type === 'move' ? {
      targets: [0, 0, 0, 0, 0, 0],
      max_speed: speedLimits.max_speed,
      output_speed_limit: speedLimits.output_speed_limit
    } : type === 'movej' ? {
      target: [0, 0, 0, 0, 0, 0],
      vel: speedLimits.vel,
      acc: 5,
      output_speed_limit: speedLimits.output_speed_limit
    } : {
      target: [0, 0, 300, 0, 0, 0],
      linear_vel: 20,
      linear_acc: 20,
      angular_vel: 4,
      angular_acc: 5,
      output_speed_limit: speedLimits.output_speed_limit
    }
  };

  function button(text, action) {
    const b = document.createElement('button');
    b.textContent = text;
    b.addEventListener('click', action);
    return b;
  }

  let selectedRow = null, drag = null;
  const chosen = new Set(), undo = [];
  let saved = JSON.stringify(program), baseline = structuredClone(program);
  const dirty = () => JSON.stringify(program) !== saved;
  const discard = () => !dirty() || window.PiArmWorkspace.confirm('编辑区尚未保存，确定放弃修改？','放弃修改');
  function resetEditor(doc, imported = false) {
    program = doc;
    revision = doc.revision || 0;
    selectedRow = doc.steps[0];
    chosen.clear();
    undo.length = 0;
    saved = imported ? '' : JSON.stringify(doc);
    baseline = structuredClone(doc);
    render();
  }
  function saveUndo() {
    if (JSON.stringify(program) !== JSON.stringify(baseline)) {
      undo.push(baseline);
      if (undo.length > 60) undo.shift();
      baseline = structuredClone(program);
    }
    $('undoEdit').disabled = !undo.length;
  }
  function selection() {
    const entry = locate(selectedRow);
    return entry ? entry.list.filter(r => chosen.size ? chosen.has(r) : r === selectedRow) : [];
  }
  $('undoEdit').onclick = () => {
    if (!undo.length) return;
    program = undo.pop();
    baseline = structuredClone(program);
    chosen.clear();
    render();
  };
  $('copySteps').onclick = () => {
    const rows = selection();
    if (!rows.length) return;
    const copies = structuredClone(rows);
    const {list,index} = locate(rows.at(-1));
    list.splice(index+1,0,...copies);
    chosen.clear();
    copies.forEach(row=>chosen.add(row));
    selectedRow = copies[0];
    render();
  };
  $('deleteSteps').onclick = () => {
    const rows = selection();
    if (!rows.length) return;
    const {list,index} = locate(rows[0]);
    rows.forEach(row=>list.splice(list.indexOf(row),1));
    selectedRow = list[Math.min(index,list.length-1)] || program.steps[0];
    chosen.clear();
    render();
  };
  document.addEventListener('keydown', event => {
    if (document.body.dataset.view !== 'programs' || panel.querySelector('.program-editor').hidden ||
      event.target.matches('input,select,textarea')) return;
    if ((event.ctrlKey || event.metaKey) && ['z','d'].includes(event.key.toLowerCase())) {
      event.preventDefault();
      $(event.key.toLowerCase()==='z' ? 'undoEdit' : 'copySteps').click();
    }
  });

  function locate(row, list = program.steps, nested = false, path = '') {
    for (let index = 0; index < list.length; index++) {
      if (list[index] === row) return {
        list,
        index,
        nested,
        path: path + index
      };
      if (list[index].type === 'repeat') {
        const found = locate(row, list[index].steps, true, path + index + '.');
        if (found) return found;
      }
    }
    return null;
  }

  const degrees = value => Number.isFinite(value) ? Number(value.toFixed(6)) + '°' : '—';
  const signed = angle => (angle > 0 ? '+' : '') + degrees(angle);

  function stepWidth(row) {
    if (row.type === 'repeat') return row.count * row.steps.reduce((n, child) => n + stepWidth(child), 0);
    if (row.type !== 'joint_sweep') return 1;
    const {count, cycles = 1, dwell_s = 0} = row.params;
    return 2 * count * cycles * (dwell_s > 0 ? 2 : 1);
  }

  function summary(row) {
    if (row.type === 'wait') return `${row.seconds} 秒`;
    if (row.type === 'repeat') return `${row.count} 次 · ${row.steps.length} 个子步骤`;
    if (jointTypes.has(row.type)) {
      const p = row.params;
      const value = row.type === 'joint_absolute' ? degrees(p.target_angle) : signed(p.delta);
      const end = row.type === 'joint_sweep' ? ` × ${p.count} 步 · ${p.cycles ?? 1} 轮` : '';
      return `J${p.joint_id} · ${value}${end} · ${p.max_speed ?? 2}°/s`;
    }
    if (row.point_id) return points.find(p => p.id === row.point_id)?.name || '已引用点位';
    return (row.params?.targets || row.params?.target || []).map(n => Number.isFinite(n) ? Number(n.toFixed(
      2)) : '—').join(' / ');
  }

  function renderOutline() {
    saveUndo();
    if (validatedDraft && validatedDraft !== JSON.stringify(program)) message('程序已变化，请重新校验目标');
    if (!chosen.has(selectedRow)) chosen.clear();
    const outline = $('programOutline');
    outline.replaceChildren();

    function rows(list, path = '', nested = false) {
      list.forEach((row, index) => {
        const item = button('', event => {
          if ((event.ctrlKey || event.metaKey || event.shiftKey) && locate(selectedRow)?.list === list) {
            chosen.add(selectedRow);
            if (event.shiftKey) {
              const from = list.indexOf(selectedRow);
              list.slice(Math.min(from,index), Math.max(from,index)+1).forEach(r=>chosen.add(r));
            } else if (chosen.has(row) && chosen.size>1) {
              chosen.delete(row);
              selectedRow = [...chosen].at(-1);
              render();
              return;
            } else chosen.add(row);
          } else chosen.clear();
          selectedRow = row;
          render();
        });
        item.draggable = true;
        item.ondragstart = event => {
          drag = {row,list};
          event.dataTransfer.setData('text/plain',path+index);
          event.dataTransfer.effectAllowed = 'move';
        };
        item.ondragover = event => {
          if (drag?.list !== list || drag.row === row) return;
          event.preventDefault();
          item.classList.add('drop-step');
        };
        item.ondragleave = () => item.classList.remove('drop-step');
        item.ondragend = () => {drag=null;item.classList.remove('drop-step');};
        item.ondrop = event => {
          event.preventDefault();
          if (drag?.list !== list || !list.includes(drag.row)) return;
          selectedRow = drag.row;
          list.splice(list.indexOf(selectedRow),1);
          list.splice(index,0,selectedRow);
          drag = null;
          chosen.clear();
          render();
        };
        item.className = 'program-row';
        item.dataset.path = path + index;
        item.dataset.nested = String(nested);
        item.setAttribute('aria-pressed', String(row === selectedRow || chosen.has(row)));
        const number = document.createElement('span');
        number.className = 'step-number';
        number.textContent = nested ? '↳' : String(index + 1).padStart(2, '0');
        const body = document.createElement('span');
        const title = document.createElement('strong');
        title.textContent = labels[row.type];
        const detail = document.createElement('small');
        detail.textContent = summary(row);
        body.append(title, detail);
        item.append(number, body);
        outline.append(item);
        if (row.type === 'repeat') rows(row.steps, path + index + '.', true);
      });
    }
    rows(program.steps);
    const count = selection().length;
    $('deleteSteps').disabled = $('copySteps').disabled = !count;
    $('editSelection').textContent = count>1 ? `已选 ${count} 步` : '拖动排序 · Ctrl 多选 · Ctrl + Z 撤销';
    $('programStepCount').textContent =
      `${program.steps.length} 个步骤${program.id ? ' · 版本 ' + revision : ''}${dirty() ? ' · 有未保存的修改' : ''}`;
    if (!program.steps.length) {
      const empty = document.createElement('div');
      empty.className = 'program-empty';
      empty.innerHTML = '<strong>编排一段运动</strong>从左侧选择运动、等待或有限循环';
      outline.append(empty);
    }
  }

  function jointFields(box, row) {
    const p = row.params;
    const sweep = row.type === 'joint_sweep', absolute = row.type === 'joint_absolute';
    const grid = document.createElement('div');
    grid.className = 'program-values';
    const selector = document.createElement('label');
    selector.textContent = '关节';
    const joint = document.createElement('select');
    joint.setAttribute('aria-label', '运动关节');
    for (let i=1; i<=6; i++) joint.add(new Option('J' + i, String(i)));
    joint.value = String(p.joint_id);
    joint.onchange = () => {
      p.joint_id = Number(joint.value);
      renderOutline();
      preview();
    };
    selector.append(joint);
    grid.append(selector);
    const add = (name, key, fallback, options) => grid.append(field(name, p[key] ?? fallback,
      value => { p[key] = value; preview(); }, options));
    if (absolute) add('目标角度 (°)', 'target_angle', '');
    else add(sweep ? '有符号步长 (°)' : '角度增量 (°)', 'delta', '', {nonzero:true});
    if (sweep) {
      add('单程步数', 'count', '', {min:1, max:5000, step:1});
      add('往返轮数', 'cycles', 1, {min:1, max:5000, step:1});
      add('每步停留 (s)', 'dwell_s', 0, {min:0});
    }
    add('关节速度 (°/s)', 'max_speed', 2, {min:0.001, max:20});
    add('输出轴限速 (°/s)', 'output_speed_limit', 20, {min:1/6, max:20});
    const note = document.createElement('div');
    note.className = 'joint-program-note';
    function preview() {
      const limits = state?.model?.joints?.[p.joint_id - 1]?.limits_deg;
      const bounds = limits?.length === 2 ? ' · 范围 ' + limits.map(degrees).join(' ～ ') : '';
      const heading = document.createElement('strong');
      heading.textContent = 'J' + p.joint_id + ([3,4,5].includes(p.joint_id) ? ' · 复合关节总角' : '') + bounds;
      note.replaceChildren(heading);
      if (sweep) {
        const width = stepWidth(row);
        if (!Number.isInteger(p.count) || !Number.isInteger(p.cycles ?? 1) || !Number.isFinite(p.delta) ||
            !p.delta || p.count < 1 || (p.cycles ?? 1) < 1 || width > 10000) {
          note.append('请填写非零步长和正整数步数、轮数。含停留最多 10000 步。');
          return;
        }
        const strip = document.createElement('div');
        strip.className = 'sweep-offsets';
        const offsets = p.count <= 5 ? Array.from({length:p.count+1}, (_, i) => i) : [0, 1, null, p.count-1, p.count];
        strip.textContent = offsets.concat(offsets.slice(0,-1).reverse())
          .map(i => i === null ? '…' : signed(i * p.delta)).join(' → ');
        note.append('每轮相对起点的偏移', strip,
          `进入该指令时取一次起点，所有轮次共用。共 ${2*p.count*(p.cycles ?? 1)} 次运动，含停留 ${width} 步。`);
      } else {
        note.append(absolute ? '按关节坐标定位。输入 0° 将该关节移至零位角度。' :
          '每次执行都从该关节的最新到位反馈增加或减去所填角度。负数表示反向。');
      }
    }
    preview();
    box.append(grid, note);
  }

  function renderInspector() {
    const box = $('programInspector');
    box.replaceChildren();
    const position = locate(selectedRow);
    if (!position) {
      box.innerHTML = '<h3>步骤参数</h3><p>选择一个步骤查看和修改参数。</p>';
      return;
    }
    const {
      list,
      index,
      nested
    } = position, row = selectedRow;
    const title = document.createElement('h3');
    title.textContent = `步骤 ${position.path.split('.').map(n => Number(n) + 1).join('.')} · 参数`;
    const select = document.createElement('select');
    select.setAttribute('aria-label', '指令类型');
    for (const [type, label] of Object.entries(labels))
      if (!nested || type !== 'repeat') select.add(new Option(label, type));
    select.value = row.type;
    select.onchange = () => {
      selectedRow = list[index] = newRow(select.value);
      render();
    };
    const tools = document.createElement('div');
    tools.className = 'program-toolbar';
    const up = button('↑ 上移', () => {
      [list[index - 1], list[index]] = [list[index], list[index - 1]];
      render();
    });
    up.disabled = index === 0;
    const down = button('↓ 下移', () => {
      [list[index + 1], list[index]] = [list[index], list[index + 1]];
      render();
    });
    down.disabled = index === list.length - 1;
    tools.append(up, down, button('删除步骤', () => {
      list.splice(index, 1);
      selectedRow = list[Math.min(index, list.length - 1)] || program.steps[0];
      render();
    }));
    box.append(title, select, tools);
    if (jointTypes.has(row.type)) {
      jointFields(box, row);
    } else if (row.type === 'repeat') {
      box.append(field('循环次数', row.count, n => row.count = n, {
        min: 1,
        max: 10000,
        step: '1'
      }));
      const add = button('＋ 添加循环内步骤', () => {
        selectedRow = newRow('wait');
        row.steps.push(selectedRow);
        render();
      });
      add.className = 'program-toolbar';
      box.append(add);
    } else if (row.type === 'wait') {
      box.append(field('等待时间（s）', row.seconds, n => row.seconds = n, {
        min: 0
      }));
      const note = document.createElement('p');
      note.textContent = '等待可暂停计时；继续后完成剩余时间。';
      box.append(note);
    } else {
      const targetLabel = document.createElement('label');
      targetLabel.textContent = '目标来源';
      const target = document.createElement('select');
      target.setAttribute('aria-label', '步骤目标来源');
      target.add(new Option('手动输入目标', ''));
      points.filter(p => p.kind === (row.type === 'movel' ? 'cartesian' : 'joint')).forEach(p => target.add(
        new Option(p.name, p.id)));
      if (row.point_id && !points.some(p => p.id === row.point_id)) target.add(new Option('点位不可用 · ' + row
        .point_id, row.point_id));
      target.value = row.point_id || '';
      target.onchange = () => {
        if (target.value) row.point_id = target.value;
        else delete row.point_id;
        render();
      };
      targetLabel.append(target);
      box.append(targetLabel);
      row.params ||= newRow(row.type).params;
      if (!row.point_id) {
        const values = document.createElement('div');
        values.className = 'program-values';
        const key = row.type === 'move' ? 'targets' : 'target';
        row.params[key] ||= [0, 0, 0, 0, 0, 0];
        row.params[key].forEach((v, i) => values.append(field(row.type === 'movel' ? ['X mm', 'Y mm',
          'Z mm', 'Rx °', 'Ry °', 'Rz °'
        ][i] : `J${i+1} °`, v, n => row.params[key][i] = n)));
        box.append(values);
      } else {
        const values = document.createElement('p');
        values.textContent = points.find(p => p.id === row.point_id)?.values.map(n => Number(n.toFixed(3)))
          .join(' / ') || '请检查点位库';
        box.append(values);
      }
      const params = document.createElement('div');
      params.className = 'program-toolbar program-params';
      const names = row.type === 'move' ? {
        max_speed: '关节速度 °/s'
      } : row.type === 'movej' ? {
        vel: '关节速度 °/s',
        acc: '加速度 °/s²'
      } : {
        linear_vel: '直线速度 mm/s',
        linear_acc: '直线加速度 mm/s²',
        angular_vel: '角速度 °/s',
        angular_acc: '角加速度 °/s²'
      };
      names.output_speed_limit = '输出轴限速 °/s';
      for (const [key, label] of Object.entries(names)) params.append(field(label, row.params[key] ?? 2,
        n => row.params[key] = n, {
          min: key === 'output_speed_limit' ? 1 / 6 : 0.001,
          max: speedLimits[key] ?? null
        }));
      box.append(params);
    }
  }

  function render() {
    $('programName').value = program.name;
    if (!locate(selectedRow)) selectedRow = program.steps[0];
    renderOutline();
    renderInspector();
  }

  function documentValue() {
    const invalidRow = (list) => {
      for (const row of list) {
        if (row.type === 'repeat') {
          if (!Number.isInteger(row.count) || row.count < 1 || row.count > 10000) return row;
          const child = invalidRow(row.steps);
          if (child) return child;
        } else if (row.type === 'wait') {
          if (!Number.isFinite(row.seconds) || row.seconds < 0) return row;
        } else if (jointTypes.has(row.type)) {
          const p = row.params;
          const speed = p.max_speed ?? 2, output = p.output_speed_limit ?? 20;
          if (!Number.isInteger(p.joint_id) || p.joint_id < 1 || p.joint_id > 6 ||
              !Number.isFinite(speed) || speed <= 0 || speed > 20 ||
              !Number.isFinite(output) || output < 1/6 || output > 20) return row;
          if (row.type === 'joint_absolute' ? !Number.isFinite(p.target_angle) :
              !Number.isFinite(p.delta) || p.delta === 0) return row;
          if (row.type === 'joint_sweep' && (!Number.isInteger(p.count) || p.count < 1 ||
              !Number.isInteger(p.cycles ?? 1) || (p.cycles ?? 1) < 1 ||
              !Number.isFinite(p.dwell_s ?? 0) || (p.dwell_s ?? 0) < 0)) return row;
        } else {
          const params = row.params || {};
          const target = params.targets || params.target;
          if (!row.point_id && (!Array.isArray(target) || target.length !== 6 || target.some(v => !Number
              .isFinite(v)))) return row;
          for (const [key, value] of Object.entries(params)) {
            if (Array.isArray(value)) continue;
            if (!Number.isFinite(value) || value <= 0) return row;
            if (speedLimits[key] !== undefined && value > speedLimits[key]) return row;
            if (key === 'output_speed_limit' && value < 1 / 6) return row;
          }
        }
      }
      return null;
    };
    const bad = invalidRow(program.steps);
    if (bad) {
      selectedRow = bad;
      render();
    }
    const invalid = panel.querySelector('[aria-invalid=true]');
    if (invalid) {
      invalid.focus();
      throw Error('请先修正标红字段');
    }
    if (bad) {
      $('programOutline').querySelector('[aria-pressed=true]')?.scrollIntoView({block:'nearest'});
      throw Error('请检查当前步骤的目标与参数');
    }
    if (program.steps.reduce((sum, row) => sum + stepWidth(row), 0) > 10000)
      throw Error('含循环、往返和停留，程序展开后最多 10000 步');
    program.name = $('programName').value.trim();
    if (!program.name) {
      $('programName').focus();
      throw Error('请填写程序名称');
    }
    return structuredClone(program);
  }
  async function refreshList() {
    const data = await rpc('program_list');
    programs = data.programs.filter(p => p.kind !== 'python');
    $('programSelect').replaceChildren(new Option('请选择', ''));
    programs.forEach(p => $('programSelect').add(new Option(p.name, p.id)));
  }
  async function action(fn) {
    try {
      await fn();
    } catch (e) {
      message(e.message, true);
      if (document.body.dataset.view !== 'programs') window.PiArmWorkspace.warn(e.message);
      const step = /步骤\s*(\d+)/.exec(e.message);
      if (step) {
        const badPath = sourcePath(program.steps, Number(step[1])-1);
        const row = [...$('programOutline').children].find(el=>el.dataset.path === badPath);
        if (row) {
          row.click();
          const selected = $('programOutline').querySelector('[aria-pressed=true]');
          selected?.classList.add('step-error');
          selected?.scrollIntoView({block:'nearest'});
        }
      }
    }
  }

  function download(content, name, type = 'application/json') {
    const url = URL.createObjectURL(new Blob([content], {
      type
    }));
    const a = document.createElement('a');
    a.href = url;
    a.download = name;
    a.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }
  async function start(document) {
    const result = await rpc('program_start', {
      program: document,
      request_id: window.PiArmControl.requestId()
    });
    if (document.kind !== 'python') message('程序已启动 · ' + result.run_id);
    return result;
  }
  $('programName').addEventListener('input', () => {
    program.name = $('programName').value;
    renderOutline();
  });

  function addInstruction(type) {
    const place = locate(selectedRow);
    selectedRow = newRow(type);
    if (place && !(place.nested && type === 'repeat')) place.list.splice(place.index + 1, 0, selectedRow);
    else program.steps.push(selectedRow);
    render();
  }
  panel.querySelectorAll('[data-program-add]').forEach(b => {
    b.onclick = () => addInstruction(b.dataset.programAdd);
  });
  $('programAdd').onclick = () => {
    addInstruction('wait');
  };
  $('programNew').onclick = async () => {
    if (await discard()) resetEditor({schema_version:2,name:'新程序',steps:[]});
  };
  $('programRefresh').onclick = () => action(refreshList);
  $('programLoad').onclick = () => action(async () => {
    const id = $('programSelect').value;
    if (!id || !await discard()) return;
    const before = JSON.stringify(program);
    const doc = await rpc('program_get',{id});
    if (doc.kind === 'python') throw Error('请在 Python 脚本中打开');
    if (before === JSON.stringify(program)) resetEditor(doc);
    else message('编辑区已变化，请重新打开。',true);
  });
  $('programSave').onclick = () => action(async () => {
    const draft = documentValue();
    const doc = await rpc('program_save',{program:draft,revision});
    if (JSON.stringify(program) !== JSON.stringify(draft)) {
      message('已保存提交时的版本，编辑区仍有新修改。');
      return;
    }
    resetEditor(doc);
    await refreshList();
    $('programSelect').value = program.id;
    message('程序已保存，版本 ' + revision);
  });
  $('programDelete').onclick = () => action(async () => {
    const p = programs.find(p => p.id === $('programSelect').value);
    if (p && await window.PiArmWorkspace.confirm(`删除程序「${p.name}」？`,'删除程序')) {
      await rpc('program_delete', {
        id: p.id,
        revision: p.revision
      });
      await refreshList();
    }
  });
  $('programValidate').onclick = () => action(async () => {
    const checked = documentValue();
    const result = await rpc('program_validate', {
      program: checked
    });
    if (JSON.stringify(checked) !== JSON.stringify(program)) return message('编辑区已变化，请重新校验');
    const moves = result.steps?.filter(row => jointTypes.has(row.type)) || [];
    let info = `校验通过，共 ${result.step_count} 个展开步骤`;
    if (moves.length) {
      const list = moves.length > 12 ? [...moves.slice(0,5), null, ...moves.slice(-5)] : moves;
      info += ' · 预计目标（执行时按实际起点复核） ' + list.map(row =>
        row ? 'J' + row.params.joint_id + ' ' + (Number.isFinite(row.preview_deg) ?
          degrees(row.preview_deg) : '待取反馈') : '…').join(' → ');
    }
    message(info);
    validatedDraft = JSON.stringify(checked);
  });
  $('programStart').onclick = () => action(() => start(documentValue()));
  $('programExport').onclick = () => action(async () => download(JSON.stringify(documentValue(), null, 2),
    'pi-arm-program.json'));
  $('programImport').onchange = event => action(async () => {
    const file = event.target.files[0];
    if (!file) return;
    event.target.value = '';
    if (!await discard()) return;
    const before = JSON.stringify(program);
    const imported = JSON.parse(await file.text());
    if (imported?.kind === 'python') throw Error('请在 Python 脚本中导入 .py 文件');
    const {program: doc} = await rpc('program_validate', {
      program: {schema_version: 1, ...imported}
    });
    delete doc.id;
    delete doc.revision;
    if (before !== JSON.stringify(program)) throw Error('编辑区已变化，请重新导入');
    resetEditor(doc,true);
    message('已导入编辑区，请保存后使用');
    event.target.value = '';
  });
  for (const [id, cmd] of [
      ['executionPause', 'execution_pause'],
      ['executionResume', 'execution_resume'],
      ['executionStop', 'execution_stop']
    ]) $(id).onclick = () => {
      if ($(id).disabled || !state?.execution?.run_id) return;
      const run_id = state.execution.run_id;
      action(() => rpc(cmd, {run_id}));
    };

  window.PiArmHistory?.attach({history,rpc,download,labels,statuses});
  function sourcePath(list, index) {
    if (index < 0) return null;
    for (const [i,row] of list.entries()) {
      const width = stepWidth(row);
      if (index < width) return row.type === 'repeat'
        ? i + '.' + sourcePath(row.steps, index % (width / row.count)) : String(i);
      index -= width;
    }
    return null;
  }

  function runningLabel(row) {
    if (!jointTypes.has(row.type)) return labels[row.type] || row.type;
    if (row.type !== 'joint_sweep') return labels[row.type] + ' · ' + summary(row);
    const {joint_id, count, cycles, delta} = row.params;
    const lap = Math.floor((row.sweep_step - 1) / (count * 2)) + 1;
    const i = (row.sweep_step - 1) % (count * 2) + 1;
    const offset = Math.min(i, 2*count-i) * delta;
    return `J${joint_id} 往返 ${lap}/${cycles} · ${i <= count ? '去程' : '回程'} ${(i-1)%count+1}/${count} · 偏移 ${signed(offset)}`;
  }

  // 同一轮共享一个计时区间。轮号从 1 重新开始时，单独统计下一段循环。
  function buildTimePlan(steps = [], records = []) {
    const periods = new Array(steps.length);
    for (let start = 0; start < steps.length;) {
      const cycle = steps[start].cycle;
      let end = start + 1;
      if (cycle) while (end < steps.length && steps[end].cycle === cycle) end++;
      const previous = periods[start - 1];
      const series = cycle > 1 && previous?.cycle === cycle - 1 ? previous.series : {};
      series.end = end;
      series.lastCycle = cycle;
      periods.fill({start, end, cycle, series}, start, end);
      start = end;
    }
    // run_get 已带回完成的步骤。中途打开页面时复用它们，等待中的暂停不计入样本。
    const samples = [];
    for (const step of records) {
      if (step.status !== 'SUCCEEDED' || !Number.isFinite(step.elapsed_s) || step.elapsed_s < 0) continue;
      samples[step.index - 1] = step.type === 'wait' && Number.isFinite(step.seconds)
        ? Math.min(step.elapsed_s, step.seconds) : step.elapsed_s;
    }
    return {periods, samples};
  }

  // 每个区间只结算一次。未完整观测到的轮次不参与均值，后续普通步骤按整步均值估算。
  function estimateAtStart(t, plan, period, start, stepCount) {
    if (!t.stats || t.plan !== plan) {
      t.plan = plan;
      t.stats = {next:0, total:0, count:0, roundTime:0, rounds:0};
    }
    const stats = t.stats;
    while (stats.next < start) {
      const first = stats.next;
      const prior = plan?.periods[first];
      stats.next = prior?.end ?? first + 1;
      let duration = 0;
      for (let i = first; i < stats.next; ++i) {
        if (t.samples[i] == null) {
          duration = null;
          break;
        }
        duration += t.samples[i];
      }
      if (!Number.isFinite(duration)) continue;
      stats.total += duration;
      stats.count += stats.next - first;
      if (prior?.cycle) {
        if (stats.series !== prior.series) {
          stats.series = prior.series;
          stats.roundTime = stats.rounds = 0;
        }
        stats.roundTime += duration;
        ++stats.rounds;
      }
    }
    const perStep = stats.count ? stats.total / stats.count : 0;
    let remaining = stats.count >= 3 ? perStep * (stepCount - start) : 0;
    if (period?.cycle && stats.series === period.series) {
      const cyclesLeft = period.series.lastCycle - period.cycle + 1;
      remaining = stats.roundTime / stats.rounds * cyclesLeft + perStep * (stepCount - period.series.end);
    }
    if (remaining <= 0) return null;
    // 中途打开时，本轮已完成的步骤也要从预计时长中扣除。
    for (let i = start; i < t.done; ++i) remaining -= t.samples[i] ?? 0;
    return t.stepStart + remaining;
  }

  function remainingSeconds(run, done, plan) {
    const now = performance.now() / 1000;
    if (timing?.id !== run.run_id || done < timing.done) {
      timing = {id:run.run_id, initial:done, done, elapsed:0, stepStart:0, samples:[]};
    }
    const t = timing;
    // 快照比首帧反馈晚到。合并已有样本，重连后仍可复用此前完整的轮次。
    if (plan && t.samples !== plan.samples) {
      t.samples.forEach((seconds, i) => { plan.samples[i] ??= seconds; });
      t.samples = plan.samples;
    }
    const moving = run.status === 'RUNNING' || run.status === 'PAUSING';
    if (t.last != null) t.elapsed += now - t.last;
    t.last = moving ? now : null;
    if (done > t.done) {
      // 首次看到的可能是半步，不能把它当成一个完整样本。短等待也可能跨帧。
      if (t.initial === 0 || t.done !== t.initial) {
        const seconds = (t.elapsed - t.stepStart) / (done - t.done);
        for (let i = t.done; i < done; ++i) t.samples[i] = seconds;
      }
      t.done = done;
      t.stepStart = t.elapsed;
    }
    if (run.status === 'STOPPING' || run.status === 'STARTING') return null;
    const period = plan?.periods[done];
    if (run.cycle && !period) return null;
    const start = period?.start ?? done;
    // 只在整轮（普通程序为整步）结束时更新预计结束时刻。区间内只做倒计时。
    if (t.periodStart !== start || t.plan !== plan) {
      t.periodStart = start;
      t.finish = estimateAtStart(t, plan, period, start, run.step_count);
    }
    return t.finish == null ? null : Math.max(0, Math.ceil(t.finish - t.elapsed));
  }

  function renderExecution(run, active) {
    if (gate.fresh && run?.mode === 'program' && run.run_id !== runSnapshot?.run_id && !snapshotRequest && Date.now() >
      retrySnapshotAt) {
      snapshotRequest = run.run_id;
      rpc('run_get', {
          run_id: run.run_id
        }).then(data => {
          runSnapshot = data.run;
          timePlan = runSnapshot.program_kind === 'python' ? null : buildTimePlan(runSnapshot.steps, data.steps);
          renderExecution(gate.fresh ? state?.execution : null, Boolean(gate.fresh && state?.execution?.run_id && !terminal.has(state
            .execution.status)));
        })
        .catch(() => {
          retrySnapshotAt = Date.now() + 3000;
        }).finally(() => {
          snapshotRequest = '';
        });
    }
    const frozen = runSnapshot?.run_id === run?.run_id ? runSnapshot : null;
    const current = (run?.step_index || 1) - 1;
    $('programRunning').hidden = !frozen || !active || frozen.program_kind === 'python';
    const key = frozen ? `${frozen.run_id}:${current}:${active}` : '';
    if (frozen && frozen.program_kind !== 'python' && key !== renderedRun) {
      const title = document.createElement('h3');
      title.textContent = '本次运行：' + frozen.name;
      const note = document.createElement('p');
      note.textContent = '下面显示本次固定的步骤；编辑区的修改用于下次启动。';
      $('programRunning').replaceChildren(title, note);
      (frozen.steps || []).slice(Math.max(0, current - 2), current + 3).forEach((step, i) => {
        const index = Math.max(0, current - 2) + i;
        const line = document.createElement('div');
        line.className = 'program-row';
        line.classList.toggle('current-step', active && index === current);
        line.textContent =
          `步骤 ${index+1} · ${runningLabel(step)}${step.cycle?' · 第 '+step.cycle+' 轮':''}${step.type==='wait'?' · '+step.seconds+' 秒':''}`;
        $('programRunning').append(line);
      });
    }
    renderedRun = key;
    const sameDocument = active && frozen && frozen.program_kind !== 'python' && JSON.stringify(frozen.snapshot?.steps) === JSON.stringify(program.steps);
    const path = sameDocument ? sourcePath(program.steps,current) : null;
    $('programSteps').querySelectorAll('.program-row').forEach(el => el.classList.toggle('current-step',
      active && el.dataset.path === path));
  }
  window.PiArmPrograms = {
    rpc,
    start,
    download,
    setLibrary(library) {
      if (JSON.stringify(points) === JSON.stringify(library.points)) return;
      points = library.points;
      render();
    },
    get occupied() {
      return Boolean(state?.execution?.run_id && !terminal.has(state.execution.status));
    },
    refresh(next, nextGate) {
      state = next;
      gate = nextGate;
      const live = gate.fresh && next?.state_available !== false;
      if (live && next.execution) lastRun = next.execution;
      const run = live ? next?.execution : lastRun;
      const active = live && activeRun(run);
      const uncertain = !live && activeRun(run);
      const problem = run?.stop_unconfirmed || ['FAILED','INTERRUPTED'].includes(run?.status);
      // 手动运动结果在固定状态栏显示。停止未确认仍保留独立警告。
      execution.hidden = !run?.stop_unconfirmed &&
        (run?.mode === 'manual' || !(uncertain || problem || run?.run_id));
      execution.dataset.status = uncertain ? 'unknown' : (run?.status || '');
      const frozen = run?.run_id && runSnapshot?.run_id === run.run_id ? runSnapshot : null;
      const python = frozen?.program_kind === 'python';
      $('executionName').textContent = run?.run_id ?
        `${run.name} · ${python ? 'Python 脚本' : ({sdk:'Python 脚本',program:'步骤程序',manual:'单次运动'})[run.mode] || '执行任务'}` :
        gate.launching ? '正在提交任务' : live ? '无程序或脚本运行' : '运行状态未知';
      const detail = [];
      if (run?.run_id) {
        detail.push(!live ? '连接中断或反馈过期，运行状态未知' :
          `${active ? '' : '上次运行'}${statuses[run.status] || run.status}`);
        if (run.step_index) detail.push(`${live?'':'最后已知'}步骤 ${run.step_index}${run.step_count ? '/' + run.step_count : ''}`);
        if (run.message) detail.push(run.message);
      }
      if (uncertain && run.mode === 'program') detail.push('树莓派可能仍在运行，请重连核对');
      if (run?.stop_unconfirmed) detail.push('停止待确认');
      const row = python ? null : frozen?.steps?.[run.step_index-1];
      if (active && row) {
        if (row.cycle) detail.push(`第 ${row.cycle} 轮`);
        const point = row.point_name || points.find(p=>p.id && p.id===row.point_id)?.name;
        detail.push(point || (row.type === 'wait' ? `等待 ${row.seconds} s` : runningLabel(row)));
      }
      progress.hidden = !active || !run?.step_count || run.mode !== 'program';
      if (!progress.hidden) {
        const done = Math.max(0,run.step_index-1);
        progress.max = run.step_count;
        progress.value = done;
        const seconds = remainingSeconds(run, done, frozen ? timePlan : null);
        if (seconds != null) detail.push(seconds > 0 ? `预计剩余 ${seconds} s` : '已超出预计时间');
        else if (row?.cycle && run.status === 'RUNNING') detail.push('整轮计时中');
      } else timing = null;
      $('executionDetail').textContent = detail.join(' · ');
      const controllable = active && !next?.read_only && !next?.commissioning && !gate.stopping &&
        !gate.changing && !run?.stop_unconfirmed && !next.hold_error;
      $('executionPause').disabled = !controllable || run.status !== 'RUNNING' || run.mode === 'manual';
      $('executionResume').disabled = !controllable || run.status !== 'PAUSED' || !next.control_permitted;
      $('executionStop').disabled = gate.connectionState !== 'connected' || next?.read_only;
      execution.lastElementChild.hidden = !active || run?.mode === 'manual';
      $('programStart').disabled = !gate.permitted || gate.launching;
      $('programStart').textContent = gate.launching ? '正在受理…' : '▶ 启动程序';
      window.PiArmPython?.refresh(next, gate, python && live ? frozen : null);
      window.PiArmPendant?.refresh(next, gate);
      renderExecution(live ? run : null, active);
    }
  };
  render();
})();
