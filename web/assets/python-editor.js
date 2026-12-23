/* Python 在线编程。浏览器编辑与回放预览，执行器解释源码。 */
(() => {
  const api = window.PiArmPrograms;
  const $ = id => document.getElementById(id);
  const steps = document.querySelector('.program-editor');
  const tabs = document.createElement('div');
  tabs.className = 'program-modes';
  tabs.innerHTML = '<button id="stepsMode" aria-pressed="true">步骤编程</button>' +
    '<button id="pythonMode" aria-pressed="false">Python 脚本</button>';
  steps.before(tabs);
  const panel = document.createElement('section');
  panel.className = 'card python-editor';
  panel.hidden = true;
  panel.innerHTML = `
    <div class="program-filebar">
      <select id="pySelect" aria-label="已保存脚本"><option value="">已保存脚本</option></select>
      <button id="pyRefresh">刷新</button><button id="pyOpen">打开</button>
      <button id="pyNew">新建</button><button id="pySave">保存</button><button id="pyDelete">删除</button>
      <label class="file-label">导入 .py<input id="pyImport" type="file" accept=".py,text/x-python" aria-label="导入 Python 文件"></label>
      <button id="pyExport">导出 .py</button>
    </div>
    <div class="py-title">
      <input id="pyName" aria-label="脚本名称" maxlength="80" placeholder="脚本名称">
      <span id="pyDirty"></span>
      <select id="pyExamples" aria-label="载入脚本示例">
        <option value="">载入示例…</option><option value="sweep">等间距往返</option>
        <option value="feedback">只读反馈</option><option value="loop">函数与循环</option>
      </select>
    </div>
    <div class="py-grid">
      <div class="py-code">
        <div class="py-viewport">
          <pre id="pyGutter" aria-hidden="true"></pre><pre id="pyPaint" aria-hidden="true"></pre>
          <textarea id="pySource" aria-label="Python 脚本源码" spellcheck="false" wrap="off"
            autocorrect="off" autocapitalize="off" autocomplete="off" maxlength="16384"></textarea>
          <div id="pySuggest" hidden></div>
        </div>
        <div class="py-footer"><span id="pyPosition"></span><span>Python 子集　·　4 空格　·　UTF-8</span></div>
      </div>
      <aside>
        <div class="py-tabs">
          <button data-py-tab="Help">指令</button><button data-py-tab="Plan">预览</button>
          <button data-py-tab="Log">运行日志</button>
        </div>
        <div id="pyHelp" class="py-pane">
          <p>点击插入，或输入 <code>arm.</code> 后按 Tab 补全。</p>
          <div id="pyMethods"></div>
          <p>支持变量、算术、比较、if / else、for … in range、def / return、abs、min、max、round。不可 import 或访问系统。</p>
          <p>关节角用度，J3–J5 用总角。speed 为 °/s，dwell 为每步停留秒数。CAN 编号与关节编号分别计数。</p>
        </div>
        <div id="pyPlan" class="py-pane" hidden>
          <p id="pySummary">检查后查看预计目标和脚本输出。</p>
          <div id="pyPlaybar" hidden><button id="pyPlay">播放</button>
            <input id="pySeek" type="range" aria-label="模拟进度" min="1" value="1"><span id="pyCounter"></span></div>
          <div id="pyRows"></div>
        </div>
        <div id="pyLog" class="py-pane" hidden>
          <p id="pyRunName">暂无脚本运行。历史记录中可查看源码与各步结果。</p>
          <pre id="pyOutput"></pre>
        </div>
      </aside>
    </div>
    <div class="py-actions">
      <button id="pyValidate">检查并预览</button><button id="pySimulate">▷ 模拟运行</button>
      <span>模拟仅逐步回放。正式启动后，网页断开仍会运行。</span>
      <button class="btn-primary" id="pyStart" disabled>▶ 启动脚本</button>
    </div>
    <p id="pyStatus" role="status"></p>`;
  steps.after(panel);
  const source = $('pySource'), name = $('pyName'), select = $('pySelect');
  const examples = {
    sweep: ['J1 等间距往返', `# 三轮共用一次实测起点，按原路返回
step = 2
n = 5

print("起点", arm.angle(1))
arm.sweep(joint=1, step=step, count=n,
          speed=2, dwell=1, cycles=3)
print("终点", arm.angle(1))
`],
    feedback: ['读取关节和电机', `# 读取 J1 与 CAN 1，不调用运动接口
for i in range(5):
    print("J1 角度", round(arm.angle(1), 3))
    print("电流 A", arm.current(1))
    print("估算输出轴力矩 N·m", arm.torque(1))
    arm.wait(0.5)
`],
    loop: ['固定起点分度', `def scan(joint, step, n):
    start = arm.angle(joint)
    if n > 0:
        for i in range(1, n + 1):
            arm.move_absolute(joint, start + i * step)
            print("到位", arm.angle(joint))
        arm.move_absolute(joint, start)

scan(1, 2, 3)
`]
  };
  const snippets = [
    ['arm.move_relative(1, 2, speed=2)', '关节相对角 Δ°'],
    ['arm.move_absolute(1, 0, speed=2)', '单关节目标角 °'],
    ['arm.sweep(1, step=2, count=5, speed=2, dwell=1, cycles=1)', '固定起点往返'],
    ['arm.movej([0, 0, 0, 0, 0, 0], speed=2, acc=5)', '六关节目标角 °'],
    ['arm.wait(1)', '等待 s'],
    ['arm.angle(1)', '关节角 °'],
    ['arm.current(1)', 'CAN 反馈电流 A'],
    ['arm.torque(1)', 'CAN 估算输出轴力矩 N·m'],
    ['print("角度", arm.angle(1))', '输出到日志']
  ];
  let id, revision, clean, version = 0, scripts = [], busy = false, state = {}, gate = {};
  let errorLine, timer, playingLine, lastPoll = '', polling = false, lastAt = 0;
  const fingerprint = () => JSON.stringify([name.value, source.value]);
  const allowed = () => clean === fingerprint() || window.PiArmWorkspace.confirm('放弃当前脚本中未保存的修改？', '放弃修改');
  const setStatus = (text, error = false) => {
    $('pyStatus').textContent = text;
    $('pyStatus').classList.toggle('status-error', error);
  };
  function showPane(pane) {
    for (const b of panel.querySelectorAll('[data-py-tab]')) {
      const selected = b.dataset.pyTab === pane;
      b.setAttribute('aria-pressed', selected);
      $('py'+b.dataset.pyTab).hidden = !selected;
    }
  }
  panel.querySelectorAll('[data-py-tab]').forEach(b => b.onclick = () => showPane(b.dataset.pyTab));
  function controls() {
    $('pyStart').disabled = busy || !gate.permitted || gate.launching || !source.value.trim() || Boolean(timer);
    const label = gate.launching ? '正在受理…' : state?.hardware_type === 'real' ?
      '▶ 启动实机脚本' : '▶ 启动脚本';
    if ($('pyStart').textContent !== label) $('pyStart').textContent = label;
    for (const key of ['Save','Validate','Simulate','Open','Delete','Refresh','New','Examples','Import'])
      $('py'+key).disabled = busy;
  }
  function locate(line) {
    const lines = source.value.split('\n');
    const offset = lines.slice(0,line-1).reduce((n,s) => n+s.length+1,0);
    source.focus({preventScroll:true});
    source.setSelectionRange(offset, offset+(lines[line-1]?.length||0));
    source.scrollTop = Math.max(0,(line-4)*24);
    position();
  }
  async function action(fn) {
    if (busy) return;
    const ticket = version;
    busy = true;
    controls();
    try {
      await fn();
    } catch (e) {
      const match = /第\s*(\d+)\s*行/.exec(e.message);
      if (ticket === version && match) {
        errorLine = Number(match[1]);
        gutter();
        locate(errorLine);
      }
      setStatus(e.message, true);
    } finally {
      busy = false;
      controls();
    }
  }
  function position() {
    const lines = source.value.slice(0,source.selectionStart).split('\n');
    $('pyPosition').textContent = '行 '+lines.length+'　列 '+(lines.at(-1).length+1);
  }
  function gutter() {
    $('pyGutter').replaceChildren(...source.value.split('\n').map((_,i) => {
      const span = document.createElement('span');
      span.textContent = i + 1;
      span.className = errorLine === i+1 ? 'error' : playingLine === i+1 ? 'playing' : '';
      return span;
    }));
    $('pyGutter').scrollTop = source.scrollTop;
  }
  const token = /#[^\n]*|"(?:\\.|[^"\\\n])*"|'(?:\\.|[^'\\\n])*'|\b(?:for|if|else|elif|def|return|pass|in|and|or|not|True|False)\b|\b(?:arm\.\w+|print|range|min|max|round|abs)\b|\b\d+(?:\.\d+)?\b/g;
  function paint() {
    const text = source.value, frag = document.createDocumentFragment();
    let i = 0;
    for (const m of text.matchAll(token)) {
      const s = document.createElement('span');
      s.className = m[0][0]==='#' ? 'comment' : /^["']/.test(m[0]) ? 'string' : /^\d/.test(m[0]) ?
        'number' : /^(arm\.|print|range|min|max|round|abs)/.test(m[0]) ? 'fn' : 'keyword';
      s.textContent = m[0];
      frag.append(text.slice(i,m.index), s);
      i = m.index + m[0].length;
    }
    frag.append(text.slice(i)+'\n');
    $('pyPaint').replaceChildren(frag);
    position();
    gutter();
    syncScroll();
  }
  function syncScroll() {
    $('pyPaint').scrollTop = $('pyGutter').scrollTop = source.scrollTop;
    $('pyPaint').scrollLeft = source.scrollLeft;
    $('pySuggest').hidden = true;
  }
  function mark() {
    $('pyDirty').textContent = (clean !== fingerprint() ? '未保存' : id ? '版本 '+revision : '新脚本');
  }
  function change() {
    version++;
    stopPlayback();
    errorLine = playingLine = null;
    $('pyRows').replaceChildren();
    $('pyPlaybar').hidden = true;
    $('pySummary').textContent = '检查后查看预计目标和脚本输出。';
    setStatus('按 Ctrl + S 保存，Ctrl + Enter 检查。');
    mark();
    paint();
    controls();
  }
  function insert(edit, offset=source.selectionStart) {
    if (source.value.length-source.selectionEnd+offset+edit.length > source.maxLength)
      return setStatus('脚本超过 16384 个字符', true);
    source.focus({preventScroll:true});
    source.setRangeText(edit, offset, source.selectionEnd, 'end');
    change();
  }
  let choice = 0;
  const suggest = $('pySuggest');
  function selectChoice(index) {
    choice = (index + suggest.children.length) % suggest.children.length;
    [...suggest.children].forEach((b,i) => b.classList.toggle('selected', choice === i));
    suggest.children[choice]?.scrollIntoView({block:'nearest'});
  }
  function complete() {
    const before = source.value.slice(0,source.selectionStart);
    const m = before.match(/\barm\.\w*$/);
    if (!m || source.selectionStart !== source.selectionEnd) return;
    suggest.replaceChildren();
    const offset = before.length-m[0].length;
    for (const [s,label] of snippets.filter(([s]) => s.startsWith(m[0]))) {
      const button = document.createElement('button');
      button.textContent = s.split('(')[0]+'　'+label;
      button.onmousedown = e => e.preventDefault();
      button.onclick = () => insert(s,offset);
      suggest.append(button);
    }
    const y = before.split('\n').length*24-source.scrollTop+16;
    suggest.style.top = (y > source.clientHeight-165 ? Math.max(0,y-188) : y)+'px';
    suggest.hidden = !suggest.children.length;
    if (!suggest.hidden) selectChoice(0);
  }
  snippets.forEach(([s,label]) => {
    const button = document.createElement('button');
    const code = document.createElement('code');
    code.textContent = s.split('(')[0];
    button.append(code,label);
    button.title = s;
    button.onclick = () => insert(s);
    $('pyMethods').append(button);
  });
  source.oninput = () => { change(); complete(); };
  source.onscroll = syncScroll;
  source.onblur = source.onclick = () => { suggest.hidden = true; };
  source.onkeyup = source.onselect = position;
  name.oninput = change;
  source.onkeydown = e => {
    if (e.isComposing) return;
    const cmd = e.ctrlKey || e.metaKey;
    if (cmd && ['s','enter'].includes(e.key.toLowerCase())) {
      e.preventDefault();
      $(e.key === 'Enter' ? 'pyValidate' : 'pySave').click();
    } else if (!suggest.hidden && ['Tab','Enter','ArrowDown','ArrowUp','Escape'].includes(e.key)) {
      e.preventDefault();
      if (e.key==='Escape') suggest.hidden = true;
      else if (e.key.startsWith('Arrow')) selectChoice(choice+(e.key==='ArrowDown'?1:-1));
      else suggest.children[choice].click();
    } else if (e.key === 'Tab' && !e.shiftKey) {
      e.preventDefault();
      insert('    ');
    } else if (e.key==='Enter') {
      const line = source.value.slice(0,source.selectionStart).split('\n').at(-1);
      const indent = line.match(/^\s*/)[0]+(line.trimEnd().endsWith(':')?'    ':'');
      if (indent) { e.preventDefault(); insert('\n'+indent); }
    } else suggest.hidden = true;
  };

  function reset(title, code, saved=null, imported=false) {
    id = saved?.id;
    revision = saved?.revision || 0;
    name.value = title;
    source.value = code;
    clean = imported ? null : fingerprint();
    source.scrollTop = source.scrollLeft = 0;
    change();
    showPane('Help');
  }
  function draft() {
    if (!name.value.trim() || !source.value.trim()) throw Error('请填写脚本名称和源码');
    return {schema_version:2, kind:'python', id, name:name.value.trim(), source:source.value, steps:[]};
  }
  async function list(target=select.value) {
    const data = await api.rpc('program_list');
    scripts = data.programs.filter(p => p.kind==='python');
    select.replaceChildren(new Option('已保存脚本',''),...scripts.map(p => new Option(p.name,p.id)));
    select.value = scripts.some(p => p.id===target) ? target : '';
  }
  function switchMode(python) {
    panel.hidden = !python;
    steps.hidden = python;
    $('stepsMode').setAttribute('aria-pressed',!python);
    $('pythonMode').setAttribute('aria-pressed',python);
    if (!python) stopPlayback();
    else {
      paint();
      if (gate.connectionState==='connected') action(() => list());
    }
  }
  $('stepsMode').onclick = () => switchMode(false);
  $('pythonMode').onclick = () => switchMode(true);
  $('pyNew').onclick = () => action(async () => {
    if (await allowed()) reset('新脚本','');
  });
  $('pyExamples').onchange = e => {
    const sample = examples[e.target.value];
    e.target.value = '';
    if (sample) action(async () => { if (await allowed()) reset(...sample); });
  };
  $('pyRefresh').onclick = () => action(() => list());
  $('pyOpen').onclick = () => action(async () => {
    const selected = select.value;
    if (!selected) throw Error('请选择已保存脚本');
    if (!await allowed()) return;
    const ticket = version;
    const doc = await api.rpc('program_get',{id:selected});
    if (ticket !== version) throw Error('编辑区已变化，请重新打开');
    if (doc.kind !== 'python') throw Error('请选择 Python 脚本');
    reset(doc.name,doc.source,doc);
    setStatus('已打开 · '+doc.name);
  });
  $('pySave').onclick = () => action(async () => {
    const ticket = version;
    const doc = await api.rpc('program_save',{program:draft(), revision});
    id = doc.id;
    revision = doc.revision;
    clean = JSON.stringify([doc.name,doc.source]);
    if (ticket===version) name.value = doc.name;
    mark();
    setStatus(ticket===version ? '已保存 · 版本 '+revision : '已保存提交时的脚本，仍有新修改');
    await list(id);
  });
  $('pyDelete').onclick = () => action(async () => {
    const p = scripts.find(p => p.id===select.value);
    if (!p) throw Error('请选择已保存脚本');
    if (!await window.PiArmWorkspace.confirm('删除脚本「'+p.name+'」？','删除脚本')) return;
    await api.rpc('program_delete',{id:p.id, revision:p.revision});
    if (p.id===id) { id = undefined; revision = 0; clean = null; mark(); }
    setStatus('已删除保存的脚本，编辑区内容已保留');
    await list();
  });
  $('pyImport').onchange = e => {
    const file = e.target.files[0];
    e.target.value = '';
    if (!file) return;
    action(async () => {
      if (file.size>65536) throw Error('请导入不超过 16384 个字符的 UTF-8 源码');
      const ticket = version;
      const code = new TextDecoder('utf-8',{fatal:true}).decode(await file.arrayBuffer());
      if (code.includes('\0') || code.length>source.maxLength) throw Error('脚本过长或包含无效字符');
      if (version===ticket && await allowed()) reset(file.name.replace(/\.py$/i,'').slice(0,80),code,null,true);
    });
  };
  $('pyExport').onclick = () => api.download(source.value,(name.value.trim()||'program')+'.py','text/x-python;charset=utf-8');

  function describe(row) {
    if (row.type === 'wait') return '等待 '+row.seconds+' s';
    if (row.type === 'log') return '输出　'+row.text;
    if (row.type === 'movej') return 'MoveJ　'+row.params.target.join(' / ')+'°';
    return 'J'+row.params.joint_id+' → '+Number(row.preview_deg.toFixed(5))+'°　'+row.params.max_speed+' °/s';
  }
  function stopPlayback() {
    clearInterval(timer);
    timer = null;
    $('pyPlay').textContent = '播放';
    controls();
  }
  function seek(value) {
    const rows = $('pyRows'), row = rows.children[value-1];
    if (!row) return;
    rows.querySelector('.current')?.classList.remove('current');
    row.classList.add('current');
    rows.scrollTop = row.offsetTop-rows.clientHeight/2;
    $('pySeek').value = value;
    $('pyCounter').textContent = value+' / '+rows.children.length;
    playingLine = Number(row.dataset.line);
    gutter();
    const y = (playingLine-1)*24;
    if (y < source.scrollTop || y > source.scrollTop+source.clientHeight-48)
      source.scrollTop = Math.max(0,y-72);
  }
  function play() {
    if (timer) return stopPlayback();
    const length = $('pyRows').children.length;
    if (!length) return;
    seek(Number($('pySeek').value) >= length ? 1 : Number($('pySeek').value));
    $('pyPlay').textContent = '暂停';
    timer = setInterval(() => {
      const next = Number($('pySeek').value)+1;
      if (next <= length) seek(next);
      if (next >= length) stopPlayback();
    },400);
    controls();
  }
  $('pyPlay').onclick = play;
  $('pySeek').oninput = e => { stopPlayback(); seek(Number(e.target.value)); };
  async function preview(simulate) {
    const ticket = version;
    stopPlayback();
    errorLine = playingLine = null;
    gutter();
    $('pyRows').replaceChildren();
    $('pyPlaybar').hidden = true;
    $('pySummary').textContent = '检查通过后显示本次预览。';
    const data = await api.rpc('program_validate',{program:draft()});
    if (ticket!==version) return;
    const rows = data.steps;
    showPane('Plan');
    $('pySummary').textContent = '预计 '+rows.length+' 步 · 目标到位后推算角度，按步回放，不模拟物理过程。'+
      (data.dynamic ? '电流和力矩使用预览快照。正式运行按实时反馈判断，分支可能不同。' : '');
    const frag = document.createDocumentFragment();
    rows.forEach((r,i) => {
      const b = document.createElement('button'), badge = document.createElement('span');
      b.dataset.line = r.line;
      badge.textContent = 'L'+r.line;
      b.append(badge,describe(r));
      b.onclick = () => {stopPlayback(); seek(i+1); locate(r.line);};
      frag.append(b);
    });
    $('pyRows').replaceChildren(frag);
    $('pyPlaybar').hidden = !rows.length;
    $('pySeek').max = Math.max(1,rows.length);
    $('pySeek').value = 1;
    $('pyCounter').textContent = rows.length+' 步';
    setStatus((simulate?'模拟':'检查')+'通过 · 共 '+rows.length+' 步，未下发任何运动指令');
    if (simulate && !panel.hidden) play();
  }
  $('pyValidate').onclick = () => action(() => preview(false));
  $('pySimulate').onclick = () => action(() => preview(true));
  $('pyStart').onclick = () => action(async () => {
    const ticket = version, doc = draft(), type = state?.hardware_type;
    if (type==='real' && !await window.PiArmWorkspace.confirm('将按当前源码在实机运行「'+doc.name+'」，断开网页后仍将继续。','启动实机脚本')) return;
    if (ticket!==version || panel.hidden || document.body.dataset.view!=='programs' ||
        type!==state?.hardware_type || !gate.permitted || timer) throw Error('脚本或控制状态已变化，请重新核对');
    const run = await api.start(doc);
    showPane('Log');
    $('pyRunName').textContent = run.name+' · 正在启动';
    $('pyOutput').textContent = '';
    setStatus('已启动 · '+run.run_id);
  });
  async function updateLog(frozen, run) {
    const key = [run.run_id,run.status,run.step_index].join('/');
    if (polling || key===lastPoll || Date.now()-lastAt<400) return;
    polling = true;
    lastAt = Date.now();
    try {
      const live = await api.rpc('execution_state');
      if (live.run_id !== run.run_id || live.run_id !== state?.execution?.run_id) return;
      lastPoll = [live.run_id, live.status, live.step_index].join('/');
      const status = {STARTING:'正在启动',RUNNING:'运行中',PAUSING:'正在暂停',PAUSED:'已暂停',STOPPING:'正在停止',
        SUCCEEDED:'已完成',CANCELED:'已停止',FAILED:'失败',INTERRUPTED:'已中断'}[live.status] || live.status;
      $('pyRunName').textContent = frozen.name+' · '+status+(live.line?' · 第 '+live.line+' 行':'')+
        (frozen.snapshot?.source!==source.value?' · 运行版本与编辑区不同':'');
      $('pyOutput').textContent = (live.script_log||[]).map(x=>'L'+x.line+'  '+x.text).join('\n')+
        (live.message?'\n'+live.message:'')+'\n\n最近 20 条输出 · 完整记录见运行历史';
    } catch {
      $('pyRunName').textContent = '暂时无法读取日志，将自动重试';
    } finally { polling = false; }
  }
  window.PiArmPython = {
    refresh(next,nextGate,frozen) {
      state = next;
      gate = nextGate;
      if (!panel.hidden) {
        controls();
        if (frozen && document.body.dataset.view==='programs') updateLog(frozen,next.execution);
      }
    }
  };
  reset(...examples.sweep);
})();
