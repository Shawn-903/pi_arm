/* 历史记录按本地日期筛选，导出使用服务端保留的原始数据。 */
window.PiArmHistory = {
  attach({history, rpc, download, labels, statuses}) {
    const $ = id => document.getElementById(id);
    const list = $('historyList'), detail = $('historyDetail');
    const node = (tag,text) => {
      const el=document.createElement(tag);
      el.textContent=text;
      return el;
    };
    const action = (title, onClick) => {
      const b=node('button',title);
      b.onclick=async()=>{
        b.disabled=true;
        try { await onClick(); }
        catch(e){ window.PiArmWorkspace.warn(e.message); }
        finally { b.disabled=false; }
      };
      return b;
    };
    const controls = document.createElement('div');
    controls.className = 'run-filters';
    controls.innerHTML = `<input type="search" id="runQuery" placeholder="搜索名称或运行编号" aria-label="搜索运行记录">
      <input type="date" id="runDate" aria-label="本地运行日期">
      <select id="runState" aria-label="运行结果"><option value="">全部结果</option></select>
      <span id="matchCount"></span>`;
    history.querySelector('.history-workspace').before(controls);
    Object.entries(statuses).forEach(([k,t])=>$('runState').add(new Option(t,k)));
    let runs=[], shown, compared, ticket=0;
    const localDay = d => [d.getFullYear(),String(d.getMonth()+1).padStart(2,'0'),String(d.getDate()).padStart(2,'0')].join('-');
    const names={vel:'关节速度 °/s',acc:'关节加速度 °/s²',linear_vel:'直线速度 mm/s',linear_acc:'直线加速度 mm/s²',
      angular_vel:'角速度 °/s',angular_acc:'角加速度 °/s²',target:'目标',targets:'目标',max_speed:'速度 °/s',
      output_speed_limit:'输出轴限速 °/s',delta:'增量',axis:'轴索引',space:'空间',seconds:'等待 s',
      joint_id:'关节',target_angle:'目标角度 °',origin_deg:'起点 °',count:'单程步数',cycles:'往返轮数',dwell_s:'每步停留 s'};
    function params(step) {
      if(!step) return '无对应步骤';
      if(step.type==='log') return step.text;
      const values=step.type==='wait'?{seconds:step.seconds}:{...step.params};
      if (Number.isFinite(step.origin_deg)) values.origin_deg=step.origin_deg;
      if (values.joint_id) values.joint_id='J'+values.joint_id;
      return Object.entries(values).sort(([a],[b])=>a.localeCompare(b)).filter(([key])=>!['request_id','session_id'].includes(key)).map(([k,v])=>{
        const value=Array.isArray(v)?v.join(' / '):typeof v==='object'?JSON.stringify(v):v;
        return `${names[k]||k}  ${value}`;
      }).join(' · ');
    }
    function show() {
      const {run,steps} = shown;
      const title = node('h3',run.name);
      const bad = steps.find(s=>s.status==='FAILED'||s.status==='INTERRUPTED');
      const stop = run.stop_confirmed?'已确认':run.stop_unconfirmed?'未确认':'无确认记录';
      detail.replaceChildren(title,node('p',`运行编号 ${run.run_id} · ${statuses[run.status]||run.status} · 停止确认 ${stop}`));
      if (run.message) detail.append(node('p',run.message));
      if (run.program_kind==='python' && run.snapshot?.source) {
        const source=document.createElement('details');
        source.append(node('summary','本次运行的 Python 源码'),node('pre',run.snapshot.source));
        detail.append(source);
      }
      if (bad) detail.append(action('定位失败步骤 '+bad.index,()=>detail.querySelector('.run-error')?.scrollIntoView({block:'center'})));
      if (compared) {
        detail.append(node('p',`按步骤序号比较 · ${compared.run.name} · ${compared.run.started_at}`),
          action('结束对比',()=>{compared=null; show();}));
      }
      const ref=new Map((compared?.steps||[]).map(step=>[step.index,step]));
      const rows=document.createDocumentFragment();
      for(const s of steps) {
        const card=node('article',''), other=ref.get(s.index);
        if (['FAILED','INTERRUPTED'].includes(s.status)) card.className='run-error';
        card.append(node('strong',`步骤 ${s.index}  ·  ${labels[s.type]||s.type}  ·  ${statuses[s.status]||s.status}`),
          node('p',`${s.line?'第 '+s.line+' 行  ·  ':''}任务 ${s.task_id||'—'}  ·  ${Number(s.elapsed_s||0).toFixed(3)} s`),
          node('div',params(s)));
        if (s.message) card.append(node('div',s.message));
        if (compared) {
          const equal=other && other.type===s.type && params(other)===params(s);
          const text=node('p',equal?'参数相同':`对比记录　${labels[other?.type]||''} ${params(other)}`);
          text.className=equal?'':'difference';
          card.append(text);
        }
        rows.append(card);
      }
      if(compared?.steps.length>steps.length) rows.append(node('p',`对比记录多 ${compared.steps.length-steps.length} 步`));
      detail.append(rows);
      detail.scrollTop=0;
    }
    async function open(run, compare) {
      const id=++ticket;
      const data=await rpc('run_get',{run_id:run.run_id});
      if (id!==ticket) return;
      if(compare && shown) compared=data;
      else {shown=data;compared=null;}
      show();
      render();
    }
    function render() {
      const search=$('runQuery').value.trim().toLowerCase(), day=$('runDate').value, status=$('runState').value;
      const filtered=runs.filter(r=>(!day || day===localDay(new Date(r.started_at))) && (!status || status===r.status) &&
        (r.name+' '+r.run_id).toLowerCase().includes(search));
      $('matchCount').textContent=`${filtered.length} / 最近 ${runs.length} 条`;
      list.replaceChildren();
      if (!filtered.length) list.append(node('p','没有匹配的记录'));
      for(const run of filtered) {
        const row=node('div','');
        row.classList.toggle('selected',shown?.run.run_id===run.run_id);
        row.append(node('strong',run.name),node('span',`${new Date(run.started_at).toLocaleString()} · ${statuses[run.status]||run.status}`),
          action('详情',()=>open(run,false)));
        if (shown && run.run_id!==shown.run.run_id) row.append(action('对比参数',()=>open(run,true)));
        for(const format of ['json','csv']) row.append(action('导出 '+format.toUpperCase(),async()=>{
          const data=await rpc('run_export',{run_id:run.run_id,format});
          download(data.content,`pi-arm-${run.run_id}.${format}`,format==='csv'?'text/csv':'application/json');
        }));
        list.append(row);
      }
    }
    controls.oninput=render;
    $('historyRefresh').onclick=async()=>{
      try {
        runs=(await rpc('run_list')).runs;
        ++ticket;
        shown=compared=null;
        detail.textContent='选择记录查看详情，然后可与另一条记录对比。';
        render();
      } catch(e) {window.PiArmWorkspace.warn(e.message);}
    };
  }
};
