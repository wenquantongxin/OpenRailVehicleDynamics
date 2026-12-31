// Installed only in the private, isolated --check-modeling session. Exercise
// the React UI, including the WebKit transport, without touching real projects.
(() => {
  const report = { stage: 'starting', passed: [] };
  const send = () => window.webkit.messageHandlers.orvd.postMessage({route:'checks', json:JSON.stringify(report)});
  const stop = (error) => {
    if (report.finished) return;
    report.failed = String(error);
    report.alerts = all('[role=alert],.open-problem,.result-error,.action-refusal').map(el=>el.textContent.slice(0,200));
    report.finished = true;
    void send();
  };
  const find = selector => document.querySelector(selector);
  const all = selector => Array.from(document.querySelectorAll(selector));
  const button = text => all('button').find(e => e.textContent.includes(text) && !e.disabled && e.getAttribute('aria-disabled') !== 'true');
  const delay = ms => new Promise(resolve => setTimeout(resolve, ms));
  const wait = async (what, lookup, limit=10000) => {
    let t = performance.now();
    while (performance.now() - t < limit) {
      const item = lookup();
      if (item) return item;
      await delay(65);
    }
    throw new Error(what);
  };
  const check = (value, message) => { if (!value) throw new Error(message); };
  const pass = async label => { report.passed.push(label); report.stage=label; await send(); };
  const change = (field,text) => {
    Object.getOwnPropertyDescriptor(HTMLInputElement.prototype,'value').set.call(field,text);
    field.dispatchEvent(new Event('input',{bubbles:true}));
  };
  const selectSpring = async () => {
    const search = await wait('tree filter',()=>find('.tree-panel input[type=search]:not(:disabled)'));
    change(search,'front_leading_right_primary_suspension');
    (await wait('primary suspension',()=>find('[data-element="translational_spring_damper:front_leading_right_primary_suspension"] .row-label'))).click();
    await wait('stiffness inputs', vertical);
  };
  const vertical = () => all('[data-property="stiffness_newtons_per_meter"] input')[2];
  const isValue = x => () => vertical() && Number(vertical().value) === x;
  const click = async text => (await wait(text, () => button(text))).click();
  window.addEventListener('error', e => { if (e.message) stop(e.message); });
  window.addEventListener('unhandledrejection', e => stop(e.reason));
  async function run() {
    report.viewport=[innerWidth,innerHeight];
    check(innerWidth > innerHeight, 'landscape');
    await send();
    const canvas = await wait('GZ18 did not render',()=>find('.edited-name')?.textContent==='GZ18' && find('.viewport canvas'),20000);
    check(canvas.clientWidth>150 && canvas.clientHeight>100 && canvas.getContext('webgl2') && !canvas.getContext('webgl2').isContextLost(), 'WebGL');
    report.canvas = [canvas.clientWidth,canvas.clientHeight];
    await pass('GZ18 + WebGL');
    await selectSpring();
    check(isValue(1400000)(), 'initial Z stiffness');
    const input = vertical();
    input.scrollIntoView({block:'center'});
    await delay(150);
    report.withProperties=[canvas.clientWidth,canvas.clientHeight,find('.app').scrollWidth];
    check(canvas.clientWidth>120 && find('.app').scrollWidth <= innerWidth+1,'expanded columns');
    await pass('primary suspension');
    change(input,'1450000');
    await delay(100);
    input.dispatchEvent(new KeyboardEvent('keydown',{key:'Enter', bubbles:true}));
    await wait('editing did not commit',()=>button('撤销') && find('.unsaved-mark') && isValue(1450000)());
    await pass('edit 1450000');
    await click('撤销');
    await wait('undo change',isValue(1400000));
    await pass('undo 1400000');
    await click('重做');
    await wait('redo change',isValue(1450000));
    await pass('redo 1450000');
    await delay(900);
    await click('另存为');
    const name = await wait('save as',()=>find('.save-as-dialog input'));
    change(name,'ORVDCheck');
    await delay(100);
    find('.save-as-dialog form').requestSubmit();
    await wait('project not saved',()=>find('.edited-name')?.textContent==='ORVDCheck' && !find('.save-as-dialog'));
    await pass('save');
    await click('新建/打开');
    const saved = await wait('project list',()=>all('.project-choice').find(e=>e.textContent==='ORVDCheck'));
    saved.click();
    await wait('open saved project',()=>!find('.open-stage') && find('.edited-name')?.textContent==='ORVDCheck');
    await selectSpring();
    await wait('reopened value',isValue(1450000));
    await pass('reopen 1450000');
    const play = await wait('check/Run',()=>all('.job-buttons button').find(e=>e.textContent.includes('运行')&&e.getAttribute('aria-disabled')!=='true'));
    play.click();
    await wait('job publication',()=>button('查看结果'),45000);
    report.job = find('.job-timing')?.textContent;
    await pass('check + simulation');
    await delay(600);
    await click('查看结果');
    await wait('scene',()=>find('.recorded-scene-viewport canvas'));
    await wait('result channels',()=>find('.result-quantities input'));
    const frame = () => find('.playback-frame output')?.textContent;
    const first = await wait('first frame',frame);
    await click('播放');
    await wait('next frame',()=>frame() && frame()!==first);
    button('暂停')?.click();
    report.frames=[first,frame()];
    await pass('playback');
    const quantity = find('.result-quantities input');
    if (!quantity.checked) quantity.click();
    await wait('result plot',()=>find('.result-plot svg'));
    await pass('curves');
    report.externalRequests = performance.getEntriesByType('resource').filter(entry => /^https?:/.test(entry.name)).length;
    check(report.externalRequests===0,'unexpected network request');
    report.finished = true;
    await send();
  }
  window.addEventListener('load', () => run().catch(stop), {once:true});
})();
