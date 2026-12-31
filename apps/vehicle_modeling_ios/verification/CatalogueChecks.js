(async function () {
  const report = {stage:'loading', opened:[], failed:{}};
  const notify = () => window.webkit.messageHandlers.orvd.postMessage({route:'checks', json:JSON.stringify(report)});
  const wait = ms => new Promise(resolve=>setTimeout(resolve,ms));
  const until = async (fn, timeout=8000) => {
    for (let t=0;t<timeout;t+=100) { const result=fn(); if (result) return result; await wait(100); }
    throw Error('Timeout');
  };
  const get = s => document.querySelector(s);
  const all = s => Array.from(document.querySelectorAll(s));
  const button = name => all('button').find(b=>b.textContent.includes(name)&&b.getAttribute('aria-disabled')!=='true');
  const open = async () => {
    if (!get('.open-stage')) (await until(()=>button('新建/打开'))).click();
    await until(()=>get('.choice-tag'));
  };
  try {
    await until(()=>get('.edited-name')?.textContent==='GZ18'&&get('.viewport canvas'),20000);
    await open();
    const names=all('.choice-tag').map(el=>el.textContent);
    if (names.length!==14) throw Error('Missing choices');
    report.viewport=[innerWidth,innerHeight];
    report.columns=all('.open-column').map(e=>[e.clientWidth,e.scrollWidth]);
    for (const name of names.filter(n=>n!=='three_car').concat('three_car')) {
      report.stage=name;
      await notify();
      try {
        await open();
        const tag=all('.choice-tag').find(e=>e.textContent===name);
        tag.closest('button').scrollIntoView({block:'center'});
        tag.closest('button').click();
        await until(()=>!get('.open-stage')||get('.action-refusal'));
        if (get('.open-stage')) throw Error(get('.action-refusal').textContent);
        await until(()=>get('.edited-name')&&!get('.app.opening'));
        await wait(150);
        report.opened.push(name);
      } catch (e) {report.failed[name]=String(e);}
    }
    report.stage='three_car_run';
    await notify();
    (await until(()=>get('.job-buttons button:not([aria-disabled=true])'))).click();
    await until(()=>button('查看结果'),30000);
    report.job=get('.job-timing').textContent;
    report.stage='finished';
  } catch (e) { report.failed[report.stage]=String(e); }
  report.finished=true;
  await notify();
})();
