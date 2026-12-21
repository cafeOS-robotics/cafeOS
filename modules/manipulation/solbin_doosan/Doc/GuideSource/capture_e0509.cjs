const fs=require('fs');
const path=require('path');
const os=require('os');
const {spawn}=require('child_process');
const output=path.resolve(process.argv[2]||'work');
const base=process.env.E0509_GUIDE_URL||'http://127.0.0.1:8765';
const profile=fs.mkdtempSync(path.join(os.tmpdir(),'e0509-guide-chrome-'));
fs.mkdirSync(output,{recursive:true});
const chrome=spawn('/usr/bin/google-chrome',['--headless','--no-sandbox','--no-first-run','--disable-background-networking','--disable-dev-shm-usage','--remote-debugging-port=19293','--user-data-dir='+profile,'--window-size=1125,2900','about:blank'],{stdio:'ignore'});
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
(async()=>{
 let ws;
 try{
  let list;
  for(let i=0;i<70;i++){try{list=await (await fetch('http://127.0.0.1:19293/json/list')).json();if(list.length)break}catch{}await sleep(150)}
  const target=list.find(x=>x.type==='page');
  ws=new WebSocket(target.webSocketDebuggerUrl);
  await new Promise((r,j)=>{ws.onopen=r;ws.onerror=j});
  let seq=1;const pending=new Map();
  ws.onmessage=event=>{const m=JSON.parse(event.data);if(pending.has(m.id)){const {r,j}=pending.get(m.id);pending.delete(m.id);m.error?j(m.error):r(m.result)}};
  const call=(method,params={})=>new Promise((r,j)=>{const id=seq++;pending.set(id,{r,j});ws.send(JSON.stringify({id,method,params}))});
  await call('Page.enable');
  // Screenshot-only browser: prevent even automatic focus-loss/cancel POSTs
  // from reaching a real robot while inspecting the interface.
  await call('Page.addScriptToEvaluateOnNewDocument',{source:`(()=>{
    const original=window.fetch.bind(window);
    window.fetch=(input,options={})=>{
      const method=(options.method||input?.method||'GET').toUpperCase();
      if(method!=='GET'&&method!=='HEAD')return Promise.resolve(new Response(JSON.stringify({ok:false,message:'Guide capture: read only'}),{headers:{'Content-Type':'application/json'}}));
      return original(input,options);
    };
  })()`});
  await call('Emulation.setDeviceMetricsOverride',{width:1125,height:2900,deviceScaleFactor:1,mobile:false});
  const expression=`(()=>{
    const rect=el=>{const r=el.getBoundingClientRect();return {x:r.x+scrollX,y:r.y+scrollY,w:r.width,h:r.height,text:el.innerText||el.textContent||el.value||''}};
    const items={};const put=(key,el)=>{if(el){const r=rect(el);if(r.w&&r.h)items[key]=r;}};
    document.querySelectorAll('button[id],button[data-key],input[id],select[id],#cards,.guide-link,.screen,#robotstate,#tcp,#joints,#planning,#collision,#bringupStatus,#notice,#connectionSteps,#connectionSummary,summary,#gripperStatus,#gripperFeedback,#gripperGapReadout,header,.camera .bar,#recordStatus,#recordCurrent,#recordDownloads,#jogInputMode,#jointJogKeys,#jointKeyGrid,#manualPosture,#motionStatus,#motionFeedback,#jointTargets,#jointFeedback').forEach(el=>put(el.id||el.dataset.key||el.className||el.tagName,el));
    const sections={connection:'.connection-panel',cameraPanel:'.camera',recordingPanel:'.recording-panel',controlGrid:'.grid',jointPanel:'.joint-control',planningPanel:'#planning',gripperPanel:'#gripperStatus'};
    for(const [key,selector] of Object.entries(sections)){const el=document.querySelector(selector);put(key,el?.closest('section')||el)}
    put('controlGrid',document.querySelector('.grid'));
    document.querySelectorAll('#cards .card').forEach((el,i)=>put('status'+i,el));
    document.querySelectorAll('#recordDownloads a').forEach((el,i)=>put('download'+i,el));
    document.querySelectorAll('.joint-target').forEach((el,i)=>{put('jointRow'+i,el);put('jointActual'+i,el.querySelector('.actual'));put('jointMove'+i,el.querySelector('button'))});
    return {width:document.documentElement.scrollWidth,height:Math.ceil(document.querySelector('main').getBoundingClientRect().bottom+22),items};
  })()`;
  async function capture(name,expr=expression){
    const result=await call('Runtime.evaluate',{expression:expr,returnByValue:true});
    const data=result.result.value;
    const png=await call('Page.captureScreenshot',{format:'png',captureBeyondViewport:true,clip:{x:0,y:0,width:1125,height:data.height,scale:1}});
    fs.writeFileSync(path.join(output,name+'.png'),Buffer.from(png.data,'base64'));
    fs.writeFileSync(path.join(output,name+'_rects.json'),JSON.stringify(data,null,2));
    console.log(name,data.width,data.height,Object.keys(data.items).length);
    return data;
  }
  await call('Page.navigate',{url:base+'/'});
  await sleep(2000);
  await capture('actual');
  await call('Runtime.evaluate',{expression:"(()=>{const select=document.querySelector('#jogInputMode');if(select){select.value='joint';select.dispatchEvent(new Event('change'));}})()"});
  await sleep(250);
  await capture('joint');
  await call('Runtime.evaluate',{expression:"(()=>{const select=document.querySelector('#jogInputMode');if(select){select.value='cartesian';select.dispatchEvent(new Event('change'));}document.querySelector('details').open=true})()"});
  await sleep(250);
  await capture('settings');
  const report=await call('Runtime.evaluate',{expression:"document.querySelector('#recordDownloads a')?.href",returnByValue:true});
  const replayUrl=process.env.E0509_GUIDE_REPORT||report.result.value;
  if(replayUrl?.endsWith('report.html')){
    await call('Page.navigate',{url:replayUrl});
    await sleep(1200);
    if(process.env.E0509_GUIDE_SEEK){
      await call('Runtime.evaluate',{expression:'document.querySelector("video").currentTime='+Number(process.env.E0509_GUIDE_SEEK)});
      await sleep(400);
    }
    await capture('replay',`(()=>{
      const items={};function put(key,el){const r=el.getBoundingClientRect();items[key]={x:r.x,y:r.y,w:r.width,h:r.height,text:el.innerText||''};}
      put('video',document.querySelector('video'));put('detail',document.querySelector('#detail'));put('time',document.querySelector('#time'));put('values',document.querySelector('#values'));put('charts',document.querySelector('#charts'));put('currentChart',document.querySelector('.wide'));put('jointCharts',document.querySelector('.charts'));put('links',document.querySelector('header > div:last-child'));
      document.querySelectorAll('#charts .card').forEach((el,i)=>put('chart'+i,el));
      return{width:1125,height:Math.ceil(document.querySelector('main').getBoundingClientRect().bottom+10),items}
    })()`);
  }
 }finally{ws?.close();chrome.kill('SIGTERM')}
})().catch(e=>{console.error(e);process.exitCode=1});
