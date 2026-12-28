const $=id=>document.getElementById(id);
let state={},busy=false,bringupBusy=false,gripperPrefsLoaded=false,refreshing=false,armPending=false,heartbeatActive=false,approvalRevision=0,modePending=false,shownMode=null,heldJog=null,gripperBusy=false,targetUiRevision=0,targetUiPending=false;
const setKeyboardEnabled=enabled=>{ $('armed').checked=enabled; sessionStorage.setItem('keyboardEnabled',enabled?'1':'0'); };
setKeyboardEnabled(sessionStorage.getItem('keyboardEnabled')==='1');
const api=async(path,body)=>{const r=await fetch('/api/'+path,body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});return r.json()};
const notify=m=>{$('notice').textContent=m};
const motionFeedback=m=>{$('motionFeedback').textContent=m};
const executionApproved=()=>heartbeatActive&&state.motion_enabled;
const updateApprovalDisplay=()=>{
 const approved=executionApproved();
 const reason=(state.motion_blockers||[]).join(' · ')||state.disarm_reason||'실행 승인 필요';
 $('armMotion').textContent=approved?'실행 승인됨':state.disarm_reason?'실행 재승인':'실행 승인';
 $('armMotion').disabled=approved||armPending||!state.connected;
 $('motionStatus').textContent=(state.control_mode==='trial'?'초기 ±5 mm 시험 · ':'연속 수동 조종 · ')+(state.finite_motion_active?'지시된 목표 이동 실행 중 · Cancel/Esc로 중지':$('planOnly').checked?'계획 전용 · 실물 이동 없음':approved?'실물 실행 승인 활성':'실물 실행 중지 · '+reason);
};

const command=async(path,body={})=>{try{const r=await api(path,body);notify(r.message);return r}catch(e){notify(String(e))}};
const fmt=x=>typeof x==='number'&&Number.isFinite(x)?x.toFixed(2):'N/A';
const values=(el,items)=>{el.replaceChildren(...items.map(([k,v])=>{const d=document.createElement('div'),b=document.createElement('b');d.append(k);b.textContent=v;d.append(b);return d}))};
const jointRows=Array.from({length:6},(_,i)=>{
 const row=document.createElement('div');row.className='joint-target';
 const name=document.createElement('label');name.textContent='J'+(i+1);name.htmlFor='jointTarget'+i;
 const actual=document.createElement('span');actual.className='actual';actual.textContent='현재 —°';
 const input=document.createElement('input');input.id='jointTarget'+i;input.type='number';input.step='any';input.placeholder='목표 °';input.setAttribute('aria-label','J'+(i+1)+' 목표 각도');input.addEventListener('keydown',event=>{if(event.key==='Enter'){event.preventDefault();moveJoint(i)}});
 const button=document.createElement('button');button.textContent='이동';button.onclick=()=>moveJoint(i);
 row.append(name,actual,input,button);$('jointTargets').append(row);
 return {actual,input,button};
});
let jointInputsInitialized=false;
let pendingJointTargets={};
const jointFeedback=message=>{$('jointFeedback').textContent=message};
function refreshJointTargets(){
 const ready=state.connected&&state.joints;
 for(const [i,row] of jointRows.entries()){
  const name='joint_'+(i+1),rad=state.joints?.[name],limits=state.joint_limits_deg?.[name];
  row.actual.textContent='현재 '+(Number.isFinite(rad)?(rad*180/Math.PI).toFixed(2):'—')+'°';
  if(limits){row.input.min=limits[0];row.input.max=limits[1]}
 }
 if(ready&&!jointInputsInitialized){copyJointTargets('current');jointInputsInitialized=true}
}
function copyJointTargets(source){
 const values=source==='home'?state.config?.home_joint_degrees:jointRows.map((_,i)=>state.joints?.['joint_'+(i+1)]*180/Math.PI);
 if(!values||!values.every(Number.isFinite)){jointFeedback('관절 데이터 수신 대기');return}
 jointRows.forEach((row,i)=>row.input.value=Number(values[i].toFixed(2)));
 jointFeedback(source==='home'?'표준 Home 각도 입력 완료':'현재 각도 입력 완료');
}
$('jointCurrent').onclick=()=>copyJointTargets('current');
$('jointHomePreset').onclick=()=>copyJointTargets('home');
$('jointMoveAll').onclick=()=>moveJoint();
async function sendTarget(path,body,feedback){
 const revision=++targetUiRevision;
 targetUiPending=true;busy=true;
 try{
  feedback(state.finite_motion_active?'최신 목표 적용 · 이전 이동 정지 및 재계획 중…':'목표 경로 계산 및 '+(body.execute?'실행':'계획')+' 중…');
  const response=await api(path,body);
  if(revision===targetUiRevision){feedback(response?.message||'목표 명령 실패');notify(response?.message||'목표 명령 실패')}
 }catch(e){if(revision===targetUiRevision)feedback(String(e))}
 finally{if(revision===targetUiRevision){targetUiPending=false;busy=false;pendingJointTargets={}}}
}
async function moveJoint(index){
 if((busy&&!targetUiPending)||gripperBusy||heldJog||state.jog?.active){jointFeedback('이전 이동 정지 후 다시 실행하세요.');return}
 const execute=!$('planOnly').checked;
 if(execute&&(!executionApproved()||state.control_mode==='trial')){jointFeedback('일반 수동 조종 실행 승인을 먼저 확인하세요.');return}
 if(!execute&&targetUiPending){jointFeedback('이전 명령 처리 중');return}
 const rows=index===undefined?jointRows:[jointRows[index]];
 if(rows.some(row=>row.input.value.trim()===''||!row.input.checkValidity())){jointFeedback('허용 범위 내 목표 각도를 입력하세요.');return}
 let body;
 if(index===undefined){
  const targets=rows.map(row=>Number(row.input.value));pendingJointTargets=Object.fromEntries(targets.map((value,i)=>[i+1,value]));
  body={angles_deg:targets,execute,speed_mm_s:speed()};
 }else{
  const targets=targetUiPending&&execute?{...pendingJointTargets}:{};
  targets[index+1]=Number(rows[0].input.value);
  pendingJointTargets=targets;
  body={joint_targets:targets,execute,speed_mm_s:speed()};
 }
 await sendTarget('joint/move',body,jointFeedback);
}
async function refresh(){if(refreshing)return;refreshing=true;const revision=approvalRevision;try{const next=await api('status');if(revision!==approvalRevision||armPending){next.motion_enabled=state.motion_enabled;next.disarm_reason=state.disarm_reason;}else if(heartbeatActive&&!next.motion_enabled){heartbeatActive=false;$('motionFeedback').textContent='실행 승인 해제 · '+(next.disarm_reason||next.motion_blockers?.join(' · ')||'상태 확인 필요');}state=next;if(!gripperPrefsLoaded&&state.config.gripper?.connection_verified){$('gripperId').value=state.config.gripper.device_id;$('gripperBaud').value=state.config.gripper.baud_rate;$('legacyFlange').checked=state.config.gripper.legacy_open;gripperPrefsLoaded=true}if(state.config.mode==='simulation'){document.querySelector('.badge').textContent='SIMULATION · 모의 실행';if(!state.attached){$('host').value='127.0.0.1';$('ns').value='e0509_sim'}}const items=[['Robot',state.connected?'연결 확인':state.ros_joint_fresh?'ROS 수신 · 실물 미확인':'연결 대기',state.connected],['Gripper',state.gripper_checking?'응답 확인 중':state.gripper_state?(state.gripper_state.partial?'모델 응답 · 일부 상태 미확인':'응답 확인'):state.gripper_error?'응답 실패':'미확인',!!state.gripper_state],['Camera',state.camera_connected?'수신 중':'대기',state.camera_connected],['MoveIt 2',state.moveit?'서비스 확인':'대기',state.moveit],['ROS 2',state.ros_joint_fresh?'관절 수신 '+fmt(state.hz)+' Hz':'웹 노드 활성',state.ros]];
$('cards').replaceChildren(...items.map(([name,value,good])=>{const d=document.createElement('div');d.className='card';const s=document.createElement('small');s.textContent=name;const b=document.createElement('span');b.className=good?'good':'bad';b.textContent='● '+value;d.append(s,b);return d}));
values($('tcp'),['X mm','Y mm','Z mm','Rx °','Ry °','Rz °'].map((k,i)=>[k,fmt(state.network_verified?state.tcp?.[i]:null)]));
refreshJointTargets();
values($('joints'),Array.from({length:6},(_,i)=>{let k='joint_'+(i+1),x=state.joints?.[k],v=state.velocities?.[k];return ['J'+(i+1),fmt(x==null?null:x*180/Math.PI)+'° / '+fmt(v==null?null:v*180/Math.PI)+'°/s']}));
$('planning').textContent=state.planning;$('collision').textContent=state.planning.includes('성공')?(state.tool_model?.valid?'계획 단계 검사 완료 · 장착 충돌 모델':'계획 단계 검사 완료 · 모델 확인 필요'):'미평가';
$('caminfo').textContent=state.camera_connected?state.camera.resolution+' · '+fmt(state.camera.fps)+' FPS'+(state.camera.target_fps?' / 목표 '+state.camera.target_fps+' FPS':'')+(state.camera.lag_ms!=null?' · 지연 '+fmt(state.camera.lag_ms)+' ms':''):state.camera_error?'영상 연결 오류 · '+state.camera_error:'영상 대기';
if(state.camera_source&&Array.from($('devices').options).some(option=>option.value===state.camera_source))$('devices').value=state.camera_source;
$('placeholder').hidden=state.camera_connected;$('view').hidden=!state.camera_connected;
if(state.camera_connected&&!$('view').getAttribute('src'))$('view').setAttribute('src','/camera.mjpg');
if(!state.camera_connected&&$('view').getAttribute('src'))$('view').removeAttribute('src');
updateRecording();
const estimatedGap=state.gripper_state?.gap_mm_estimated;
$('gripperGapReadout').textContent=Number.isFinite(estimatedGap)?'현재 추정 '+estimatedGap.toFixed(1)+' mm':'현재 간격 — mm';
$('gripperFeedback').textContent=state.gripper_checking?'RS485 응답 확인 중…':state.gripper_error?'연결 실패 · '+state.gripper_error:state.gripper_state?(state.gripper_state.partial?'모델 응답 확인 · '+state.gripper_state.read_error:'그리퍼 실제 상태 확인 완료'):'Check Gripper로 실제 장치 응답을 확인하세요.';$('gripperStatus').textContent=JSON.stringify({flange:state.flange_config,gripper:state.gripper_state},null,2);$('robotstate').textContent=state.state_label+' / '+state.mode_label+' · Last Alarm '+(state.alarm?.index??'N/A');
const b=state.bringup||{};const labels={running:'실행 중',stopped:'중지',starting:'시작 중',stopping:'종료 중',restarting:'재시작 중',connecting:'연결 중',external_node:'외부 컨트롤러 실행 중',disabled:'시뮬레이션'};
$('bringupStatus').textContent='Bringup: '+(labels[b.state]||'확인 중')+(b.processes?.length?' · PID '+b.processes.map(p=>p.pid).join(', '):'')+' · '+(b.message||'');
$('robotConnect').disabled=bringupBusy||['starting','stopping','restarting','connecting'].includes(b.state);
$('connectionSummary').textContent=b.stage||(state.connected?'로봇 연결 확인 · '+state.state_label:'로봇 연결 대기 · '+(labels[b.state]||'확인 중'));
const phases=[['Bringup',b.controller],['TCP',state.network_verified||state.config.mode==='simulation'],['ROS',state.connected],['MoveIt',state.moveit],['Controller',state.action_ready&&state.controllers?.dsr_moveit_controller==='active'],['Servo',state.jog?.ready],['Gripper',!!state.gripper_state]];
$('connectionSteps').replaceChildren(...phases.map(([name,ready])=>{const span=document.createElement('span');span.className=ready?'phase ready':'phase';span.textContent=name+' · '+(ready?'확인':'대기');return span}));
$('stopBringup').disabled=bringupBusy||b.state!=='running'||b.processes?.length!==1;
$('restartBringup').disabled=$('stopBringup').disabled;
updateApprovalDisplay();
const posture=state.manual_posture;
$('manualPosture').textContent=(posture?.message||'수동 조종 자세 확인 대기')+(Number.isFinite(posture?.tilt_deg)?' · 하향 편차 '+posture.tilt_deg.toFixed(1)+'°':'');
$('manualPosture').style.color=posture?.allowed?'#82d5b3':'#e4b079';
if(state.config.jog){$('jogSpeed').max=state.config.jog.max_speed_mm_s;}
if(!modePending&&shownMode!==state.control_mode){
 shownMode=state.control_mode;
 $('controlMode').value=shownMode;
 $('jogSpeed').disabled=shownMode==='trial';
}
$('controlMode').disabled=modePending||busy||armPending||!!heldJog||state.config.mode==='simulation';
}catch(e){heartbeatActive=false;state.motion_enabled=false;notify('백엔드 통신 연결 끊김')}finally{refreshing=false}}
let recordCommandPending=false;
function updateRecording(){
 const r=state.recording||{},active=r.state==='recording',finalizing=r.state==='finalizing';
 $('recordStart').disabled=recordCommandPending||active||finalizing||!state.connected||!state.camera_connected;
 $('recordStop').disabled=recordCommandPending||!active;
 $('recordStatus').textContent=active?'● 녹화 중 · '+r.elapsed+'초 · 표본 '+r.samples+'개':finalizing?'보고서 생성 중':r.state==='done'?'녹화 완료 · '+r.elapsed+'초 · '+r.samples+'개 표본':r.state==='error'?'녹화 오류 · '+r.error:'녹화 대기';
 $('recordStatus').style.color=active?'#f09390':'';
 $('recordCurrent').textContent='그리퍼 전류 '+(Number.isFinite(state.gripper_current_ma)?state.gripper_current_ma.toFixed(0):'—')+' mA';
 const files=r.files||{},labels={replay:'영상·그래프 동시 재생',report:'Excel 보고서',video:'탑뷰 MP4 영상',csv:'초당 데이터 CSV'};
 $('recordDownloads').replaceChildren(...Object.entries(files).map(([key,url])=>{const a=document.createElement('a');a.href=url;a.textContent=labels[key];if(key==='replay'){a.target='_blank';a.rel='noopener'}return a}));
}
async function recordAction(action){
 if(recordCommandPending)return;
 recordCommandPending=true;updateRecording();
 try{const r=await command('recording/'+action);if(r?.recording)state.recording=r.recording}
 finally{recordCommandPending=false;await refresh();updateRecording()}
}
$('recordStart').onclick=()=>recordAction('start');
$('recordStop').onclick=()=>recordAction('stop');
async function scan(){const list=await api('devices');$('devices').replaceChildren(...list.map(x=>new Option(x.label,x.id)));if(!list.length)$('devices').append(new Option('RGB 장치 없음',''));const source=state.camera_source;if(source&&list.some(x=>x.id===source))$('devices').value=source}
async function robotConnect(){
 if(bringupBusy)return;
 if(state.finite_motion_active){motionFeedback('진행 중인 목표 이동 완료 후 연결하세요.');return}
 let approved=false;
 if(state.config?.mode!=='simulation'&&(state.bringup?.state==='stopped'||$('host').value!==state.config?.host||$('ns').value!==state.config?.namespace)){
  approved=confirm('작업 반경이 안전하며 Bringup 시작 중 Servo ON 가능성을 확인했습니까?');
  if(!approved)return;
 }
 bringupBusy=true;$('robotConnect').disabled=true;setKeyboardEnabled(false);
 if(heartbeatActive||state.motion_enabled||heldJog)await releaseApproval('manual');
 notify('Bringup · ROS · MoveIt · Controller · Servo · Gripper 순차 준비 중…');
 try{await command('robot/connect',{host:$('host').value,namespace:$('ns').value,approved})}
 finally{bringupBusy=false;await refresh()}
}
async function manageBringup(operation){
 if(bringupBusy)return;
 const action=operation==='stop'?'종료':'재시작';
 const warning=operation==='stop'?'로봇이 정지 상태이며 Bringup 종료를 승인합니까?':'작업 반경이 안전하며 Bringup 재시작 중 Servo ON 가능성을 확인했습니까?';
 if(!confirm(warning))return;
 bringupBusy=true;setKeyboardEnabled(false);$('robotConnect').disabled=true;
 notify('Bringup '+action+' 중…');
 try{await command('bringup/'+operation,{host:$('host').value,namespace:$('ns').value,approved:true})}
 finally{bringupBusy=false;await refresh()}
}
$('robotConnect').onclick=robotConnect;
$('stopBringup').onclick=()=>manageBringup('stop');
$('restartBringup').onclick=()=>manageBringup('restart');
$('disconnect').onclick=()=>command('disconnect');
$('scan').onclick=scan;$('camera').onclick=()=>command('camera/start',{source:$('devices').value});$('camstop').onclick=()=>command('camera/stop');
$('check').onclick=async()=>{const d=await api('diagnose');$('diagnostics').hidden=false;$('diagnostics').textContent=JSON.stringify(d,null,2);notify('진단 조회 완료 · Carrier, IP, Ping, TCP, ROS 상태 확인')};
const grip=async action=>{
 if(gripperBusy)return;
 if(heldJog||state.jog?.active){motionFeedback('로봇팔을 정지한 뒤 그리퍼를 조작하세요.');return}
 if(!state.gripper_state){motionFeedback('그리퍼 실제 모델 및 상태 확인 필요');return}
 if(!executionApproved()){motionFeedback('실물 실행 승인을 먼저 확인하세요.');return}
 const input=$('gripperGap'),gap=Number(input.value);
 if(!input.value.trim()||!input.checkValidity()||!Number.isFinite(gap)||gap<0||gap>106){motionFeedback('닫힘 목표 간격을 0~106 mm로 입력하세요.');return}
 gripperBusy=true;
 motionFeedback('그리퍼 '+(action==='open'?'최대 열림':action==='close'?'닫기 · '+(gap===0?'최대 닫힘':gap+' mm'):'열기/닫기 · 닫힘 '+(gap===0?'최대':gap+' mm'))+' 명령 전송 중…');
 try{
  const r=await command('gripper/move',{action,approved:true,gap_mm:gap});
  motionFeedback(r?.message||'그리퍼 명령 실패');
 }finally{gripperBusy=false}
};
$('gripperOpen').onclick=()=>grip('open');$('gripperClose').onclick=()=>grip('close');
$('checkGripper').onclick=()=>{const legacy=$('legacyFlange').checked;if(legacy&&!confirm('첨부 코드의 통신 조건을 확인했습니다. legacy X1 포트를 열어 읽기 전용 상태 조회를 수행하시겠습니까?'))return;command('gripper',{device_id:$('gripperId').value===''?null:Number($('gripperId').value),legacy_open:legacy,baud_rate:Number($('gripperBaud').value)})};
$('stop').onclick=()=>{setKeyboardEnabled(false);releaseApproval('manual')};
const axes={ArrowUp:['x',1],ArrowDown:['x',-1],ArrowLeft:['y',-1],ArrowRight:['y',1],Control:['z',-1],' ':['z',1],q:['yaw',1],e:['yaw',-1]};
const jointAxes={};
for(const [i,negative] of [...'asdfgh'].entries()){
 const name='joint_'+(i+1),positive=String(i+1);
 jointAxes[positive]=[name,1];jointAxes[negative]=[name,-1];
 const cell=document.createElement('div'),label=document.createElement('strong');label.textContent='J'+(i+1);cell.append(label);
 for(const [key,sign] of [[negative,'−'],[positive,'+']]){
  const b=document.createElement('button');b.dataset.key=key;b.textContent=key.toUpperCase()+' '+sign;cell.append(b);
 }
 $('jointKeyGrid').append(cell);
}
const inputMode=()=>$('jogInputMode').value;
const inputsFor=mode=>mode==='joint'?jointAxes:axes;
$('jogInputMode').onchange=()=>{
 releaseJog();const joint=inputMode()==='joint';
 $('cartesianJogKeys').hidden=joint;$('jointJogKeys').hidden=!joint;
 $('jogInputMode').blur();
 motionFeedback(joint?'관절 모드 · 1~6 (+), A/S/D/F/G/H (−) 동시 입력':'TCP 모드 · 방향/회전 키 동시 입력');
};
async function plan(key){
 if(!axes[key]&&key!=='Enter')return;
 if(!$('armed').checked){motionFeedback('키보드 조작 활성화를 체크하세요.');return}
 if(!document.hasFocus()||document.hidden)return;
 if(!state.connected||!state.moveit){motionFeedback('로봇 및 MoveIt 연결이 필요합니다.');return}
 if(busy)return;
 if(key==='Enter'){grip('toggle');return}
 const execute=!$('planOnly').checked;
 if(execute&&!executionApproved()){
  motionFeedback('실물 이동 중지 · '+(state.disarm_reason||'실행 승인 필요')+' · 실행 승인 버튼을 누르세요.');
  return;
 }
 if(state.config.mode!=='simulation'&&state.state!==1){motionFeedback('이전 이동 완료 대기');return}
 if(execute&&state.control_mode==='trial'&&axes[key][0]==='yaw'){motionFeedback('현재 ±5 mm 직선 시험에서 Q/E 회전은 제한됩니다.');return}
 busy=true;const revision=approvalRevision;
 try{
  const r=await command('plan',{axis:axes[key][0],sign:axes[key][1],step:axes[key][0]==='yaw'?state.config.rotation_step_deg:state.control_mode==='trial'?state.config.trial.max_step_mm:state.config.normal_step_mm,execute});
  if(revision===approvalRevision)motionFeedback((execute?'실물 실행 · ':'계획 전용 · ')+(r?.message||'요청 실패'));
 }finally{busy=false}
}
const textEntry=el=>el.matches('input:not([type=checkbox]),select,textarea,[contenteditable=true]');
const speed=()=>Number($('jogSpeed').value);
$('jogSpeed').oninput=()=>{$('jogSpeedValue').textContent=speed()+' mm/s'};
$('jogSpeed').onchange=()=>$('jogSpeed').blur();
const paintHeld=keys=>document.querySelectorAll('[data-key]').forEach(el=>el.dataset.held=String(keys?.has(el.dataset.key)||false));
function directionsFor(session){
 const result={},map=inputsFor(session.mode);
 for(const key of session.keys){const [axis,sign]=map[key];result[axis]=(result[axis]||0)+sign;}
 return result;
}
async function sendJogPulse(session){
 if(heldJog!==session||!session.started||session.pulsePending)return;
 if(!executionApproved()||!document.hasFocus()||document.hidden){releaseJog();return}
 session.pulsePending=true;const revision=session.revision;
 try{
  const r=await api('jog/pulse',{token:session.token,speed:speed(),directions:directionsFor(session)});
  if(heldJog!==session)return;
  if(!r.ok){motionFeedback(r.message);releaseJog(false)}
  else motionFeedback(r.message);
 }catch(e){if(heldJog===session){releaseJog();motionFeedback('연속 조종 통신 종료')}}
 finally{session.pulsePending=false;if(heldJog===session&&session.revision!==revision)sendJogPulse(session)}
}
async function beginJog(key){
 const mode=inputMode(),map=inputsFor(mode);
 if(!map[key]||busy||gripperBusy||modePending)return;
 if(heldJog){
  if(heldJog.mode!==mode)return;
  if(!heldJog.keys.has(key)){heldJog.keys.add(key);heldJog.revision++;paintHeld(heldJog.keys);sendJogPulse(heldJog)}
  return;
 }
 if($('planOnly').checked||state.control_mode==='trial'||state.config?.mode==='simulation'){
  if(mode==='joint'){motionFeedback('관절 동시 조종에는 일반 수동 실행 승인이 필요합니다.');return}
  await plan(key);return;
 }
 if(!$('armed').checked){motionFeedback('키보드 조작 활성화를 체크하세요.');return}
 if(!executionApproved()||!document.hasFocus()||document.hidden){motionFeedback('실행 승인을 확인하세요.');return}
 if(!state.connected||!state.moveit){motionFeedback('로봇 및 MoveIt 연결 필요');return}
 if(!state.manual_posture?.allowed){motionFeedback(state.manual_posture?.message||'하향 자세 잠금');return}
 if(mode==='joint'&&!state.jog?.joint_ready){motionFeedback('MoveIt 관절 조종 입력 연결 필요');return}
 const session={mode,keys:new Set([key]),token:crypto.randomUUID(),started:false,pulsePending:false,revision:0};
 heldJog=session;paintHeld(session.keys);
 try{
  const deadline=performance.now()+1000;
  while(heldJog===session){
   const r=await api('jog/start',{token:session.token,mode,directions:directionsFor(session),speed:speed()});
   if(heldJog!==session){api('jog/stop',{token:session.token}).catch(()=>{});return}
   if(r.ok){session.started=true;await sendJogPulse(session);return}
   if(r.message!=='이전 이동 정지 대기'||performance.now()>=deadline){motionFeedback(r.message);releaseJog(false);return}
   await new Promise(resolve=>setTimeout(resolve,40));
  }
 }catch(e){if(heldJog===session){releaseJog();motionFeedback('연속 조종 시작 실패')}}
}
function releaseKey(key){
 const session=heldJog;
 if(!session?.keys.has(key))return;
 session.keys.delete(key);session.revision++;
 if(!session.keys.size){releaseJog();return}
 paintHeld(session.keys);sendJogPulse(session);
}
function releaseJog(send=true){
 const session=heldJog;
 if(!session)return;
 heldJog=null;paintHeld(null);
 if(send)api('jog/stop',{token:session.token}).then(r=>motionFeedback(r.message)).catch(()=>motionFeedback('정지 요청 · 입력 신호 중단'));
}
setInterval(()=>{if(heldJog)sendJogPulse(heldJog)},40);
document.addEventListener('keydown',e=>{
 if($('motionDialog').open)return;
 if(e.key==='Escape'){$('stop').click();return}
 if(textEntry(e.target))return;
 if(e.key==='Home'&&!e.repeat){e.preventDefault();$('home').click();return}
 const key=e.key.length===1?e.key.toLowerCase():e.key;
 if(!inputsFor(inputMode())[key]&&key!=='Enter')return;
 e.preventDefault();
 if(e.repeat)return;
 if(key==='Enter'){if($('armed').checked)grip('toggle');return}
 beginJog(key);
});
document.addEventListener('keyup',e=>{const key=e.key.length===1?e.key.toLowerCase():e.key;if(heldJog?.keys.has(key)){e.preventDefault();releaseKey(key)}});
document.querySelectorAll('[data-key]').forEach(b=>{
 const key=b.dataset.key;
 if(key==='Enter'){b.onclick=()=>grip('toggle');return}
 b.addEventListener('pointerdown',e=>{if(e.button!==0)return;e.preventDefault();b.setPointerCapture(e.pointerId);beginJog(key)});
 for(const event of ['pointerup','pointercancel','lostpointercapture'])b.addEventListener(event,()=>releaseKey(key));
});
$('armMotion').onclick=()=>{
 const blockers=state.finite_motion_active?state.replacement_blockers:state.motion_blockers;if(blockers?.length){$('motionFeedback').textContent='실행 승인 불가 · '+blockers.join(' · ');return}
 $('motionDialogText').textContent=state.trial_enabled?'현재 위치 주변 승인된 5 mm 시험 영역에서 1 mm 직선 이동을 수행합니다. 회전·원점 이동은 차단됩니다. 주변 안전을 다시 확인하세요.':'일반 수동 조종은 키를 누르는 동안 설정 속도로 이동하고 키를 놓으면 정지합니다. 전체 작업 반경과 주변 장애물을 확인한 후 실행을 승인하세요.';
 $('motionDialog').showModal();
};
$('motionDismiss').onclick=()=>$('motionDialog').close();
$('motionConfirm').onclick=async()=>{
 if(armPending)return;
 $('motionDialog').close();armPending=true;const revision=++approvalRevision;
 try{
  const r=await command('arm',{});
  if(revision!==approvalRevision||!document.hasFocus()){
   if(r?.ok)await api('cancel',{reason:'focus_lost'});
   return;
  }
  $('motionFeedback').textContent=r?.message||'실행 승인 요청 실패';
  if(r?.ok){$('planOnly').checked=false;setKeyboardEnabled(true);state.motion_enabled=true;state.disarm_reason=null;heartbeatActive=true;await api('heartbeat',{});$('armed').blur()}
 }finally{armPending=false;updateApprovalDisplay();await refresh()}
};
async function releaseApproval(reason){
 releaseJog();
 ++approvalRevision;heartbeatActive=false;state.motion_enabled=false;state.disarm_reason='사용자 실행 취소';updateApprovalDisplay();
 const r=await command('cancel',{reason});
 $('motionFeedback').textContent=r?.message||'실행 승인 해제 요청 실패';
 await refresh();
}
$('armed').onchange=()=>{setKeyboardEnabled($('armed').checked);$('armed').blur();if(!$('armed').checked&&(heartbeatActive||state.motion_enabled||armPending))releaseApproval('manual')};
$('disarmMotion').onclick=()=>releaseApproval('manual');
$('controlMode').onchange=async()=>{
 if(modePending||busy||armPending)return;
 modePending=true;
 const mode=$('controlMode').value;
 ++approvalRevision;
 try{
  if(heartbeatActive||state.motion_enabled)await releaseApproval('manual');
  const response=await command('control-mode',{mode});
  if(response?.ok){
   heartbeatActive=false;
   state.motion_enabled=false;
   state.control_mode=response.control_mode||mode;
   state.motion_blockers=response.motion_blockers||[];
   shownMode=null;
  }
  motionFeedback(response?.message||'조종 모드 변경 실패');
 }finally{
  modePending=false;
  shownMode=null;
  $('controlMode').blur();
  await refresh();
 }
};
$('planOnly').onchange=()=>{if($('planOnly').checked&&(heartbeatActive||state.motion_enabled||armPending))releaseApproval('manual');updateApprovalDisplay();$('planOnly').blur()};
$('home').onclick=async()=>{
 const execute=!$('planOnly').checked;
 if(execute&&!executionApproved()){motionFeedback('실행 승인 필요');return}
 if(execute&&state.control_mode==='trial'){motionFeedback('초기 시험에서는 실제 원점 복귀가 제한됩니다.');return}
 if(heldJog||state.jog?.active){releaseJog();motionFeedback('연속 조종 정지 후 Home을 누르세요.');return}
 if(busy&&!targetUiPending)return;
 if(!execute&&targetUiPending)return;
 pendingJointTargets=execute?Object.fromEntries((state.config?.home_joint_degrees||[]).map((value,i)=>[i+1,value])):{};
 await sendTarget('home',{execute,speed_mm_s:speed()},motionFeedback);
};
setInterval(()=>{if(heartbeatActive&&document.hasFocus()&&!document.hidden)api('heartbeat',{}).catch(()=>{})},300);
function onFocusLost(){
 releaseJog();
 if(!heartbeatActive&&!state.motion_enabled&&!armPending&&!busy)return;
 ++approvalRevision;heartbeatActive=false;state.motion_enabled=false;state.disarm_reason='브라우저 포커스 상실';updateApprovalDisplay();
 api('cancel',{reason:'focus_lost'}).then(response=>{
  if(response.finite_motion_active){state.finite_motion_active=true;motionFeedback('기존 목표 이동 계속 · 새 조종은 재승인 필요');updateApprovalDisplay()}
  else motionFeedback('키보드 조종 정지 · 웹으로 돌아와 실행 승인 필요');
 }).catch(()=>{});
 motionFeedback('브라우저 포커스 상실 · 신규 조종 승인 해제');
}
window.addEventListener('blur',onFocusLost);
document.addEventListener('visibilitychange',()=>{if(document.hidden)onFocusLost()});
setInterval(refresh,500);refresh();scan();
