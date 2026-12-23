'use strict'
const $=id=>document.getElementById(id), put=(id,t)=>{$(id).textContent=t}
const el=(tag,name='',cls='')=>{const a=document.createElement(tag);a.textContent=name;a.className=cls;return a}
const get=async url=>{const r=await fetch(url,{cache:'no-store'});if(!r.ok)throw Error('Station unavailable');return r.json()}
const labels={part1:'Short trim',part2:'Long trim',part3:'Pillar cover'}
let cam='overview',cat,trial,chosen='',slot='S13',active=null,dev=false,vid='',picture='',t=0,pending=false,connected=false,frameBusy=false,stillFallback='',savedCam=null
const stamp=s=>s?new Date(s).toLocaleString([],{month:'short',day:'numeric',hour:'2-digit',minute:'2-digit',second:'2-digit'}):''
const v=$('film'),panel=document.querySelector('dialog')
const nice=s=>s?s.charAt(0).toUpperCase()+s.slice(1):'Waiting'
function tab(){
 dev=location.hash==='#developer'
 $('operator').hidden=dev;$('developer').hidden=!dev
 document.querySelectorAll('nav a').forEach(a=>a.classList.toggle('on',a.hash===(dev?'#developer':'#operator')))
 if(cat)select(slot)
}
window.addEventListener('hashchange',tab);tab()
const transferSlots=()=>cat?.transfer?.slots||[]
function select(id){
 const transfer=kindChoice()==='transfer'
 if(transfer&&!transferSlots().includes(id))id=transferSlots()[0]||id
 slot=id;$('source').value=id
 const order=cat.orders.find(o=>o.source===slot)
 put('family',labels[order.part]);put('route',slot+' → '+order.destination+' planned')
 for(const b of $('rack').children){b.classList.toggle('on',b.textContent===id);b.setAttribute('aria-pressed',b.textContent===id);b.disabled=transfer&&!transferSlots().includes(b.textContent)}
 $('approach').hidden=id!=='S13'||transfer
 if(id!=='S13'||transfer)$('walk').checked=false
 put('start',transfer?'Start loaded transfer (development)':kindChoice().startsWith('unloaded')?'Start unloaded loop':$('walk').checked?'Walk to S13 and pick':'Test pickup from '+id)
}
function makeCatalog(){
 $('archive').href=cat.archive;$('review').href=cat.review
 put('revision','Unitree G1 / Right Dex3-1     •     '+cat.revision)
 const tr=cat.transfer
 if(tr){
  put('transfertext',tr.banner+' '+tr.summary_text+(tr.available?'':' Not available on this station: '+tr.message+'.'))
  const radio=document.querySelector('input[name=kind][value=transfer]');radio.disabled=!tr.available
  if(!tr.available)radio.closest('label').title=tr.message
 }
 for(const o of cat.orders){
  const b=el('button',o.source,{part1:'short',part2:'long',part3:'pillar'}[o.part])
  b.onclick=()=>select(o.source);$('rack').append(b);$('source').add(new Option(o.source,o.source))
 }
 $('source').onchange=e=>select(e.target.value)
 for(const [name,label] of Object.entries(cat.cameras)){
  const b=el('button',label);b.dataset.camera=name
  b.onclick=async()=>{
   cam=name;savedCam=null;highlight()
   if(active===chosen)await command('view')
   showMedia()
  }
  $('cams').append(b)
 }
 select(slot);highlight()
}
function highlight(){for(const b of $('cams').children){b.classList.toggle('on',b.dataset.camera===cam);b.setAttribute('aria-pressed',b.dataset.camera===cam)}}
function notice(kind,cause,tip,busy=false){
 put('status',kind);put('cause',cause);put('tip',tip);put('loss','');$('notice').classList.toggle('busy',busy)
}
function controls(){
 const busy=!!active
 $('history').disabled=false
 $('history').textContent=busy&&chosen!==active?'Live trial':'Recordings ⌄'
 $('start').hidden=busy;$('start').disabled=pending||!connected
 $('pause').hidden=$('stop').hidden=!busy||trial?.cfg?.mode==='unloaded'
 $('stop').disabled=$('pause').disabled=pending||!connected||chosen!==active
 $('approach').hidden=busy||slot!=='S13'||kindChoice().startsWith('unloaded')||kindChoice()==='transfer'
 $('pause').textContent=trial?.trial?.state==='paused'?'Resume':'Pause'
}
async function command(action){
 if(pending)return
 if(action==='view'&&trial?.cfg?.mode==='unloaded')return
 if(action==='start')savedCam=null  // a live run starts on the camera now shown
 pending=true;controls()
 try{
 const response=await fetch('/control',{method:'POST',headers:{'Content-Type':'application/json'},
  body:JSON.stringify(Object.assign({action,id:active,slot,camera:cam,walk:kindChoice()==='pickup'&&$('walk').checked,backend:dev&&kindChoice()!=='transfer'?$('backend').value:'native',seed:dev?Number($('seed').value):0},kindChoice()==='unloaded'?{mode:'unloaded',loop_profile:'standard'}:kindChoice()==='unloaded_v2'?{mode:'unloaded',loop_profile:'tagboard_v2'}:kindChoice()==='transfer'?{mode:'transfer'}:{}))})
 const data=await response.json()
 if(!response.ok)throw Error(data.error||'Command rejected')
 active=data.active
 if(action==='start'){chosen=active;trial=null;clearMedia('Preparing simulation');put('title','Starting '+slot);if(kindChoice().startsWith('unloaded'))notice('Simulation','Starting unloaded loop','Physical simulation only. No part is handled.',true);else if(kindChoice()==='transfer')notice('Simulation','Starting loaded transfer to D01',cat.transfer.banner,true);else notice('Simulation','Loading the full rack',$('walk').checked?'SONIC will approach the rack.':'The robot starts at the selected slot.',true)}
 }catch(e){modal('Command rejected');$('details').append(el('p',e.message))}
 finally{pending=false;controls()}
}
$('walk').onchange=()=>select(slot)
document.querySelectorAll('input[name=kind]').forEach(r=>r.onchange=()=>{const loop=kindChoice().startsWith('unloaded');$('loopnote').hidden=kindChoice()!=='unloaded';$('loopnote2').hidden=kindChoice()!=='unloaded_v2';$('transferbanner').hidden=kindChoice()!=='transfer';$('source').disabled=loop;select(slot)})
$('start').onclick=()=>command('start')
$('pause').onclick=()=>command(trial?.trial?.state==='paused'?'run':'pause')
$('stop').onclick=()=>command('stop')
function clearMedia(text){
 v.pause();v.removeAttribute('src');v.hidden=true;vid='';picture=''
 $('live').hidden=true;$('wait').hidden=false;put('wait',text)
}
function showMedia(){
 if(!trial||trial.trial?.id!==chosen)return
 const id=chosen,name=cam,path='/media/'+id+'/'+name
 if(trial.movies?.views?.[cam]){
  if(vid===path)return
  const when=vid.startsWith('/media/'+chosen+'/')?v.currentTime:0
  const addr=new URL(location.href);addr.searchParams.set('run',chosen);addr.searchParams.set('view',name);window.history.replaceState(null,'',addr)
  const playing=!vid||!v.paused
  vid=path;v.hidden=false;$('live').hidden=true;$('wait').hidden=true
  v.onloadedmetadata=()=>{v.currentTime=when<v.duration?when:0;if(playing)v.play().catch(()=>{})}
  v.src=path+'.mp4'
 }else{
  if(vid)clearMedia('Preparing recording')
  if(picture!==path){$('live').hidden=true;picture=path;$('wait').hidden=false}
  if(frameBusy)return
  frameBusy=true;const image=new Image()
  image.onload=()=>{frameBusy=false;if(!vid&&picture===path){$('live').src=image.src;$('live').hidden=false;$('wait').hidden=true}}
  image.onerror=()=>{frameBusy=false}
  image.src=path+'.jpg?t='+Date.now()
  const enc=trial.encoding
  put('wait',enc?.error?'Recording needs review':enc?.frames?'Encoding '+enc.frame+' / '+enc.frames+' frames':active===chosen?'Waiting for camera':'Preparing replay')
 }
}
function stat(label,value){const div=el('div','','metric');div.append(el('span',label),el('b',value));return div}
function kindChoice(){return document.querySelector('input[name=kind]:checked')?.value||'pickup'}
function updateLoop(s,cfg){
 const loop=s.loop||{}, running=['starting','running'].includes(s.state)
 put('title','Unloaded loop'+(cfg.loop_profile==='tagboard_v2'?' (tag board + v2)':'')+' / seed '+cfg.seed+(s.start?' / '+stamp(s.start):''))
 put('mode',running?'Simulation in progress':'Unloaded rack-to-rack loop (no part)')
 put('phase',nice(s.phase));put('sim',Number(s.seconds||0).toFixed(2)+' s')
 put('pull','No part');put('lift','No part');put('support','No part')
 put('wait','No camera stream for the unloaded loop')
 $('diag').replaceChildren()
 if(running)notice('Simulation','Unloaded loop running','Physical simulation only. No part is handled.',true)
 else if(s.state==='complete')notice('Loop complete',(loop.full_loop_s??0).toFixed(1)+' s, all three legs passed','Truth end errors are in the run result, not on the robot.')
 else if(s.state==='error')notice('Loop failed',nice(s.reason||'Failed leg'),'Inspect the station log for this run.')
 controls()
}
function update(){
 $('phases').hidden=true;$('storenote').hidden=true
 if(trial.store!=='development'&&savedCam!==null){cam=savedCam;savedCam=null;stillFallback='';highlight()}
 const s=trial.trial, a=s.audit||{}, order=s.order||{}, cfg=trial.cfg
 if(cfg.mode==='unloaded')return updateLoop(s,cfg)
 if(cfg.mode==='transfer'||cfg.transfer==='D01')return updateTransfer(trial)
 const running=['starting','running','paused'].includes(s.state)
 put('title',[order.source,labels[order.part],stamp(s.start)].filter(Boolean).join(' / ')||chosen)
 const dev=trial.store==='development', noRecording=!trial.movies?.views
 put('mode',[cfg.shelf_regrasp?'Shelf regrasp':'',running?'Simulation in progress':trial.movies?.label?'Replay':trial.movies?.fps?'Recording':'Trial',cfg.stock?'Full rack':'Isolated part',dev?'development; gate pending':''].filter(Boolean).join('   /   '))
 $('storenote').hidden=!dev&&!trial.movies?.label
 put('storenote',[trial.movies?.label||'',dev?'Development store, read only.':'',dev&&noRecording?'Still frames only: this run has no recording.':'',dev?'Not a scored result.':''].filter(Boolean).join(' '))
 // Development runs without a recording open on a camera they actually have (head camera for these runs).
 if(dev&&noRecording&&trial.stills?.length&&!trial.stills.includes(cam)&&stillFallback!==trial.trial.id){if(savedCam===null)savedCam=cam;cam=trial.stills[0];stillFallback=trial.trial.id;highlight()}
 put('phase',nice(s.phase));put('sim',Number(s.seconds||0).toFixed(2)+' s')
 const mm=n=>Number.isFinite(n)?Number(n).toFixed(1)+' mm':'Pending'
 put('pull',mm(a.withdraw_mm??a.final_pull_mm));put('lift',mm(a.peak_lift_mm))
 put('support',a.supported_by_rack===true?'Yes':a.supported_by_rack===false?'No':'Pending')
 $('diag').replaceChildren(stat('Controller',cfg.walk?'SONIC + pick':'Docked pick'),stat('Engine',cfg.backend==='warp'?'MuJoCo Warp':'MuJoCo CPU'),
  stat('Head camera',cfg.depth?'RGB + depth':'RGB only'),stat('Fit score',s.confidence?.toFixed(3)??'Pending'),
  stat('Samples → grips',s.samples===undefined?'Pending':s.samples.toLocaleString()+' → '+s.library),
  stat('IK rejections',s.rejected?.length??'Pending'),stat('Grip drift',mm(a.grip_drift_mm)),
  stat('Wall time',a.wall_seconds?a.wall_seconds.toFixed(2)+' s':'Running'))
 if(running)notice(s.state==='paused'?'Paused':'Pickup test',nice(s.phase),'Physical simulation only. Carry and placement are disabled.',true)
 else if(s.state==='error')notice('Trial interrupted',s.reason,'Open the trace before retrying.')
 else if(s.state==='stopped')notice('Stopped by operator','Trial saved','Starting another test creates a new run.')
 else if(a.extended_hold&&!a.retention_screen)notice('Retention check failed',a.final_touch?'The part shifted in the hand.':'Hand contact was lost.',a.grip_drift_mm===undefined?'Check the recording before another attempt.':'Peak movement during hold was '+a.grip_drift_mm.toFixed(1)+' mm and '+a.grip_angle_deg.toFixed(1)+'°. Carry stays locked.')
 else if(a.clear_and_held)notice('Extraction only','The trim cleared the rack.',a.extended_hold?'Static hold passed. Loaded walking remains unverified.':'This short test ended before the extended hold. It cannot show grip stability.')
 else if(s.dock&&!s.dock.ready)notice('Approach stopped',nice(s.reason),'Review position and heading before another test.')
 else if(!s.library&&s.library===0)notice('No grasp available','No safe finger clearance found','Review the opening and hand fit. The robot did not reach into the slot.')
 else if(s.vision&&!s.vision.ok)notice('Pose uncertain',nice(s.reason),'Check visibility in the head camera before another test.')
 else if(a.fixture_hits?.length)notice('Review contact','The robot touched the rack.','Inspect the right hand and check the approach before retrying.')
 else if(dev)notice(cfg.shelf_regrasp?'Shelf regrasp run':'Development run',nice(s.reason||s.state),'Development; gate pending. Not a scored result.')
 else notice('Pickup incomplete',nice(s.reason||'Review this pickup'),'Inspect the recording. The robot did not start carrying the part.')
 controls();showMedia()
}
function renderPhases(tf){
 // Controller claims and engine truth are separate rows or lines. Phases not reached say so.
 const list=$('phases');list.replaceChildren();list.hidden=!(tf.phases||[]).length
 for(const p of tf.phases||[]){
  const item=el('li','',p.status==='reached'?'reached':'not');item.append(el('b',p.label),el('span',p.status),el('span',p.detail||'','note'))
  if(p.evaluation)item.append(el('span','Evaluation (engine truth): '+p.evaluation,'note'))
  list.append(item)
 }
}
function updateTransfer(data){
 const s=data.trial, a=s.audit||{}, order=s.order||{}, tf=data.transfer||{}, running=['starting','running','paused'].includes(s.state)&&s.id===active
 $('diag').replaceChildren()
 put('title',['Loaded transfer to D01',order.source,stamp(s.start)].filter(Boolean).join(' / '))
 put('mode',(running?'Simulation in progress':'Ended')+'   /   development; gates pending')
 put('phase',nice(s.phase));put('sim',Number(s.seconds||0).toFixed(2)+' s')
 const mm=n=>Number.isFinite(n)?Number(n).toFixed(1)+' mm':'Pending'
 put('pull',mm(a.withdraw_mm??a.final_pull_mm));put('lift',mm(a.peak_lift_mm))
 put('support',a.supported_by_rack===true?'Yes':a.supported_by_rack===false?'No':'Pending')
 const dev=data.store==='development'
 $('storenote').hidden=!dev&&!data.movies?.label
 put('storenote',[data.movies?.label?data.movies.label+'.':'',dev?'Development store, read only.':'',dev&&!data.movies?.views?'Still frames only: this run has no recording.':'',dev?'Not a scored result.':''].filter(Boolean).join(' '))
 renderPhases(tf)
 if(running)notice('Simulation','Loaded transfer running',cat.transfer.banner,true)
 else if(tf.state==='error')notice('Run error',s.reason||'Unknown error','Not a transfer outcome. Development; gates pending.')
 else notice(nice(tf.kind||'run ended'),s.reason||tf.reason||'No reason logged',tf.last_reached?'Last reached phase: '+tf.last_reached+'. Development; gates pending.':'No phase was reached. Development; gates pending.')
 const loss=data.part_loss||{}
 put('loss',loss.label||'Part loss not recorded');$('loss').className=loss.lost_part===true?'lost':''
 $('loss').title=loss.note||''
 controls();showMedia()
}
// SEARCH-BEGIN
// Every word must match. The whole word 'lost' matches only transfer runs with a recorded part loss, so a kept run
// whose stop reason says 'rack lost' is not listed. Other words match the run text, as before.
function runMatches(x,name,query){
 const isTransfer=x.mode==='transfer'
 const text=[name,x.id,x.reason,x.backend,isTransfer?(x.lost_label||''):''].join(' ').toLowerCase()
 return query.toLowerCase().split(/\s+/).filter(Boolean).every(w=>w==='lost'?(isTransfer&&(x.lost_part===true||(x.lost_label||'').startsWith('Loss flagged'))):text.includes(w))
}
// SEARCH-END
function modal(title){put('popup',title);$('details').replaceChildren();panel.showModal()}
$('close').onclick=()=>panel.close()
$('history').onclick=async()=>{
 if(active&&chosen!==active){chosen=active;trial=null;clearMedia('Joining run');refresh();return}
 modal('Recorded trials');const q=el('input');q.placeholder='Search by date, time, slot, run ID or reason';q.type='search'
 const note=el('p','','note'), area=el('div'), benchArea=el('div'), benchDetailArea=el('div');$('details').append(q,note,area,benchArea,benchDetailArea)
 const cat=await get('/catalog?all=1'), items=cat.runs, benchItems=cat.bench?.runs||[]
 const benchLabel=cat.bench?.label||'placement bench (development; not a transfer; gate pending)'
 const oracleLabel=cat.bench?.oracle_label||'oracle diagnostic, not policy (uses true part pose)'
 const benchShow=x=>{benchDetailArea.replaceChildren(el('b',x.label||benchLabel,x.kind==='oracle'?'oracle':''))
  const field=(name,value)=>benchDetailArea.append(el('p',name+': '+value,'note'))
  if(x.check_run)benchDetailArea.append(el('b',x.check_run))
  field('Part loss',x.part_loss?.label||'not recorded')
  field('Shift',x.part_loss?.shift_label||'not recorded')
  if(x.part_loss?.end)field('End state',x.part_loss.end)
  field('First part-rack contact',x.part_loss?.contact?'t = '+(x.part_loss.contact.t??'?')+' s'+(x.part_loss.contact.body?', body '+x.part_loss.contact.body:'')+((x.part_loss.contact.geoms||[]).length?', geoms '+x.part_loss.contact.geoms.join(' / '):''):(!x.part_loss||x.part_loss.state==='not_recorded'?'not recorded':'none in the recorded window'))
  field('Run',x.id+' / slot '+x.slot+' / seed '+(x.seed??'not recorded'))
  field('Status',x.status)
  field('Plan',x.plan_source+(x.plan_refused?' / refused: '+x.plan_refused:''))
  field('Stages run (from the recorded segments)',x.stages.length?x.stages.join(' > '):'not recorded')
  if(x.planned_not_run?.length)field('Planned, not run',x.planned_not_run.join(', ')+' (not run)')
  if(x.servo){field('Approach',(x.servo.mode||'not recorded')+' / pose source '+(x.servo.source||'not recorded')+(x.servo.privileged?' / privileged':''))
    field('Corrections',(x.servo.corrections??'not recorded')+'; moves failed: '+x.servo.moves_failed+' of '+x.servo.moves+' recorded')
    field('Final base error (evaluation only, vs truth)',x.servo.final_error?.dx_mm==null?'not recorded':'x '+x.servo.final_error.dx_mm+' mm, y '+x.servo.final_error.dy_mm+' mm, yaw '+x.servo.final_error.dyaw_deg+' deg')}
  if(x.diagnostic)benchDetailArea.append(el('b',x.diagnostic))
  if(x.status&&x.status.startsWith('summary'))field('Summary',x.status+(x.reason?': '+x.reason:''))
  if(x.kind==='unknown'){benchDetailArea.append(el('p','No summary yet: this file has not been classified. Nothing is inferred from it.','note'));return}
  if(x.standoff){field('Stand-off raise','no insertion attempted')
    field('Walk',(x.standoff.walk_status||'not recorded')+(x.standoff.walk_reason?' ('+x.standoff.walk_reason+')':''))
    field('Robot fell',x.standoff.fall_t!=null?'at t = '+x.standoff.fall_t+' s (fall_t)':'not recorded')}
  field('Execution failure',x.execution_failure||'none recorded')
  field('Stand failure',x.fall?.failure?(x.fall.failure.t!=null?'t = '+x.fall.failure.t+' s':'time not recorded')+(x.fall.failure.reason?' / reason: '+x.fall.failure.reason:''):'none recorded')
  field('Fall threshold time (simulator truth)',x.fall?.fall_t!=null?x.fall.fall_t+' s':'not recorded')
  field('Replan',x.replan?(x.replan.refused?'refused, earlier plan ran on':'used')+(x.replan.reason?' / reason: '+x.replan.reason:''):'not recorded')
  field('Failed checks',x.failed.length?x.failed.join('; '):'none recorded')
  field('Estimator error (evaluation only, engine truth)',x.estimator_error?x.estimator_error.source+': '+(x.estimator_error.err_mm??'?')+' mm, '+(x.estimator_error.err_deg??'?')+' deg':'not recorded')
  field('Raise duration',x.raise_s!=null?x.raise_s+' s':'not recorded')
  field('In-hand creep, last 1 s of static hold (evaluation only)',x.creep_mm!=null?x.creep_mm+' mm':'not recorded')
  field('First over-bound base correction (sensor estimate)',!x.base_error?'not recorded':x.base_error.none?'none over the bound logged':'wrist needed '+(x.base_error.mm??'?')+' mm / '+(x.base_error.deg??'?')+' deg at t = '+(x.base_error.t??'?')+' s'+(x.base_error.capped?'; applied at the bound':'')+(x.base_error.note?' ('+x.base_error.note+')':''))
  field('Part trace',x.part_trace?'written':'not written')
  benchDetailArea.append(el('p',x.kind==='oracle'?'Oracle diagnostic: reads the true part pose by design. Not a policy result, not a transfer. Gate pending.':'Development store, read only. Not a transfer. Gate pending. Not a scored result.','note'))}
 note.textContent=cat.runs.length+' runs listed (full history)'+(cat.bench?.total!=null?'; '+cat.bench.total+' bench results':'')
 const fill=()=>{area.replaceChildren();benchArea.replaceChildren();benchDetailArea.replaceChildren()
 for(const x of items){
  const name=x.slot+' / '+stamp(x.start)
  if(!runMatches(x,name,q.value))continue
  const row=el('button','','row');row.title=x.reason||x.status
  row.append(el('b',name),el('span',(x.check_run?x.check_run+' / ':'')+x.id),el('span',(x.store==='development'?'Development store, gate pending / ':'')+({transfer:'Loaded transfer / ',shelf_regrasp:'Shelf regrasp / '}[x.mode]||'')+(x.stock?'Full rack':'Single')+' / '+x.backend+' / seed '+x.seed),el('span',x.replay?'7 views, rendered afterwards':x.videos?'7 cameras':x.store==='development'?'Still frame only':nice(x.status)))
  if(x.mode==='transfer')row.append(el('b',x.lost_label+' / stop: '+(x.reason||'no stop reason'),x.lost_part===true?'lost':''))
  row.onclick=()=>{chosen=x.id;clearMedia('Loading trial');trial=null;panel.close();refresh()}
  area.append(row)
 }
 if(!area.childElementCount)area.append(el('p','No matching trials.'))
 const matchingBench=benchItems.filter(x=>[x.id,x.slot,x.seed,stamp(x.start),x.status,x.plan_source,x.plan_refused||'',x.kind].join(' ').toLowerCase().includes(q.value.toLowerCase()))
 for(const kind of ['policy','oracle','unknown']){
  const group=matchingBench.filter(x=>x.kind===kind), heading=kind==='oracle'?oracleLabel:kind==='unknown'?'Bench results without a classified summary':benchLabel
  if(!benchItems.some(x=>x.kind===kind))continue
  benchArea.append(el('b',heading,kind==='oracle'?'oracle':''))
  for(const x of group){
   const row=el('button','',kind==='oracle'?'row oracle':'row');row.title=(x.plan_refused||x.status)
   row.append(el('b',(x.diagnostic?x.diagnostic.toUpperCase()+' / ':'')+(kind==='oracle'?'ORACLE DIAGNOSTIC, NOT POLICY / ':'')+(kind==='unknown'?x.status.toUpperCase()+' / ':'')+(x.part_loss?'Part loss: '+x.part_loss.label:x.status||'part loss not recorded')),el('span',(x.check_run?x.check_run+' / ':'')+x.slot+' / '+stamp(x.start)+' / '+x.id),el('span',x.plan_source+' / seed '+(x.seed??'not recorded')),el('span',(x.standoff?x.standoff.label:x.status)+(x.part_loss?.end?' / '+x.part_loss.end:'')+(x.replan?.refused?' / replan refused, earlier plan ran on':'')))
   row.onclick=()=>benchShow(x)
   benchArea.append(row)
  }
  if(!group.length)benchArea.append(el('p','No matching files.'))
 }
 }
 q.oninput=fill;fill();q.focus()
}
$('more').onclick=()=>{
 if(!trial)return
 modal('Run trace');const s=trial.trial, elms=$('details')
 elms.append(el('p',s.id+' / '+(trial.cfg.revision||'').slice(0,10)))
 if(trial.blend){const image=el('img');image.src='/media/'+chosen+'/blender.png';image.alt='Last recorded frame in Blender';elms.append(image)}
 for(const e of s.events||[])elms.append(stat(e.phase,e.t.toFixed(3)+' s'))
 elms.append(el('pre',JSON.stringify({dock:s.dock,vision:s.vision,estimated_pose:s.estimated_pose,grip:s.candidate,rejections:s.rejected,exit:s.exit_check,audit:s.audit,recording:trial.movies},null,2)))
}
$('kpi').onclick=async()=>{
 modal('Nissan KPI v2')
 $('details').append(el('p','No reviewed transfer attempts. Pickup tests end at the source rack. Loaded transfer runs are development runs and are not scored.'),
 stat('Lost parts','At most 5 per 100 attempts'),stat('Misplaced parts','At most 5 per 100 attempts'),
 stat('Median successful cycle, including return','At most 171.4 s'),
 stat('Extra demonstrations at 90% success','At most 20% of the VLA count'),
 stat('Onboard control and inference','Not met on the RTX 5090'),
 el('p','A failed grasp, drop or timeout counts as lost in a scored attempt. Placement needs a human check of the opening, orientation, accessibility and retention while moving. The targets remain provisional.'))
 const evidence=await get('/results')
 const report=evidence.studies?.rowC
 if(!report||$('popup').textContent!=='Nissan KPI v2')return
 $('details').append(el('h2','Source tests'),el('p','Each test began with a fully stocked rack and a docked robot. Counts refer to a brief hold outside the opening.'))
 for(const [k,name] of [['short','Short trim'],['long','Long trim'],['pillar','Pillar cover']]){
  const item=report[k]
  $('details').append(stat(name,item.endpoint_pass+' / '+item.n+' clear'))
 }
 $('details').append(el('p','Longer tests revealed slipping. A brief hold does not qualify a part for transport. These tests did not include placement or return.'))
}
let fetching=false
async function refresh(){
 if(fetching||pending)return
 fetching=true
 try{
  if(!cat){
   const query=new URLSearchParams(location.search)
   cat=await get('/catalog');if(Object.hasOwn(cat.cameras,query.get('view')))cam=query.get('view');makeCatalog()
   chosen=cat.active||cat.runs.find(r=>r.id===query.get('run'))?.id||cat.runs.find(r=>r.store!=='development'&&r.videos)?.id||cat.runs.find(r=>r.store!=='development')?.id||''
  }
  const id=chosen
  const data=await get('/state?id='+encodeURIComponent(id))
  if(id!==chosen||pending)return
  if(data.active&&data.active!==active&&chosen!==data.active){chosen=data.active;active=data.active;clearMedia('Joining run');return}
  active=data.active
  connected=true;$('network').className='';put('network','Connected')
  if(data.trial){trial=data;update()}else controls()
 }catch(e){connected=false;$('network').className='off';put('network','Disconnected');controls();console.error(e)}
 finally{fetching=false}
}
async function loop(){await refresh();setTimeout(loop,active?130:700)}
loop()
