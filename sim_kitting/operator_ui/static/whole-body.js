const $=id=>document.getElementById(id);
const names={idle:'Ready',starting:'Starting',running:'In progress',pausing:'Pausing',paused:'Paused',stopping:'Stopping',placed:'Part placed',failed:'Needs attention',canceled:'Canceled',error:'Simulator interrupted'};
const phases={ready:'Ready for a work order',initializing:'Preparing the robot',walk_to_source:'Walking to the supplier cart',reach_pre:'Reaching toward the opening',enter:'Moving the hand into the slot',reach:'Lining up the fingers',close:'Gripping the part',lift:'Lifting the part',extract:'Pulling the part clear',carry:'Carrying the part to the assembly rack',preinsert:'Lining up with the assembly slot',insert:'Sliding the part into the slot',lower:'Setting the part down',open:'Releasing the part',withdraw:'Pulling the hand clear',finished:'Transfer finished',fall:'The robot lost its balance',no_pinch:'The robot missed the grip',dropped:'The part fell',timeout:'The trial timed out',localization_lost:'The robot lost its position',hold_for_localization:'Holding position for a camera fix'};
const setText=(id,text)=>{const node=$(id);if(node.textContent!==text)node.textContent=text;};
Object.assign(phases,{orient_payload:'Turning the part edge-on',orientation_not_reached:'The wrist could not turn the part to fit the slot',hatch_seating_not_verified:'The wrist camera could not confirm that the hatch trim was seated',wrist_could_not_clear_pocket:'The hand could not clear the slot',grasp_not_verified_after_backout:'The grip could not be confirmed after backing out',depart:'Backing away from the rack',holding_for_operator:'Waiting for assistance'});
Object.assign(phases,{source_observation_missing:'The cameras could not locate the part on the supplier rack',source_part_not_visible:'The camera lost sight of the part during the retry',load_observation_missing:'The robot lost sight of the part in its hand',orientation_unobserved:'The camera could not read the angle of the part',retry_open:'Opening the hand to try the grip again',retry_backout:'Backing out for a second grip',return_to_aisle:'Returning to the supplier rack'});
const title=p=>phases[p]||(p||'').replaceAll('_',' ');
function terminalPlacement(s){
 const result=s.result;
 if(!result||result.success||result.final_phase!=='finished')return null;
 const r=result.transfers?.at(-1)||result;
 if(r.success)return {title:'Earlier placement moved',detail:'A previously delivered part missed the final rack check.'};
 if(Number.isFinite(r.final_orientation_error_deg)&&r.final_orientation_error_deg>20){
  return {title:'Part turned in its pocket',detail:'The part settled '+Math.round(r.final_orientation_error_deg)+'° from the required orientation. The limit is 20°.'};
 }
 if(Number.isFinite(r.final_edge_tilt_from_vertical_deg)&&r.final_edge_tilt_from_vertical_deg>15){
  return {title:'Part tilted in its pocket',detail:'The part leans '+Math.round(r.final_edge_tilt_from_vertical_deg)+'° from vertical. The limit is 15°.'};
 }
 if(Number.isFinite(r.error_m)&&r.error_m>.05){
  return {title:'Placement outside tolerance',detail:'The part ended '+(r.error_m*1000).toFixed(1)+' mm from its target. The placement limit is 50 mm.'};
 }
 if(!r.target_shelf_contact)return {title:'Shelf support unconfirmed',detail:'The assembly shelf did not support the part at the end of the transfer.'};
 if(!r.final_pads_released)return {title:'Release unconfirmed',detail:'The fingers were still touching the part at the end of the transfer.'};
 return {title:'Placement check failed',detail:'The final part position or motion missed the acceptance checks.'};
}
let state={},frameKey='',eyeKey='',working=false,requesting=false,unplugged=false;
const track=['walk_to_source','reach_pre','enter','reach','close','lift','extract','carry','preinsert','insert','lower','open','withdraw','finished'];
const families = ['back_door_finisher','lh_upper_b_pillar','upper_hatch_finisher'];
const shortNames = ['Back door','B-pillar','Hatch'];
const linkSettings=new URLSearchParams(location.search);
if(linkSettings.get('panel')==='onboard')location.replace('/onboard'+location.hash);
const orderSizes = {1:'Move the selected part from the supplier rack to the assembly rack.',3:'Move one of each part to the assembly rack.',9:'Move three of each part to the assembly rack.',15:'Move all five of each part to the assembly rack.'};
const prototypeDoor='back-door-prototype';
function selectedPart(){return $('part').value===prototypeDoor?'back_door_finisher':$('part').value;}
function fillSources() {
 const previous=Number($('source-cell').value),family=selectedPart();
 const cells=Array.from({length:15},(_,i)=>i).filter(i=>families[i%3]===family);
 $('source-cell').replaceChildren(...cells.map(i=>new Option('S'+(i+1),i)));
 $('source-cell').value=cells.includes(previous)?previous:(cells.includes(7)?7:cells[Math.floor(cells.length/2)]);
}
for(let i=0;i<15;i++)$('target-cell').add(new Option('D'+(i+1),i));
$('target-cell').value=7;
fillSources();
function orderDisplay(){
 const size=Number($('quantity').value);
 $('single-options').hidden=size!==1;
 const example=size===1&&$('seed').value==='0'&&$('backend').value==='warp'&&$('gait').value==='sonic-aisle';
 const usePrototype=size===1&&$('part').value===prototypeDoor;
 if(usePrototype){$('source-cell').value='6';$('target-cell').value='6';}
 const route=[selectedPart(),$('source-cell').value,$('target-cell').value].join('/');
 let description=orderSizes[size];
 if(example&&route==='lh_upper_b_pillar/7/7')description='Tested example: B-pillar, S08 → D08.';
 if(size===1&&route==='upper_hatch_finisher/8/8')description='Hatch trim, S09 → D09. A shaped insert supports the narrow end.';
 if(usePrototype)description='S07 → D07. Uses a prototype thumb cover and a wider turn between racks.';
 for(const id of ['source-cell','target-cell'])$(id).disabled=usePrototype||['starting','running','paused','pausing','stopping'].includes(state.status);
 setText('order-description',description);
}
function drawStock(s){
 const b=s.batch,inv=s.result?.inventory||b?.inventory;
 const n=inv?.source.length||15;
 const items=new Map((inv?.parts||[]).map(p=>[p.unit,p.family]));
 ['source','target'].forEach((side,sidx)=>{
  const node=$(sidx?'dest-stock':'supply-stock'),prefix=sidx?'D':'S';
  const selection=b?.active?.[side];
  const viewKey=[n,side,(inv?.[side]||[]).join(),selection??'-',!!inv].join('|');
  if(node.dataset.frame===viewKey)return;
  node.dataset.frame=viewKey;
  const cells=[];
  for(let slot=0;slot<n;slot++){
   const i=n===15?Math.floor(slot/5)*5+4-slot%5:slot;
   const family=inv?items.get(inv[side][i]):(sidx?null:families[i%3]);
   const ix=families.indexOf(family),cell=document.createElement('div'),label=document.createElement('b'),part=document.createElement('small');
   cell.className='stock-cell'+(ix>=0?' family-'+ix:' empty')+(i===selection?' selected':'');label.textContent=prefix+String(i+1).padStart(2,'0');part.textContent=ix>=0?shortNames[ix]:'Empty';
   cell.append(label,part);cells.push(cell);
  }
  node.replaceChildren(...cells);
 });
 setText('stock-status',inv?(s.result?'At end of order':'Measured shelf occupancy'):'Starting layout');
}
function showOrderProgress(s){
 const b=s.batch,r=s.result;
 const line=r?.orders_requested?r.completed+' of '+r.orders_requested+' placed':b?b.completed+' of '+b.total+' placed · Moving S'+(b.active.source+1)+' to D'+(b.active.target+1):'';
 setText('unit-progress',line);$('unit-progress').hidden=!line;
}
$('quantity').onchange=()=>{orderDisplay();if(!state.batch)drawStock(state);};
$('part').onchange=()=>{
 fillSources();$('target-cell').value=$('source-cell').value;
 if($('part').value===prototypeDoor){$('seed').value='3';$('backend').value='warp';updateGaits(state);$('gait').value='sonic-aisle';}
 orderDisplay();
};
for(const id of ['source-cell','target-cell','gait'])$(id).addEventListener('change',orderDisplay);
$('seed').addEventListener('input',orderDisplay);
orderDisplay();
$('read-order').onclick=async()=>{
 try{
  const response=await fetch('/api/whole-body/read-order',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({text:$('order-text').value})});
  const result=await response.json();if(!response.ok)throw Error(result.error);
  $('quantity').value=result.count;
  if(result.mode==='single'){$('part').value=result.part;fillSources();$('source-cell').value=result.source;$('target-cell').value=result.target;}
  orderDisplay();$('notice').textContent='';$('order-text').closest('details').open=false;$('start').focus();
 }catch(err){$('notice').textContent=err.message;}
};
$('order-text').addEventListener('keydown',e=>{if(e.key==='Enter'){e.preventDefault();$('read-order').click();}});
function route(){
 const dev=location.hash==='#developer';
 if(location.hash==='#recordings-section'||location.hash==='#recordings')openPanel('recordings-dialog');
 if(location.hash==='#manager'){location.replace('/bench#manager');return;}
 $('operator-pane').hidden=dev;$('developer-pane').hidden=!dev;
 $('page-title').textContent=dev?'Live diagnostics':'Fill the assembly rack';
 for(const [id,on] of [['operator-tab',!dev],['developer-tab',dev]]){if(on)$(id).setAttribute('aria-current','page');else $(id).removeAttribute('aria-current');}
 if(dev)showDeveloper(state);
 showCameras(state);
}
function updateGaits(s){
 const gs=s.gaits?.[$('backend').value]||[];
 if(Array.from($('gait').options).map(x=>x.value).join()!==gs.join())
  $('gait').replaceChildren(...gs.map(v=>new Option(v==='sonic'?'NVIDIA SONIC':v==='sonic-aisle'?'SONIC carry + Unitree docking':'Unitree G1 policy',v)));
}
function datum(label,value){const e=document.createElement('div');e.className='datum';const t=document.createElement('small'),b=document.createElement('b');t.textContent=label;b.textContent=value;e.append(t,b);return e;}
function moduleCard(label,activity,detail,quiet){
 const m=document.createElement('div');m.className='module';const b=document.createElement('b'),s=document.createElement('span'),d=document.createElement('small');b.textContent=label;s.textContent=activity;s.className=quiet?'quiet':'';d.textContent=detail;m.append(b,s,d);return m;
}
function drawMap(d,order,batch){
 const c=$('map'),ctx=c.getContext('2d'),W=c.width,H=c.height;
 ctx.clearRect(0,0,W,H);
 const sx=y=>36+(y+.92)*(W-68)/3.45,sy=x=>12+(.85-x)*(H-32)/2.12;
 function fixture(x1,y1,x2,y2,fill){const l=sx(y1),r=sx(y2),a=sy(x1),b=sy(x2);ctx.fillStyle=fill;ctx.fillRect(Math.min(l,r),Math.min(a,b),Math.abs(r-l),Math.abs(b-a));ctx.strokeStyle='#72917d';ctx.strokeRect(Math.min(l,r),Math.min(a,b),Math.abs(r-l),Math.abs(b-a));}
 for(let i=0;i<5;i++){
  fixture(.273,(i-2.5)*.31,.64,(i-1.5)*.31,batch?.active?.source%5===i?'#e6bd75':'#d3dfd1');
  fixture(-.12-(i-2.5)*.225,1.973,-.12-(i-1.5)*.225,2.34,batch?.active?.target%5===i?'#e6bd75':'#d3dfd1');
 }
 ctx.fillStyle='#314a38';ctx.textAlign='center';ctx.font='15px system-ui';
 ctx.fillText('Supplier rack',sx(0),sy(.75));ctx.fillText('Sequencing dolly',sx(2.05),sy(.66));
 if(!d?.base_xy_yaw)return;
 const [x,y,a]=d.base_xy_yaw; const xs=sx(y),ys=sy(x);
 ctx.strokeStyle='#2e6a48';ctx.lineWidth=3;ctx.setLineDash([7,5]);ctx.beginPath();ctx.moveTo(xs,ys);
 (d.route||[]).forEach(p=>ctx.lineTo(sx(p[1]),sy(p[0])));ctx.stroke();ctx.setLineDash([]);
 ctx.fillStyle='#10482e';ctx.beginPath();ctx.arc(xs,ys,7,0,2*Math.PI);ctx.fill();
 ctx.beginPath();ctx.moveTo(xs,ys);ctx.lineTo(xs+14*Math.sin(a),ys-14*Math.cos(a));ctx.stroke();
}
function showDeveloper(s){
 const d=s.diagnostics,ended=!['running','starting','pausing','paused','stopping'].includes(s.status);
 if(!$('developer-pane').hidden)setText('page-title',d&&ended?'Run diagnostics':'Live diagnostics');
 setText('phase-label',d&&ended?'Final sample':s.status==='paused'?'Paused at':'Current phase');
 setText('modules-heading',d&&ended?'Controllers at last sample':'Controllers');
 setText('settings-heading',ended?'Next transfer settings':'Current transfer settings');
 $('dev-phase').textContent=terminalPlacement(s)?.title||title(s.phase)||'Waiting for an order';$('dev-time').textContent=(s.seconds||0).toFixed(2)+' s';
 const gaitCode=s.order?.gait||$('gait').value;
 const gait=gaitCode==='sonic'?'NVIDIA SONIC':gaitCode==='sonic-aisle'?'SONIC carry + Unitree docking':'Unitree gait';
 const activity=ended?(d?'Last sample':'Waiting'):s.status==='paused'?'Paused':s.status==='pausing'?'Pausing':s.status==='stopping'?'Stopping':d?'Running':'Starting';
 const active=Boolean(d)&&s.status==='running';
 const stationHold=['reach_pre','reach','close','lift','lower','open','withdraw'];
 const travel=s.phase==='carry';
 const navMode=s.phase==='walk_to_source'||travel?'Following route':stationHold.includes(s.phase)?'Holding dock':'Docking';
 const gaitMode=gaitCode==='sonic-aisle'&&d?(d.sonic_weight>.99?'SONIC walking':d.sonic_weight>.01?'Gait handoff':'Unitree docking'):d&&Math.hypot(...d.velocity_command.slice(0,2))>.065?'Walk command':'Balance command';
 const armMode=({walk_to_source:'Arm parked',reach_pre:'Approach',enter:'Approach',reach:'Align fingers',close:'Gripping',lift:'Lift',extract:'Retract',carry:'Hold grasp',orient_payload:'Turn part edge-on',preinsert:'Align slot',insert:'Insert',lower:'Lower',open:'Release',withdraw:'Withdraw'})[s.phase]||activity;
 const modules=[
  ['Map navigation',active?navMode:activity,d?(d.goal_reached?'Docking tolerance reached':(active?'Following the surveyed aisle and rack route':'Last route on the surveyed cell map')):'Routes the robot between the two carts'],
  ['AprilTag visual servo',!active?activity:d.localization_lost?'Lost':d.fix_age_s!==null&&d.fix_age_s<.45?'Optical fix':'Foot odometry',d?'Tag IDs '+(s.tag_ids?.join(', ')||'none in last image')+' · last fix '+(d.fix_age_s??'—')+' s ago':'Corrects the docking pose with the onboard camera'],
  [gait,active?gaitMode:activity,d?(d.planner_calls!==null?d.planner_calls+' motion plans · ':'')+d.tracker_calls+' gait updates':'Drives the leg joints from the requested speed and heading'],
  ['Right hand · Code as Policy',active?armMode:activity,d?title(s.phase)+' · finger closure '+Math.round(100*d.closure)+'%':'Commands the right arm and Dex3 fingers through grasp, carry and release'],
  [(s.order?.backend||$('backend').value)==='warp'?'MuJoCo Warp':'MuJoCo physics',activity,d?d.device+' · '+d.physics_steps.toLocaleString()+' steps':'Integrates robot, part and rack contacts in one world']
 ];
 $('modules').replaceChildren(...modules.map(m=>moduleCard(...m,!d||ended)));
 $('nav-stats').replaceChildren(datum('Valid fixes / frames',d?s.tag_fixes+' / '+s.tag_frames:'—'),datum('Docking tolerance',d?(d.goal_reached?'Reached':'Outside'):'—'),datum('Simulation speed',s.performance?s.performance.real_time_factor.toFixed(2)+'× real time':'—'),datum('Camera delivery',currentFps(s,'developer')));
 const v=d?.velocity_command,p=d?.base_xy_yaw;
 $('base-stats').replaceChildren(datum('Estimated base x, y',p?p.slice(0,2).map(x=>x.toFixed(2)).join(', ')+' m':'—'),datum('Requested forward, sideways',v?v.slice(0,2).map(x=>x.toFixed(2)).join(', ')+' m/s':'—'));
 $('force-stats').replaceChildren(datum('Finger contacts',d?(d.pad_names.join(', ')||'None'):'—'),datum('Shelf supports part',d?(s.shelf?'Yes':'No'):'—'),datum('Left / right foot landings',s.footfalls?s.footfalls.join(' / '):'—'),datum('Peak commanded leg torque',d?d.max_leg_torque_nm+' N·m':'—'),datum('Peak robot–rack normal force',d&&(d.backend==='warp'||d.rack_peak_pair)?d.rack_peak_n+' N':'—'),datum('Peak contact pair',d?.rack_peak_pair||'—'));
 drawMap(d,s.order,s.batch);
 $('map').setAttribute('aria-label',s.batch?'Supplier cell '+(s.batch.active.source+1)+' to assembly cell '+(s.batch.active.target+1)+(p?'. Estimated robot position '+p.slice(0,2).map(x=>x.toFixed(2)).join(', ')+' metres.':'.'):'Map of the supplier cart and the assembly rack');
 const ev=(s.events||[]).filter(e=>e&&e.phase&&Number.isFinite(Number(e.t)));
 const clock=Number(s.seconds);
 $('phase-timings').replaceChildren(...(ev.length?ev.map((e,i)=>{const li=document.createElement('li'),t=document.createElement('time'),n=ev[i+1],end=n?Number(n.t):(Number.isFinite(clock)?clock:NaN),dur=end-Number(e.t);
  t.textContent=Number.isFinite(dur)&&dur>=0?dur.toFixed(2)+' s':'—';li.append(t,title(e.phase)+(!n&&!ended&&Number.isFinite(dur)?' (so far)':''));return li;}):[Object.assign(document.createElement('li'),{textContent:'—'})]));
 if(s.events?.length){$('events').replaceChildren(...s.events.slice().reverse().map(e=>{const li=document.createElement('li'),t=document.createElement('time');t.textContent=Number(e.t).toFixed(2)+' s';li.append(t,title(e.phase||e.event||e.type)+(e.reason?' · '+title(e.reason):''));return li;}));}
 else $('events').replaceChildren(document.createTextNode(ended?'Waiting for a work order.':'Waiting for the first transition.'));
}
function show(s){
 state=s;
 $('archived-run').href=s.id?'/history?run='+encodeURIComponent(s.id):'/history';
 $('archived-run').textContent=s.id?'Open this run in history':'View team run history';
 setText('station-access',s.team_station?'Shared G1':'');
 document.body.classList.toggle('watch-station',Boolean(s.spectator));
 if(s.spectator){
  const running=['running','paused','starting','pausing','stopping'].includes(s.status);
  setText('page-title',location.hash==='#developer'?'Run diagnostics':running?'Live rack order':'Watch the G1');
  document.body.classList.toggle('watch-idle',!running);
  if(!running&&location.hash!=='#developer'&&!$('recording-player').dataset.initialized){
   $('recording-player').dataset.initialized='1';openPanel('recordings-dialog');
  }
 }
 const keys=s.backends||[];const active=['starting','running','paused','pausing','stopping'].includes(s.status);
 if($('backend').options.length!==keys.length){$('backend').replaceChildren(...[...keys].reverse().map(k=>new Option(k==='warp'?'MuJoCo Warp · CUDA GPU':'MuJoCo · CPU',k)));}
 if(!keys.length&&s.status==='idle'&&!s.spectator)setText('notice','The RTX 5090 worker is not connected.');
 if(active&&s.order){$('backend').value=s.order.backend;$('solver-capacity').value=s.order.solver_capacity||'full';}
 updateGaits(s);
 if(active&&s.order){$('quantity').value=s.order.count;if(s.order.mode==='single'&&families.includes(s.order.part)){$('part').value=s.order.profile===prototypeDoor?prototypeDoor:s.order.part;fillSources();$('source-cell').value=s.order.source;$('target-cell').value=s.order.target;}$('seed').value=s.order.seed;$('gait').value=s.order.gait;}
 if($('backend').value!=='warp')$('solver-capacity').value='full';
 $('solver-capacity').disabled=active||$('backend').value!=='warp';
 orderDisplay();
 setText('status',s.status==='placed'?'Order complete':names[s.status]||s.status);$('status').classList.toggle('warning',['failed','error','canceled'].includes(s.status));
 $('start').disabled=active||!keys.length||requesting;for(const id of ['quantity','part','seed','backend','gait','read-order','order-text'])$(id).disabled=active;
 drawStock(s);showOrderProgress(s);$('pause').disabled=requesting||!['running','paused'].includes(s.status);$('pause').textContent=s.status==='paused'?'Resume':'Pause';$('cancel').disabled=requesting||!['running','paused','pausing','starting'].includes(s.status);
 setText('stage',terminalPlacement(s)?.title||title(s.phase));$('clock').textContent=(s.seconds||0).toFixed(2)+' s';
 const terminal=['failed','canceled','error'].includes(s.status);
 const lastPhase=track.includes(s.phase)?s.phase:(s.events||[]).slice().reverse().find(e=>track.includes(e.phase))?.phase;
 const idx=track.indexOf(lastPhase);
 const step=idx<0?-1:idx<7?0:idx===7?1:2;
 Array.from(document.querySelectorAll('.step-track div')).forEach((n,i)=>{
  n.classList.toggle('on',i<=step);n.classList.toggle('current',i===step&&!terminal);
  n.classList.toggle('stopped',i===step&&terminal);
  if(i===step)n.setAttribute('aria-current','step');else n.removeAttribute('aria-current');
 });
 showCameras(s);
 const r=s.result;
 $('measurements').hidden=!r; if(r&&s.id)$('measurements').href='/api/whole-body/measurements/'+s.id;
 $('outcome').hidden=!r&&!terminal;$('result-trigger').hidden=$('outcome').hidden;$('outcome').classList.toggle('warning',terminal);
 const order=s.order;
 const partName=order?Array.from($('part').options).find(o=>o.value===order.part)?.text||order.part:'';
 setText('last-order',order?partName+' · Supplier slot '+(order.source+1)+' → Assembly slot '+(order.target+1):'');
 if(r?.status==='error'){
   setText('last-order',(r.completed||0)+' placed before the interruption');
   setText('outcome-title','Simulator interrupted');
   setText('outcome-text',r.worker_error||s.reason||'The recorded motion is available for review.');
 }else if(r?.status==='canceled'){
   setText('last-order',(r.completed||0)+' of '+(r.orders_requested||1)+' placed');
   setText('outcome-title','Order canceled');
   setText('outcome-text','The operator stopped the order at '+r.t.toFixed(1)+' seconds.');
 }else if(r?.orders_requested){
   const last=r.transfers?.at(-1);
   setText('last-order',r.completed+' of '+r.orders_requested+' requested parts placed');
   setText('outcome-title',r.success?'Order complete':'Order stopped');
   let reason='';
   if(!r.success&&last){
     if(terminalPlacement(s))reason=terminalPlacement(s).detail;
     else {
       const slot=r.orders[r.orders_attempted-1];
       const family=Array.from($('part').options).find(o=>o.value===last.part)?.textContent;
       reason=(family&&slot?family+' (S'+String(slot.source+1).padStart(2,'0')+' → D'+String(slot.target+1).padStart(2,'0')+'). ':'')+title(last.operator_request||last.handoff_reason||last.final_phase)+'.';
     }
     const remaining=r.orders_requested-r.orders_attempted;
     if(remaining)reason+=' '+remaining+(remaining===1?' part was':' parts were')+' still waiting.';
   }
   setText('outcome-text',r.correctly_occupied_targets+(r.correctly_occupied_targets===1?' cell holds its assigned part. ':' cells hold their assigned parts. ')+reason);
 }else if(r){
   setText('outcome-title',r.success?'Part placed':terminalPlacement(s)?.title||(s.status==='canceled'?'Transfer canceled':'Transfer needs attention'));
   let message;
   if(r.success){
     const error=Number.isFinite(r.error_m)?' Placement error '+Math.round(r.error_m*1000)+' mm.':'';
     message='The hand released the part onto the destination shelf.'+error;
     if(r.robot_fixture_contacts?.length)message+=' The robot touched the rack during this transfer.';
   }else if(terminalPlacement(s)){
     message=terminalPlacement(s).detail;
   }else if(r.final_phase==='dropped'){
     message=lastPhase==='carry'?'The part fell while crossing the aisle.':'The part fell before placement.';
   }else{message=title(r.final_phase)+'.';}
   setText('outcome-text',message);
 }else if(terminal){
   setText('outcome-title',s.status==='canceled'?'Transfer canceled':'Transfer interrupted');
   setText('outcome-text',s.reason||'Start a new work order when ready.');
 }
 $('runfilm').hidden=!s.film;
 if(s.film){
  const role=location.hash==='#developer'?'developer':'operator';
  const replay=new URLSearchParams({run:s.id,camera:$(role+'-view').value||'wide'});
  $('runfilm').href='/whole-body?'+replay+'#'+role;
 }
 setText('filmpending',s.render==='rendering'?'Rendering this run on the RTX 5090…':s.render==='failed'?'The run was saved. Its video could not be rendered.':'');
 if(location.hash==='#developer'||$('log-dialog').open)showDeveloper(s);
}
async function poll(){if(working||requesting)return;working=true;try{const r=await fetch('/api/whole-body');if(!r.ok)throw Error();show(await r.json());if(unplugged)$('notice').textContent='';unplugged=false}catch{unplugged=true;$('notice').textContent='Connection lost. Reconnecting to the robot simulation.'}finally{working=false}}
async function send(data){if(requesting)return;requesting=true;$('start').disabled=true;$('notice').textContent='';
 try{const r=await fetch('/api/whole-body/command',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({...data,run_id:state.id})});const s=await r.json();if(!r.ok)throw Error(s.error);show(s)}catch(e){$('notice').textContent=e.message}finally{requesting=false;poll()}}
$('backend').onchange=()=>{updateGaits(state);orderDisplay();};
$('form').onsubmit=e=>{e.preventDefault();send({action:'start',mode:Number($('quantity').value)===1?'single':'batch',count:Number($('quantity').value),part:selectedPart(),profile:Number($('quantity').value)===1&&$('part').value===prototypeDoor?prototypeDoor:'baseline',source:Number($('source-cell').value),target:Number($('target-cell').value),seed:Number($('seed').value),backend:$('backend').value,solver_capacity:$('backend').value==='warp'?$('solver-capacity').value:'full',gait:$('gait').value})};
$('pause').onclick=()=>send({action:state.status==='paused'?'resume':'pause'});$('cancel').onclick=()=>send({action:'cancel'});
fetch('/api/whole-body/results').then(r=>r.json()).then(r=>{if(r.display)setText('trials',r.display);}).catch(()=>{});
let kpiReport;
function showKpis(){
 const [key,family]=$('kpi-cohort').value.split('/');
 const group=kpiReport?.cohorts[key];
 const c=family?group?.by_family[family]:group;
 if(!c||!c.attempted){setText('kpi-count','Waiting for the scored trials.');$('kpi-values').replaceChildren();return;}
 const fraction=n=>n+' / '+c.attempted+' ('+Math.round(100*n/c.attempted)+'%)';
 setText('kpi-count',c.accepted+' accepted placement'+(c.accepted===1?'':'s')+' in '+c.attempted+' attempted transfer'+(c.attempted===1?'':'s')+(c.unattempted?(' · '+c.unattempted+' unattempted'):c.expected_cases>c.attempted?' · '+c.expected_cases+' scheduled':'')+'.');
 const compute=kpiReport.measurements.inference_compute;
 const rows=[
  ['Parts dropped',fraction(c.drops)],
  ['Operator needed',fraction(c.intervention_required)],
  ['Cycle time',c.accepted_median_s===null?'No completed transfers':c.accepted_median_s+' s median · completed transfers'],
  ['New training episodes','0 teleoperation · 0 human video'],
  ['Inference device',compute.short_label||'Workstation CPU · Orin untested']
 ];
 for(const r of c.extra_rows||[])rows.push(r);
 const box=$('kpi-values');box.replaceChildren();
 for(const [name,value] of rows){const dt=document.createElement('dt'),dd=document.createElement('dd');dt.textContent=name;dd.textContent=value;box.append(dt,dd);}
}
let coverageCell=8;
function drawCoverage(){
 const cohort=kpiReport?.cohorts.shelves;
 const cells=$('coverage-cells');
 cells.replaceChildren();
 const trials=new Map((cohort?.trials||[]).map(row=>[row.source_cell,row]));
 const cellName=(prefix,i)=>prefix+String(i).padStart(2,'0');
 for(let row=0;row<3;row++){
  for(let col=4;col>=0;col--){
   const i=row*5+col+1,trial=trials.get(i),button=document.createElement('button');
   const status=trial?(trial.accepted?'Placed':'Stopped'):'Pending';
   button.type='button';button.dataset.result=status;
   button.setAttribute('aria-pressed',String(i===coverageCell));
   button.setAttribute('aria-label',cellName('S',i)+', '+status);
   const label=document.createElement('strong'),result=document.createElement('small');
   label.textContent=cellName('S',i);result.textContent=status;
   button.append(label,result);button.onclick=()=>{coverageCell=i;drawCoverage();cells.querySelector('[aria-pressed=true]').focus();};
   cells.append(button);
  }
 }
 const selected=trials.get(coverageCell);
 if(selected){
  const name=shortNames[families.indexOf(selected.family)];
  const detail=selected.accepted?'Placed in '+selected.simulated_seconds.toFixed(1)+' s':selected.stop==='finished'?'Final placement missed tolerance':title(selected.stop);
  setText('coverage-result',cellName('S',selected.source_cell)+' → '+cellName('D',selected.destination_cell)+' · '+name+'. '+detail+'.');
 }else setText('coverage-result',cellName('S',coverageCell)+' is awaiting a scored run.');
 setText('coverage-total',cohort?cohort.accepted+' of '+cohort.attempted+' independent transfers placed. Each started with a fresh shipment.':'Waiting for the rack measurements.');
}
function loadKpis(){
 fetch('/api/whole-body/nissan-kpis').then(r=>{if(!r.ok)throw Error();return r.json();})
 .then(report=>{kpiReport=report;showKpis();drawCoverage();}).catch(()=>setText('kpi-count','Trial measurements are unavailable.'));
}
$('kpi-cohort').onchange=showKpis;
const viewNames={wide:'Both racks',robot:'Follow G1 · third person',source:'Supplier rack',destination:'Assembly rack',grip:'Right-hand close-up',head:'G1 head camera · first person',eye:'Docking camera · AprilTags'};
const cameraDefaults={operator:'wide',developer:'robot'};
const pinnedView={};
const openStreams={};
const switching={};
const retryAt={};
function currentFps(s,role){
 const named=$(role+'-view').value==='eye'?'eye':role, camera=s.shared_cameras?.[$(role+'-view').value]||s.cameras?.[named];
 return Number.isFinite(camera?.received_fps)?camera.received_fps.toFixed(1)+' frames/s':'—';
}
function selectPicture(role,url){
 const node=$(role==='operator'?'picture':'eye');
 if(openStreams[role]===url)return;
 openStreams[role]=url;
 if(url)node.src=url;else node.removeAttribute('src');
}
function showCameras(s){
 const visible=location.hash==='#developer'?'developer':'operator';
 for(const role of Object.keys(cameraDefaults)){
  const select=$(role+'-view'),node=$(role==='operator'?'picture':'eye'),caption=role==='operator'?'feed':'eye-wait';
  if(document.hidden||$('recordings-dialog').open||role!==visible){if(/\/(live|watch)\//.test(openStreams[role]||''))selectPicture(role,'');continue;}
  if(!pinnedView[role]&&s.views?.[role])select.value=s.views[role];
  const view=select.value||cameraDefaults[role];
  const active=['running','paused','starting','pausing','stopping'].includes(s.status);
  const key=view==='eye'?'eye':role;
  const info=s.cameras?.[key];
  node.alt=viewNames[view]+' camera';
  if((s.spectator||s.team_station)&&s.id&&active){
   node.hidden=false;selectPicture(role,'/api/whole-body/watch/'+s.id+'/'+view);
   const stamp=s.shared_cameras?.[view]?.sim_s;
   setText(caption,'Live · '+viewNames[view]+(Number.isFinite(stamp)?' · '+stamp.toFixed(1)+' s':''));
  }else if(s.team_station&&s.id&&!active){
   const final=s.render==='ready', available=final||s.shared_cameras?.[view];
   node.hidden=!available;
   selectPicture(role,available?'/api/whole-body/last/'+s.id+'/'+view+(final?'?final=1':''):'');
   setText(caption,final?'End of this order · '+viewNames[view]:available?'Last captured frame · '+Number(s.shared_cameras[view].sim_s).toFixed(1)+' s':'Preparing this camera’s recording…');
  }else if(s.camera_protocol===2&&s.id&&active&&s.views?.[role]===view&&!switching[role]){
   if((retryAt[role]||0)<=Date.now()){
    selectPicture(role,'/api/whole-body/live/'+s.id+'/'+role+'/'+view);
   }
   node.hidden=!info||info.view!==view;
   setText(caption,info?.view===view?(view==='eye'?'Onboard camera':'Live · '+viewNames[view])+' · '+Number(info.sim_s).toFixed(1)+' s':s.camera_error||'Opening camera…');
  }else if(s.id&&!s.camera_protocol&&(view==='wide'||view==='eye')&&(view==='eye'?s.sensor_number:s.frame_number)){
   node.hidden=false;const n=view==='eye'?s.sensor_number:s.frame_number;
   selectPicture(role,'/api/whole-body/'+(view==='eye'?'eye':'frame')+'.jpg?at='+s.id+'-'+n);
   setText(caption,viewNames[view]+' · '+Number(s.visual?.sim_s??s.seconds).toFixed(1)+' s');
  }else if(!active&&s.id&&s.camera_protocol===2&&info?.view===view){
   node.hidden=false;selectPicture(role,'/api/whole-body/still/'+s.id+'/'+role+'/'+view);
   setText(caption,'Last camera frame · '+Number(info.sim_s).toFixed(1)+' s');
  }else{
   const station=view==='wide'?'/media/rack-order.jpg':'/media/rack-view-'+view+'.jpg';
   node.hidden=view==='eye'||active;
   if(s.spectator&&s.status==='idle')node.hidden=true;
   if(!node.hidden)selectPicture(role,station);else selectPicture(role,'');
   setText(caption,view==='eye'?'Robot camera starts with the order':active?'Opening camera…':'Station preview · '+viewNames[view]);
  }
 }
}
for(const role of Object.keys(cameraDefaults)){
 const select=$(role+'-view'),node=$(role==='operator'?'picture':'eye');
 select.replaceChildren(...Object.entries(viewNames).map(([v,label])=>new Option(label,v)));select.value=cameraDefaults[role];
 select.onchange=async()=>{
  const view=select.value;pinnedView[role]=true;
  if(state.spectator||state.team_station){showCameras(state);return;}
  switching[role]=true;showCameras(state);
  try{
   const r=await fetch('/api/whole-body/command',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action:'view',role,view})});
   const reply=await r.json();if(!r.ok)throw Error(reply.error||'Camera switch failed');
   switching[role]=false;delete pinnedView[role];show(reply);
  }catch(err){switching[role]=false;delete pinnedView[role];setText('notice',err.message);showCameras(state);}
 };
 node.addEventListener('error',()=>{if(/\/(live|watch)\//.test(openStreams[role]||'')){openStreams[role]='';retryAt[role]=Date.now()+600;}});
}
const video=$('recorded-video'),chooser=$('recording-choice'),angle=$('recording-view');
const recordedCameras={
 'policy-head':'G1 head · controller input','policy-wrist':'Right wrist · controller input',
 wide:'Both racks',robot:'Follow G1',source:'Source rack',destination:'Destination rack',
 grip:'Right-hand close-up',head:'G1 head · replay',eye:'Docking view · replay'
};
const recordedStatuses={completed:'Completed',needs_help:'Needed help',failed:'Failed',canceled:'Canceled',interrupted:'Interrupted'};
const recordedDate=new Intl.DateTimeFormat(undefined,{year:'numeric',month:'short',day:'numeric',hour:'numeric',minute:'2-digit',second:'2-digit'});
let recordings=[],pendingSeek=null,recordingVersion=0,currentMovie='',runKey='',loadingRecordings=null;
let initialCamera=linkSettings.get('camera'),initialTime=Number(linkSettings.get('time'));
let archiveIndex=new Map(),indexReadAt=0;
let selectedDetail=null;
function viewFromUrl(path){
 if(typeof path!=='string'||!path.startsWith('/api/whole-body/video/'))return null;
 const name=path.split('/').at(-1);
 return Object.hasOwn(recordedCameras,name)?name:null;
}
function archivedId(id){return id.startsWith('onboard-')?id.slice(8):id;}
function recordedRoute(row){
 return row.label.match(/S\d{2}\s*→\s*D\d{2}/)?.[0]||
  (row.requested>1?row.requested+'-part order':row.label.match(/\bS\d{2}\b/)?.[0])||row.label;
}
function recordedTitle(item){
 const row=item.archive;
 if(!row)return item.label;
 const date=row.started||row.finished;
 const outcome=recordedStatuses[row.status]||'';
 const qty=row.requested>1&&Number.isFinite(row.completed)?' ('+row.completed+'/'+row.requested+')':'';
 return [date?recordedDate.format(new Date(date*1000)):'',recordedRoute(row),outcome+qty].filter(Boolean).join(' · ');
}
async function recordingIndex(){
 if(Date.now()-indexReadAt<60000)return archiveIndex;
 async function page(number){
  const reply=await fetch('/api/whole-body/history?size=100&page='+number,{cache:'no-store'});
  if(!reply.ok)throw Error('Run history is unavailable.');
  return reply.json();
 }
 const first=await page(1);
 const rows=first.runs.slice();
 // Read the older pages only when the dialog is open. Paginated results may overlap if another order starts.
 for(let n=2;n<=Math.ceil(first.total/100);n++)rows.push(...(await page(n)).runs);
 archiveIndex=new Map(rows.map(row=>[row.id,row]));
 indexReadAt=Date.now();
 return archiveIndex;
}
async function loadRecordings(){
 if(loadingRecordings)return loadingRecordings;
 loadingRecordings=refreshRecordings().finally(()=>{loadingRecordings=null;});
 return loadingRecordings;
}
async function refreshRecordings(){
 try{
  const [response,rows]=await Promise.all([fetch('/api/whole-body/recordings'),recordingIndex().catch(()=>archiveIndex)]);
  if(!response.ok)throw Error('Could not load recordings.');
  const list=await response.json();
  const known=new Set(list.map(i=>i.id));
  for(const row of rows.values()){
   const cam=viewFromUrl(row.recording_url);
   if(!cam)continue;
   const id=row.station==='Onboard'?'onboard-'+row.id:row.id;
   if(!known.has(id))list.push({id,label:row.label,views:{[cam]:row.recording_url},manifest:{},full:true});
  }
  if(!list.length){
   const fallback=await fetch('/api/whole-body/recording');
   if(!fallback.ok)throw Error('No recordings are available yet.');
   const v=await fallback.json();
   list.push({id:'reference',label:'Factory rack trial',views:{wide:v.url},manifest:{encoded_seconds:v.duration,
     playback_speed:v.speed,plan_size:v.requested,placed_at_end_of_run:v.placed},full:!v.excerpt});
  }
  for(const item of list)item.archive=rows.get(archivedId(item.id));
  list.sort((a,b)=>((b.archive?.started||b.archive?.finished||0)-(a.archive?.started||a.archive?.finished||0))||a.id.localeCompare(b.id));
  const key=JSON.stringify(list.map(i=>[i.id,recordedTitle(i),Object.keys(i.views),i.manifest.encoded_seconds]));
  if(key===runKey)return;
  const previous=chooser.value,requested=linkSettings.get('run');
  const groups=[document.createElement('optgroup'),document.createElement('optgroup')];
  groups[0].label='Run history · newest first';groups[1].label='Recordings without a dated run record';
  for(const item of list)groups[item.archive?.started||item.archive?.finished?0:1].append(new Option(recordedTitle(item),item.id));
  recordings=list;runKey=key;chooser.replaceChildren(...groups.filter(g=>g.childElementCount));
  const preferred=list.find(i=>i.id===previous)||list.find(i=>requested&&(i.id===requested||i.archive?.id===requested));
  if(preferred)chooser.value=preferred.id;
  setRecording(chooser.value===previous);
 }catch(err){setText('recorded-status',err.message);}
}
function historyMoment(){
 const link=$('recording-history'),item=recordings.find(i=>i.id===chooser.value);
 if(!item?.archive||!angle.value){link.hidden=true;link.removeAttribute('href');return;}
 const t=pendingSeek?.time??video.currentTime;
 const params=new URLSearchParams({run:item.archive.id,camera:angle.value,time:(Number.isFinite(t)?t:0).toFixed(2)});
 link.href='/history?'+params;link.hidden=false;
}
function showRecordingViews(item,selection,preserve){
 angle.replaceChildren(...Object.entries(recordedCameras).filter(([key])=>item.views[key]).map(([key,name])=>new Option(name,key)));
 if(item.views[selection])angle.value=selection;
 angle.disabled=angle.options.length<2;
 if($('recording-player').open)chooseMovie(preserve);
 historyMoment();
}
async function setRecording(preserve){
 const item=recordings.find(i=>i.id===chooser.value);
 if(!item)return;
 const token=Symbol();selectedDetail=token;
 video.poster=item.poster||'/media/rack-order.jpg';
 const wanted=initialCamera||angle.value||'grip';
 initialCamera=null;
 const m=item.manifest,row=item.archive;
 const span=m.encoded_seconds??(m.frames&&m.frame_rate?m.frames/m.frame_rate:null);
 const duration=Number.isFinite(span)?Math.round(span)+' s':null;
 const count=Number.isFinite(row?.completed)&&Number.isFinite(row?.requested)?
   row.completed+' of '+row.requested+(row.station==='Onboard'?' placed without help':' completed'):
   Number.isFinite(m.placed_at_end_of_run)&&Number.isFinite(m.plan_size)?m.placed_at_end_of_run+' of '+m.plan_size+' placed':null;
 const info=[duration,count,row?.label.match(/seed \d+/)?.[0]];
 if(!item.full)info.unshift('Excerpt');
 if(!row)info.unshift(item.label);
 setText('replay-description',info.filter(Boolean).join(' · '));
 if(row){
  try{
   const r=await fetch('/api/whole-body/history/'+encodeURIComponent(row.id),{cache:'no-store'});
   if(r.ok){
    const details=await r.json();
    for(const v of details.views||[]){const key=viewFromUrl(v.url);if(key)item.views[key]=v.url;}
   }
  }catch{}
 }
 if(selectedDetail!==token)return;
 showRecordingViews(item,wanted,preserve);
}
function chooseMovie(preserve=true){
 const item=recordings.find(i=>i.id===chooser.value);
 if(!item)return;
 const url=item.views[angle.value];
 if(currentMovie===url)return;
 const resume=pendingSeek?.resume??!video.paused;
 const at=initialTime>0?initialTime:preserve?(pendingSeek?.time??video.currentTime):0;initialTime=0;
 pendingSeek={time:Number.isFinite(at)?at:0,resume:resume||!currentMovie};
 const version=++recordingVersion;currentMovie=url;video.pause();
 video.addEventListener('loadedmetadata',()=>{
  if(version!==recordingVersion||!pendingSeek)return;
  const {time,resume}=pendingSeek;
  const desired=Math.max(0,Math.min(time,Math.max(0,video.duration-.04)));
  const finish=()=>{if(version!==recordingVersion)return;pendingSeek=null;if(resume&&$('recording-player').open)video.play().catch(()=>{});};
  if(Math.abs(video.currentTime-desired)>.01){video.addEventListener('seeked',finish,{once:true});video.currentTime=desired;}else finish();
 },{once:true});
 video.src=url;video.load();setText('recorded-status','');
}
video.addEventListener('error',()=>setText('recorded-status','The recording could not be opened. Try selecting the camera again.'));
for(const event of ['timeupdate','seeking','seeked','loadedmetadata'])video.addEventListener(event,historyMoment);
$('recording-history').addEventListener('click',historyMoment);
angle.onchange=()=>{chooseMovie(true);historyMoment();};
chooser.onchange=()=>{const old=$('recording-history');old.hidden=true;old.removeAttribute('href');setRecording(false);};
$('recording-player').addEventListener('toggle',()=>{
 if($('recording-player').open){if(!recordings.length)loadRecordings();else if(!currentMovie)setRecording(false);else video.play().catch(()=>{});}else video.pause();
});
$('runfilm').onclick=async e=>{
 if(!state.multiple_views)return;
 e.preventDefault();await loadRecordings();chooser.value=state.id;
 openPanel('recordings-dialog');setRecording(false);
};
function openPanel(id){
 const dialog=$(id);
 if(!dialog)return;
 for(const other of document.querySelectorAll('dialog[open]')){
  if(other!==dialog)other.close();
 }
 if(!dialog.open)dialog.showModal();
 if(id==='recordings-dialog')$('recording-player').open=true;
 if(id==='log-dialog')showDeveloper(state);
 if(id==='side-dialog'&&!$('developer-pane').hidden)showDeveloper(state);
 showCameras(state);
}
for(const button of document.querySelectorAll('[data-dialog]')){
 button.addEventListener('click',()=>openPanel(button.dataset.dialog));
}
for(const dialog of document.querySelectorAll('dialog')){
 dialog.querySelector('.dismiss').addEventListener('click',()=>dialog.close());
 dialog.addEventListener('click',event=>{
  if(event.target!==dialog)return;
  const box=dialog.getBoundingClientRect();
  if(event.clientX<box.left||event.clientX>box.right||event.clientY<box.top||event.clientY>box.bottom)dialog.close();
 });
 dialog.addEventListener('close',()=>{
  if(dialog.id==='recordings-dialog'){
   $('recording-player').open=false;video.pause();
  }
  if(dialog.id==='side-dialog'){
   for(const key of ['order','diagnostics']){
    const panel=$(key+'-panel');
    if(panel.parentElement===$('mobile-content'))$(key+'-slot').append(panel);
   }
  }
  showCameras(state);
 });
}
for(const button of document.querySelectorAll('[data-side]')){
 button.addEventListener('click',()=>{
  $('mobile-content').append($(button.dataset.side+'-panel'));
  openPanel('side-dialog');
 });
}
const compactLayout=matchMedia('(max-width:760px)');
compactLayout.addEventListener('change',()=>{if(!compactLayout.matches&&$('side-dialog').open)$('side-dialog').close();});
$('diag-section').addEventListener('change',()=>{
 for(const section of document.querySelectorAll('.diagnostic-detail'))section.hidden=section.id!==$('diag-section').value;
 if(['kpi-section','coverage-section'].includes($('diag-section').value))loadKpis();
 if(!$('developer-pane').hidden)showDeveloper(state);
});
if(['kpis','coverage'].includes(linkSettings.get('panel'))){
 $('diag-section').value=linkSettings.get('panel')==='kpis'?'kpi-section':'coverage-section';
 $('diag-section').dispatchEvent(new Event('change'));
 if(compactLayout.matches&&location.hash==='#developer')document.querySelector('[data-side="diagnostics"]').click();
}
if(linkSettings.get('run')||location.hash==='#recordings-section'||location.hash==='#recordings')openPanel('recordings-dialog');
setInterval(()=>{if(!document.hidden&&$('recordings-dialog').open)loadRecordings();},12000);
document.addEventListener('visibilitychange',()=>showCameras(state));route();window.addEventListener('hashchange',route);poll();setInterval(poll,550);
