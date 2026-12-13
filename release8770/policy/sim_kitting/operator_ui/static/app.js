'use strict';

const byId = (id) => document.getElementById(id);
const names = {
  idle: 'Ready', running: 'Running', paused: 'Paused', complete: 'Trial complete',
  attention: 'Operator needed', estop: 'Emergency stop', stopped: 'Stopped', failed: 'Trial failed',
  ready: 'Ready', queued: 'Queued', completed: 'Placed', needs_operator: 'Operator needed',
  estopped: 'Emergency stop', interrupted: 'Interrupted',
  air_duct: 'Air duct', a_pillar_trim: 'A-pillar trim', sill_trim: 'Sill trim',
  missed_grasp: 'Miss first grasp', persistent_miss: 'Miss every grasp', misplacement: 'Misplace part', drop: 'Drop part',
  navigate_source: 'Moving to the source rack', locate: 'Locating the part',
  align_at_entry:'Checking the part before insertion', clear_grasp_boss:'Moving the hand clear of the part',
  lift_from_tote:'Lifting the part over the tote wall', enter_source:'Reaching into the source cart',
  unseat:'Lifting the part clear of its supports', retract_source:'Pulling the part from the source cart',
  lift_clear:'Raising the part to carrying height', insert_target:'Inserting the part into the assembly fixture',
  retract_target:'Withdrawing the hand from the assembly fixture', close_hand: 'Closing the hand', lift: 'Lifting the part', carry: 'Carrying the part',
  preplace: 'Approaching the fixture', place: 'Placing the part', release: 'Releasing the part',
  clear_fixture: 'Retracting the hand', verify_placement: 'Checking placement', return_home: 'Returning home'
};
function label(value) {
  if (!value) return '—';
  return state?.catalog?.labels[value] || names[value] || value.replaceAll('_', ' ').replace(/^./, c => c.toUpperCase());
}
function el(tag, cls, str) {
  const node = document.createElement(tag);
  if (cls) node.className = cls;
  if (str != null) node.textContent = str;
  return node;
}
let state, connected = false, pending = 0, commandVersion = 0, lastFrame = -1, lastEvents, lastOrder, lastMetrics;
const dayText = (d) => [d.getFullYear(), String(d.getMonth()+1).padStart(2,'0'),String(d.getDate()).padStart(2,'0')].join('-');
byId('day').value = dayText(new Date());
const dayTime = new Intl.DateTimeFormat(undefined,{hour:'2-digit',minute:'2-digit',second:'2-digit',hourCycle:'h23'});
function notice(message, error=false) {
  const n = byId('notice');
  n.textContent = message;
  n.className = error ? 'notice error' : 'notice';
  n.hidden = !message;
}
function role() {
  const value = location.hash === '#manager' ? 'manager' : 'operator';
  byId('app').className = 'view-' + value;
  for(const name of ['manager','operator']) byId('tab-'+name).setAttribute('aria-pressed',String(value===name));
}
for(const button of document.querySelectorAll('[data-role]')) button.onclick = () => { location.hash = button.dataset.role; };
window.onhashchange = role;
role();

function showButtons() {
  const s = state || {queue:[]};
  const active = ['running','paused'].includes(s.status);
  const busy = !connected || pending > 0;
  const locked = s.estop_latched;
  const canEdit = !busy && !locked && !active;
  byId('estop').disabled = !connected;
  byId('estop').textContent = locked ? 'RELEASE E-STOP' : 'E-STOP';
  byId('b-start').disabled = !canEdit || s.next_move_queued || !['idle','complete'].includes(s.status) || !s.queue.some(j => j.status==='queued');
  byId('b-pause').disabled = busy || locked || s.status!=='running';
  byId('b-resume').disabled = busy || locked || s.status!=='paused';
  byId('b-stop').disabled = busy || locked || (!active && !s.next_move_queued);
  byId('reset').disabled = !canEdit || !s.queue.length;
  byId('a-retry').disabled = byId('reset').disabled;
  byId('clear').disabled = !canEdit || !s.queue.length;
  byId('add').disabled = busy || locked || s.kit_started || s.queue.length>=3;
  byId('workcell').disabled = !canEdit || s.kit_started;
  byId('transport').disabled = !canEdit || s.kit_started || s.workcell==='bench';
  byId('grip').disabled = !canEdit || s.kit_started || !s.taught_grasp_available;
  byId('import').disabled = !canEdit;
  byId('example').disabled = !canEdit;
  document.querySelector('[for="import"]').classList.toggle('disabled', !canEdit);
}
async function command(action, data={}, success='') {
  commandVersion++;
  pending++;
  showButtons();
  try {
    const response = await fetch('/api/command', {
      method:'POST', headers:{'Content-Type':'application/json'}, cache:'no-store',
      body: JSON.stringify({action,...data,request_id:crypto.randomUUID()})
    });
    const reply = await response.json();
    if(!response.ok) throw Error(reply.error || 'The simulator declined this command.');
    connected = true;
    draw(reply);
    notice(success);
    return true;
  } catch(error) { notice(error.message, true); if(action==='register_part'){byId('part-error').hidden=false;byId('part-error').textContent=error.message;}return false; }
  finally { pending--; showButtons(); }
}
for(const action of ['start','pause','resume','stop']) byId('b-'+action).onclick=()=>command(action);
byId('reset').onclick=byId('a-retry').onclick=()=>command('reset');
byId('estop').onclick=()=>command(state.estop_latched ? 'reset_estop' : 'estop');
byId('clear').onclick=()=>command('clear_queue');
byId('camera-select').onchange=e=>command('camera',{camera:e.target.value});
byId('transport').onchange=e=>command('transport',{transport:e.target.value});
byId('workcell').onchange=e=>command('workcell',{workcell:e.target.value});
byId('grip').onchange=e=>command('grasp_profile',{profile:e.target.value});
byId('add-form').onsubmit=(event)=>{
  event.preventDefault();
  command('add', {
    part:byId('part').value, source_slot:Number(byId('source').value), target_slot:Number(byId('target').value),
    seed:Number(byId('seed').value), fault:byId('fault').value || null
  }, 'Move added to the queue.');
};
byId('example').onclick=async()=>{
  try {
    const response=await fetch('/api/sample-job',{cache:'no-store'});
    if(!response.ok) throw Error('The three-part example is unavailable.');
    await command('import_job',{job:await response.json()},'Three-part kit loaded. Press START to run it.');
  } catch(error){notice(error.message,true);}
};
byId('import').onchange=async(event)=>{
  const file=event.target.files[0]; if(!file)return;
  try{
    if(file.size>245000) throw Error('Choose a JSON job smaller than 245 KB.');
    const job=JSON.parse(await file.text());
    await command('import_job',{job},'Loaded '+file.name+'. Review the moves, then press START.');
  } catch(error) { notice(error.message,true); }
  finally { event.target.value=''; }
};
byId('open-part').onclick=()=>{
  const form=byId('part-form'); form.reset();
  const limits=state.catalog.part_limits;
  const entries=[['length','length_mm',36],['width','width_mm',120],['height','height_mm',88],['mass','mass_g',85]];
  for(const [id,field,defaultValue] of entries){
    const input=byId('new-'+id); [input.min,input.max]=limits[field]; input.value=defaultValue;
  }
  byId('part-limits').textContent='Available range: length 24–56 mm, width 70–180 mm, height 64–112 mm, mass 25–2,000 g. Run a placement trial to check the grasp.';
  byId('part-error').hidden=true;byId('part-dialog').showModal();
};
byId('cancel-part').onclick=()=>byId('part-dialog').close();
byId('new-label').oninput=()=>{
  if(!byId('new-id').dataset.custom) byId('new-id').value=byId('new-label').value.toLowerCase().replace(/[^a-z0-9]+/g,'_').replace(/^_+|_+$/g,'');
};
byId('new-id').oninput=()=>{byId('new-id').dataset.custom='1';};
byId('part-dialog').onclose=()=>{delete byId('new-id').dataset.custom;};
byId('part-form').onsubmit=async(event)=>{
  event.preventDefault();
  const part_type=byId('new-id').value;
  const ok=await command('register_part',{part_type,label:byId('new-label').value,base_profile:byId('new-profile').value,color:byId('new-color').value,
    length_mm:byId('new-length').valueAsNumber,width_mm:byId('new-width').valueAsNumber,height_mm:byId('new-height').valueAsNumber,mass_g:byId('new-mass').valueAsNumber
  },'Part saved. It is available in the operator queue.');
  if(ok){byId('part-dialog').close();byId('part').value=part_type;}
};
function row(job, status, actions) {
  const li=el('li',status==='completed'?'done':job.id===state.current_id?'now':'');
  li.append(el('i','d'));
  const t=el('div','t'); t.append(el('div','n',label(job.part)),el('div','r',
    'Source '+(job.source_slot+1)+' → fixture '+(job.target_slot+1)+' · Seed '+job.seed+(job.fault?' · '+label(job.fault):'')));
  li.append(t,el('span','pill',label(status)));
  if(actions && job.status==='queued' && !state.estop_latched) {
    const controls=el('div','row-actions');
    if(job.id!==state.current_id && ['idle','complete'].includes(state.status)) {
      const select=el('button','btn','Select'); select.onclick=()=>command('select',{id:job.id}); controls.append(select);
    }
    const remove=el('button','btn','×'); remove.setAttribute('aria-label','Remove '+label(job.part)); remove.onclick=()=>command('remove',{id:job.id}); if(!state.kit_started)controls.append(remove);
    li.append(controls);
  }
  return li;
}
function order() {
  const key=JSON.stringify([state.queue,state.current_id,state.status]);
  if(key===lastOrder) return;
  lastOrder=key;
  for(const [input,field] of [['source','source_slot'],['target','target_slot']]){
    const select=byId(input),used=new Set(state.queue.map(j=>j[field]));
    for(const op of select.options) op.disabled = used.has(Number(op.value));
    if(used.has(Number(select.value))) {
      const next=[...select.options].find(op=>!op.disabled); if(next)select.value=next.value;
    }
  }
  byId('order').replaceChildren(...state.queue.map(j=>row(j,j.status==='running' && state.status==='paused'?'paused':j.status,true)));
  if(!state.queue.length) byId('order').append(el('li','empty','Choose a part below to queue the first move.'));
}
function rack(world,current) {
  const grid = byId('rack');
  const cells=[];
  for(const [title, slot, center] of [['Source',current?.source_slot,world.source_xyz],['Fixture',current?.target_slot,world.target_xyz]]) {
    cells.push(el('div','rl',title));
    for(let i=0;i<3;i++) {
      const selected=slot===i;
      const activeHere=selected && center && world.part_xyz && Math.hypot(...center.map((v,k)=>v-world.part_xyz[k])) < .051;
      const neighbor=state.stock?.find(r=>r.in_slot!==false && r.rack===(title==='Source'?'source':'target') && r.slot===i);
      const occupant=activeHere?current.part:neighbor?.part_type;
      const observed=!!occupant;
      const cell=el('div','cell '+(observed?'full':selected?'pick':'empty'),String(i+1)+(observed?' · '+label(occupant):''));
      cell.title=title+' slot '+(i+1)+(observed?' · part present':selected?' · requested':''); cells.push(cell);
    }
  }
  grid.replaceChildren(...cells);
}
function schematic(world){
  const c=byId('telemetry'),ctx=c.getContext('2d'),w=c.width,h=c.height;
  ctx.fillStyle='#162638';ctx.fillRect(0,0,w,h);
  const items=[['Source',world.source_xyz,'#56b9ef'],['Fixture',world.target_xyz,'#ccb4ff'],['G1',world.base_xyz,'#a7bed3'],['Hand',world.tool_xyz,'#ffb95c'],['Part',world.part_xyz,'#74eaab']].filter(([,p])=>Array.isArray(p)&&p.length===3);
  if(!items.length)return;
  const xs=items.map(([,p])=>p[1]),ys=items.map(([,p])=>p[0]);
  const sx=Math.min(...xs)-.2, sy=Math.min(...ys)-.13, dx=Math.max(...xs)+.23-sx,dy=Math.max(...ys)+.13-sy;
  const scale=Math.min((w-72)/dx,(h-116)/dy);
  ctx.strokeStyle='#375069';ctx.lineWidth=1;
  for(let i=40;i<w;i+=40){ctx.beginPath();ctx.moveTo(i,45);ctx.lineTo(i,h-48);ctx.stroke();}
  for(let i=55;i<h-48;i+=40){ctx.beginPath();ctx.moveTo(25,i);ctx.lineTo(w-25,i);ctx.stroke();}
  items.forEach(([name,p,color],i)=>{
    const x=36+(p[1]-sx)*scale,y=h-57-(p[0]-sy)*scale;
    ctx.strokeStyle=color;ctx.fillStyle=color;ctx.lineWidth=3;
    if(i<2)ctx.strokeRect(x-15,y-15,30,30);
    else{ctx.beginPath();ctx.arc(x,y,name==='Part'?6:9,0,Math.PI*2);ctx.fill();}
    ctx.font='15px sans-serif';ctx.fillText('● '+name,20+i*120,h-17);
  });
}
function drawCamera(s){
  const has = s.camera_available;
  byId('camera').hidden=!has;
  byId('telemetry').hidden=has;
  byId('view-tag').hidden=has; byId('camera-picker').hidden=!has;
  byId('factory-camera').hidden=s.workcell==='bench';
  byId('camera-select').value=s.camera;
  if(has && lastFrame!==s.frame_id) {
    byId('camera').src='/api/frame.jpg?v='+s.frame_id; lastFrame=s.frame_id;
  } else if(!has) schematic(s.simulation);
  byId('camera-note').textContent=has?'Camera on the simulated workcell.':'Top view from simulated positions. The 3D camera is unavailable.';
  if(s.transport==='walking' && has){
    const gait=s.simulation.walking_coupling;
    const contacts=gait?.ground_contacts;
    byId('camera-note').textContent=gait?.stage==='walking'?'The walking model drives the loaded base across the aisle. Foot strikes: '+contacts[0]+' left, '+contacts[1]+' right.':'Walking-assisted carry uses measured legged motion in the aisle and a supported base for docking.';
  }
  const hold=!s.current_id||['paused','stopped','estop'].includes(s.status);
  byId('paused').hidden=!hold; byId('paused-title').textContent=s.current_id?label(s.status):'Queue empty';
}
function metric(value, name){const n=el('div','metric'); n.append(el('b','',value),el('span','',name));return n;}
const pct=(n,d)=>d?(100*n/d).toFixed(n>0 && n<d?1:0)+'%':'—';
let benchmarkLoading=false, benchmarkMode='';
async function bench(s){
  const panel=byId('benchmark-summary');
  if(!s.benchmark_available){panel.hidden=true;benchmarkMode='';return;}
  const revision=s.workcell+'/'+s.transport+'/'+s.benchmark_revision;
  if(benchmarkLoading || benchmarkMode===revision)return;
  benchmarkLoading=true;
  try {
    const response=await fetch('/api/benchmark',{cache:'no-store'});
    if(!response.ok)return;
    const report=await response.json();
    if(report.workcell!==s.workcell || (report.locomotion==='coupled')!==(s.transport==='walking') || state.workcell!==s.workcell || state.transport!==s.transport)return;
    const k=report.summary||{},items=[];
    for(const [key,title] of [['nominal_transfer','Clean transfers'],['nominal_aperture_crossings','Cleared both rack openings'],['nominal_requests_for_help','Operator handoffs']]){
      const v=k[key];if(v && Number.isInteger(v.n) && v.n>0)items.push(title+': '+v.passed+'/'+v.n);
    }
    const t=k.successful_nominal_cycle_s?.p50;
    if(typeof t==='number')items.push('Median cycle: '+t.toFixed(1)+' s');
    byId('bench-values').textContent=items.join(' · ');
    panel.hidden=!items.length;benchmarkMode=revision;
  } catch{panel.hidden=true;} finally{benchmarkLoading=false;}
}
function metrics(k){
  const key=JSON.stringify(k);if(key===lastMetrics)return;lastMetrics=key;
  byId('attempt-count').textContent=k.attempts+' evaluated';
  byId('metrics').replaceChildren(
    metric(pct(k.successes,k.attempts),'Robot-reported placements · '+k.successes+'/'+k.attempts),
    metric(pct(k.dropped_parts,k.drop_denominator),'Parts dropped · '+k.dropped_parts+'/'+k.drop_denominator),
    metric(pct(k.interventions,k.attempts),'Trials needing help · '+k.interventions+'/'+k.attempts),
    metric(k.median_cycle_s==null?'—':k.median_cycle_s.toFixed(1)+' s','Median completed cycle'),
    metric(k.grasp_teaching.human_video+' human video · '+k.grasp_teaching.teleoperation+' teleop','Grasp teaching · selected profile'),
    metric(k.policy_device,k.gait_policy?'Local code policy and pretrained Unitree gait':'Local code policy')
  );
}
function eventList(events,empty){
  if(!events.length)return [el('li','empty',empty)];
  return events.map(e=>{const li=el('li');const when=el('time','',dayTime.format(new Date(e.time)));when.dateTime=e.time;
    li.append(when,el('i','k '+e.kind),el('span','',e.message));return li;});
}
function journals(){
  if(!state)return;
  const key=[state.events[0]?.id||0,byId('day').value,state.history[0]?.id,state.history[0]?.status].join('/');
  if(key===lastEvents)return;lastEvents=key;
  const date=byId('day').value;
  byId('recent').replaceChildren(...eventList(state.events.slice(0,8),'No events yet.'));
  const matching=state.events.filter(e=>dayText(new Date(e.time))===date);
  byId('day-log').replaceChildren(...eventList(matching,'No recorded events for this date.'));
  const runs=state.history.filter(r=>dayText(new Date(r.started))===date);
  byId('day-stats').textContent=runs.length+' logged trials · '+runs.filter(r=>r.status==='completed').length+' placed';
  const rows=runs.map(r=>row(r.job,r.status,false));
  byId('history').replaceChildren(...(rows.length?rows:[el('li','empty','No trials for this date.')]));
}
byId('day').oninput=journals;
function draw(s){
  state=s; connected=true;
  const choices=byId('part');
  if(choices.options.length!==s.catalog.parts.length){
    const previous=choices.value;
    choices.replaceChildren(...s.catalog.parts.map(v=>new Option(label(v),v)));
    if(previous && s.catalog.parts.includes(previous))choices.value=previous;
    byId('catalog').replaceChildren(...s.catalog.parts.map(v=>el('li','',label(v))));
  }
  if(byId('fault').options.length===1)s.catalog.faults.forEach(v=>byId('fault').add(new Option(label(v),v)));
  const current=s.queue.find(j=>j.id===s.current_id);
  const industrial = s.workcell!=='bench';
  byId('workcell').value=s.workcell;
  byId('transport').value=s.transport;
  byId('camera-select').querySelector('[value=rack_view]').textContent=industrial?'Source cart':'Source rack';
  byId('workcell-title').textContent=industrial?'G1 factory kitting cell':'G1 test bench';
  byId('rack-title').textContent=s.workcell==='open_tote'?'Top-loading tote and assembly fixture':industrial?'Source cart and assembly fixture':'Source rack and assembly fixture';
  byId('chip-robot').lastElementChild.textContent='Simulator online';
  byId('b-state').textContent=label(s.status).toUpperCase();
  byId('banner').className='banner s-'+({complete:'done',failed:'attention',stopped:'paused'}[s.status]||s.status);
  const heading=current?label(current.part)+' · Source '+(current.source_slot+1)+' → fixture '+(current.target_slot+1):'No move queued';
  const phase=s.next_move_queued?'Next move will start shortly':s.status==='idle'?'Ready to start':label(s.phase);
  byId('b-text').textContent=current?heading+' · '+phase:heading;
  byId('b-count').textContent=(s.simulation.cycle_time_s || 0).toFixed(1)+' s';
  const placed=s.queue.filter(j=>j.status==='completed').length;
  byId('b-eta').textContent=s.queue.length?placed+' of '+s.queue.length+' parts placed':'Current trial';
  byId('b-fill').style.width=(s.queue.length?100*s.queue.filter(j=>j.status==='completed').length/s.queue.length:0)+'%';
  byId('speed').textContent=s.speed+'× target';
  byId('grip').value=s.grasp_profile;
  byId('attention').hidden=!['attention','failed'].includes(s.status);
  const reason=s.simulation.events?.findLast(e=>e.type==='operator_requested')?.reason;
  byId('a-title').textContent=s.order_error || (reason?label(reason):'The simulator could not finish this move.');
  byId('chip-robot').firstElementChild.className='dot ok';
  byId('provenance').hidden=!s.recipe_source;
  if(s.recipe_source) {
    const source=s.recipe_source;
    byId('provenance').textContent='Recipe input: '+source.episodes+' '+(source.kind==='synthetic_fixture'?'synthetic demonstration clips':source.kind.replaceAll('_',' ')+' episodes')+'.';
  }
  byId('benchmark').hidden=!s.benchmark_available;
  byId('walk-replay').hidden=!s.walking_replay_available;
  byId('example').hidden=!s.sample_available;
  byId('reset').textContent=s.queue.length && s.queue.every(j=>j.status==='completed')?'Restart kit':'Reset trial';
  showButtons();order();rack(s.simulation,current);drawCamera(s);metrics(s.kpis);bench(s);journals();
}
async function poll() {
  const version=commandVersion;
  try {
    const response=await fetch('/api/state',{cache:'no-store'});
    if(!response.ok)throw Error('Connection lost');
    const value=await response.json();
    if(!pending && version===commandVersion)draw(value);
  } catch {
    connected=false;showButtons();
    byId('chip-robot').firstElementChild.className='dot bad';
    byId('chip-robot').lastElementChild.textContent='Simulator offline';
    byId('b-state').textContent='DISCONNECTED';
    byId('b-text').textContent='Waiting for the local simulator to reconnect.';
  } finally {setTimeout(poll,275);}
}
poll();
