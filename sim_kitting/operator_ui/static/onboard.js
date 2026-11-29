'use strict';
const $=id=>document.getElementById(id);
const dropDefinition='A drop counts when a part touches the floor or falls at least 30 mm unsupported. A slip back onto a shelf can still require help.';
const cameras={wide:'Both racks · overview',grip:'Right hand · close-up',source:'Source rack',destination:'Destination rack',robot:'Follow the G1',head:'G1 head · replay',eye:'Docking view · replay'};
const comparisonCameras = {'policy-head':'Head camera · policy input',grip:'Right hand',wide:'Both racks',source:'Source rack',destination:'Destination rack',robot:'Follow the G1',head:'Head camera · replay',eye:'Docking view'};
const families={lh_upper_b_pillar:'B-pillar trim',upper_hatch_finisher:'Upper hatch finisher',back_door_finisher:'Back-door finisher'};
let data={runs:[],profiles:{},station:{}}, selected=null, loading=false, submitting=false;
const params=new URLSearchParams(location.search);
let preferred=params.get('trial'),openComparison=params.get('compare')==='1',study=null;
let repeatRecipe=null;
let initialSeek=params.has('time')?Number(params.get('time')):null;
if(['group','top'].includes(params.get('scope')))$('scope').value=params.get('scope');
let mediaVersion=0, resumeTime=0, resumePlaying=false, followStation=!preferred, statusLoading=false;
let liveAngle='live',observerKey='',observerSeq=-1,observerBusy=false,observerUrl='',lastObserverFrame=0,observerAbort=null;
const stationLive=()=>Boolean(data.station?.slug&&['queued','running','rendering'].includes(data.station.status));
const stationRecording=()=>data.station?.status==='rendering'&&data.runs.some(r=>r.slug===data.station.slug&&r.policy_head);
const liveVisible=()=>followStation&&stationLive()&&!stationRecording();
const human=(s)=>String(s??'').replace(/[_-]+/g,' ');
const stageNames={localize:'Finding the rack',walk_to_source:'Approaching the source rack',reach_pre:'Lining up the hand',
 enter:'Reaching into the pocket',reach:'Moving to the grip',close:'Closing the right hand',lift:'Lifting the part',
 extract:'Pulling the part out',inspect_load:'Checking the grasp',carry:'Carrying the part',orient_payload:'Turning the part',
 preinsert:'Lining up with the destination',insert:'Sliding the part into the pocket',lower:'Lowering the part',
 open:'Opening the right hand',withdraw:'Pulling the hand clear',verify_placement:'Checking the placement',
 hold_for_localization:'Looking for a rack marker',return_to_aisle:'Returning to the aisle',finished:'Motion complete'};
const stage=s=>stageNames[s]||human(s);
const num=(v)=>typeof v==='number'&&Number.isFinite(v);
const number=(v,places=1)=>num(v)?v.toFixed(places).replace(/\.0+$/,''):'—';
const percent=(v,n)=>num(v)&&n>0?v+' / '+n+' ('+Math.round(100*v/n)+'%)':'No attempts';
const sum=(arr,field)=>arr.length&&arr.every(r=>num(r[field]))?arr.reduce((a,r)=>a+r[field],0):null;
const median=(vals)=>{if(!vals.length)return null;const sorted=[...vals].sort((a,b)=>a-b),i=Math.floor(sorted.length/2);return sorted.length%2?sorted[i]:(sorted[i-1]+sorted[i])/2;};
const cell=(v,prefix)=>num(v)?prefix+String(v).padStart(2,'0'):'—';
function node(tag,txt){const el=document.createElement(tag);el.textContent=txt;return el;}
function option(value,label){return new Option(label,value);}
function setOptions(el,options,current){const wanted=JSON.stringify(options);if(el.dataset.options!==wanted){el.replaceChildren(...options.map(([k,v])=>option(k,v)));el.dataset.options=wanted;}if(options.some(([k])=>k===current))el.value=current;}
function cohort(r){return r.cohort||'Unspecified cohort';}
function sameStudy(a,b){return a.kind===b.kind&&cohort(a)===cohort(b)&&a.revision===b.revision;}
function comparisonDesign(run){
 const name=cohort(run),headModes=['head-rgb','head-rgbd'];
 // These two batches share the same flat-label cell experiment and controller.
 if(run.kind==='lane'&&['flat-serial-g','flat-turn-g'].includes(name)){
  return {cohorts:['flat-serial-g','flat-turn-g'],profiles:headModes,title:'Flat-label cell trials (flat-serial-g + flat-turn-g)'};
 }
 if(['receiver-l','flat-orders-g','common-cart-u'].includes(name))return {cohorts:[name],profiles:headModes,title:name==='common-cart-u'?'Full rack · three part families':name};
 const three=['baseline-a','rack-b','exposure-c','inspection-d','insertion-e'];
 return {cohorts:[name],profiles:three.includes(name)?Object.keys(data.profiles):null,title:name};
}
function poseOffset(p){
 if(!p?.offset_xy_m||!num(p.yaw_deg))return null;
 return p.offset_xy_m.map(v=>number(v*1000,1)).join(' / ')+' mm · '+number(p.yaw_deg,1)+'° yaw';
}
function matching(r){return data.runs.filter(v=>v.profile===r.profile&&sameStudy(v,r));}
function topRow(runs){
 const filtered=[];
 for(const run of runs){
  const orders=run.by_order.filter(o=>Number.isInteger(o.destination)&&o.destination>=1&&o.destination<=5);
  if(!orders.length)continue;
  filtered.push({...run,fullOrders:run.by_order,by_order:orders,requested:orders.length,attempted:orders.filter(o=>o.attempted).length,
   accepted:orders.filter(o=>o.accepted).length,drops:orders.filter(o=>o.drop).length,
   operator_interventions:orders.filter(o=>o.operator_intervention).length});
 }
 return filtered;
}
function scopeRuns(run){
 const scope=$('scope').value;
 if(scope==='run')return [run];
 const runs=matching(run);
 return scope==='top'?topRow(runs):runs;
}
function mode(r){return r.kind==='shipment'?'Full rack':cell(r.by_order?.[0]?.source,'S');}
function placedUnaided(order){return order.accepted===true&&order.operator_intervention===false;}
function groups(runs){
 const orders=runs.flatMap(r=>r.by_order||[]),attempts=sum(runs,'attempted'),accepted=sum(runs,'accepted');
 const autonomous=orders.filter(placedUnaided);
 const durations=autonomous.filter(o=>num(o.cycle_seconds)).map(o=>o.cycle_seconds);
 const shipments=runs.filter(r=>r.kind==='shipment');
 const complete=shipments.filter(r=>r.requested===15&&r.by_order.length===15&&r.by_order.every(placedUnaided)).length;
 const sim=sum(runs,'sim_seconds'),wall=sum(runs,'wall_seconds');
 const training=name=>sum(runs.map(r=>r.training_episodes||{}),name);
 const devices=[...new Set(runs.map(r=>r.hardware?.inference_device||'Unmeasured'))].join(', ');
 const physics=[...new Set(runs.map(r=>r.hardware?.physics_device||'Unmeasured'))].join(', ');
 return {attempts,accepted,unaided:autonomous.length,shipments:shipments.length,complete,planned:sum(runs,'requested'),drops:sum(runs,'drops'), interventions:sum(runs,'operator_interventions'),duration:median(durations),sim,wall,training,devices,physics};
}
function displayMeasurements(){
 const group=selected?scopeRuns(selected):[];
 $('measures').replaceChildren();$('more-measures').replaceChildren();$('open-orders').disabled=!group.length;$('compare').disabled=!group.length;
 $('raw').hidden=!selected;$('scope').disabled=!selected;
 $('repeat-setup').hidden=!selected?.repeat_recipe;
 $('archive-selected').hidden=!selected;
 if(selected)$('archive-selected').href='/history?run='+encodeURIComponent(selected.slug);
 const raised=selected&&['inspection-d','inspection-pilot','receiver-l'].includes(cohort(selected));
 $('fixture-note').textContent=selected?(selected.fixture_note||'Fixture details were not recorded for this run.')+
  (raised?' This workcell uses a grasp feature and raised colored markers.':'')+
  (selected.repeat_recipe==='hatch-aj'?' The upper D03 shelf has shorter guides and a thumb opening 72 mm wide by 71 mm deep.':''):'';
 if(!selected){$('outcome').textContent='Waiting for scored trials';$('sensing').textContent='';$('denominator').textContent='';return;}
 const top=$('scope').value==='top';
 if(!group.length){
  $('outcome').textContent='No top-rack orders in this test setup';
  $('sensing').textContent=data.profiles[selected.profile];
  $('denominator').textContent='Select another experiment or a different results view.';return;
 }
 const s=groups(group);const scope=$('scope').value!=='run';
 $('outcome').textContent=s.unaided+' of '+s.planned+(top?' top-rack':'')+(s.planned===1?' part':' parts')+' placed without help';
 const robotInputs=selected.sensors?.proprioception?.length?' + joint encoders and IMU':'';
 $('sensing').textContent=data.profiles[selected.profile]+robotInputs+' · '+(scope?group.length+' runs':'seed '+selected.seed)+' · '+(selected.kind==='shipment'?'continuous order':'independent start');
 const inputs=[s.training('human_video'),s.training('teleoperation'),s.training('simulation')];
 const rows=[['Physically seated',s.accepted+' of '+s.planned+' requested'],['Parts dropped',percent(s.drops,s.attempts)],['Operator needed',percent(s.interventions,s.attempts)],
 ['Cycle time',s.duration===null?'No unaided placements':number(s.duration,2)+' s median · unaided'],
 ['Training episodes',inputs.every(num)?inputs[0]+' video · '+inputs[1]+' teleop · '+inputs[2]+' sim':'Unmeasured'],
 ['Policy inference',s.devices],['Physics GPU',s.physics],[top?'Run speed (whole runs)':'Run speed',num(s.wall)&&s.wall>0?number(s.sim/s.wall,2)+'× real time · '+number(s.sim)+' s sim / '+number(s.wall)+' s wall':'Unmeasured']];
 const inference=group.length===1&&selected.hardware?.policy_update_ms;
 if(inference&&num(inference.p95))rows.splice(rows.length-1,0,['Policy update',number(inference.median,1)+' ms median · '+number(inference.p95,1)+' ms p95']);
 for(const [k,v] of rows){
  const title=node('dt',k),value=node('dd',v);
  if(k==='Parts dropped')title.title=value.title=dropDefinition;
  if(['Physics GPU','Policy update','Run speed','Run speed (whole runs)'].includes(k)){
   $('more-measures').append(title.cloneNode(true),value.cloneNode(true));title.className=value.className='extra-measure';
  }
  $('measures').append(title,value);
 }
 $('denominator').textContent=(!top&&s.shipments?s.complete+' of '+s.shipments+' full shipments completed without help. ':'')+s.attempts+' attempted · '+(s.planned-s.attempts)+' unattempted.';
 $('denominator').textContent+=' '+(group.every(r=>r.provenance?.audit_passed)?'Policy input audit verified.':'Policy input audit pending.');
 $('raw').href='/api/whole-body/onboard/'+selected.slug+'/score';
}
const trialDateFormat=new Intl.DateTimeFormat('en-US',{month:'short',day:'numeric',year:'numeric',timeZoneName:'short',hour:'numeric',minute:'2-digit',second:'2-digit',timeZone:'America/New_York'});
const trialClockFormat=new Intl.DateTimeFormat('en-US',{timeZone:'America/New_York',hour:'numeric',minute:'2-digit',second:'2-digit'});
const trialDayFormat=new Intl.DateTimeFormat('en-CA',{year:'numeric',month:'2-digit',day:'2-digit',timeZone:'America/New_York'});
let desiredCamera=params.get('camera')||'wide',wantedFinder=params.get('recordings')==='1',resultLimit=30,library=[],shareTimer;
function cameraChoices(run){
 const views=run?.recording?Object.entries(cameras):[];
 if(run?.policy_head)views.push(['policy-head','G1 head · controller camera']);
 if(run?.policy_wrist)views.push(['policy-wrist','Right wrist · controller camera']);
 return views;
}
function trialOutcome(run){
 if(run.requested>0&&run.completed_without_help===run.requested)return {key:'placed',label:'Placed without help'};
 if(run.operator_interventions>0)return {key:'help',label:'Needed help'};
 return {key:'incomplete',label:'Incomplete'};
}
function routeTitle(run){
 const first=run.by_order?.[0];
 if(run.kind==='shipment')return run.requested+'-part rack order';
 return first?cell(first.source,'S')+' → '+cell(first.destination,'D')+' · '+(families[first.family]||human(first.family)||'Single transfer'):'Single transfer';
}
function stamp(run){
 const value=run.started||run.modified;
 if(!num(value))return '';
 return (run.started?'Started ':'Scored ')+trialDateFormat.format(new Date(value*1000));
}
function buildLibrary(){
 library=data.runs.map(run=>{
  const views=cameraChoices(run),outcome=trialOutcome(run),date=stamp(run);
  const title=routeTitle(run),time=run.started||run.modified;
  const day=num(time)?trialDayFormat.formatToParts(new Date(time*1000)):[],tokens=Object.fromEntries(day.map(p=>[p.type,p.value]));
  const iso=day.length?[tokens.year,tokens.month,tokens.day].join('-'):'';
  const words=[title,iso,date,run.slug,run.seed,run.cohort,data.profiles[run.profile],outcome.label,
    ...(run.by_order||[]).map(o=>[cell(o.source,'S'),cell(o.destination,'D'),families[o.family]].join(' '))].join(' ').toLowerCase();
  const clock=num(time)?trialClockFormat.format(new Date(time*1000)):'';
  return {run,views,outcome,title,date,iso,words,time,clock};
 }).filter(row=>row.views.length).sort((a,b)=>b.time-a.time||a.run.slug.localeCompare(b.run.slug));
 if($('finder').open)listRecordings();
}
function listRecordings(){
 const search=$('find-query').value.trim().toLowerCase().split(/\s+/).filter(Boolean);
 const camera=$('find-camera').value,result=$('find-outcome').value,date=$('find-date').value;
 const rows=library.filter(row=>(!result||row.outcome.key===result)&&(!date||row.iso===date)&&
  (!camera||row.views.some(([k])=>k===camera))&&search.every(word=>row.words.includes(word)));
 $('find-total').textContent=rows.length+' recorded '+(rows.length===1?'trial':'trials')+' · Newest first';
 const list=$('find-rows'),scroll=list.parentElement,offset=scroll.scrollTop;
 const focused=list.contains(document.activeElement)?document.activeElement.dataset.slug:null;
 const entries=rows.slice(0,resultLimit).map(row=>{
  const li=document.createElement('li'),button=node('button','');button.type='button';button.className='find-row';button.dataset.slug=row.run.slug;
  if(row.run.slug===selected?.slug)button.setAttribute('aria-current','true');
  const body=node('span','');
  const kind=row.run.slug.startsWith('station-')?'Team order':'Experiment';
  const summary=node('strong',''),time=node('time',row.clock);time.className='find-clock';
  summary.append(time,document.createTextNode(row.title));
  const day=row.date.replace(row.clock,'').replace(/,\s*(?=(EST|EDT))/,' ').trim();
  body.append(summary,node('small',day+' · '+kind+' · '+data.profiles[row.run.profile]+' · '+row.views.length+' '+(row.views.length===1?'view':'views')));
  button.title=row.run.slug;button.setAttribute('aria-label',[row.title,row.date,row.outcome.label,row.run.slug].join(', '));
  const detail=row.run.requested>1?' · '+row.run.completed_without_help+'/'+row.run.requested+' placed unaided':'';
  const outcome=node('span',row.outcome.label+detail);outcome.className='find-result'+(row.outcome.key==='placed'?' good':'');
  button.append(body,outcome);button.onclick=()=>chooseTrial(row.run.slug,camera||null);li.append(button);return li;
 });
 list.replaceChildren(...entries);
 if(focused)Array.from(list.querySelectorAll('button')).find(b=>b.dataset.slug===focused)?.focus({preventScroll:true});
 scroll.scrollTop=offset;
 $('find-more').hidden=rows.length<=resultLimit;$('find-empty').hidden=Boolean(rows.length);
 $('find-empty').textContent=library.length?'No trials match. Clear a filter or try another part, time or rack slot.':'No recordings are available yet.';
}
function openFinder(){
 if(!$('finder').open)$('finder').showModal();
 listRecordings();$('find-query').focus();
}
function chooseTrial(slug,camera=null){
 if(!slug)return;
 if($('finder').open)$('finder').close();
 const same=selected?.slug===slug&&!liveVisible();
 const pos=same?playerTime():0;
 study='all';followStation=false;preferred=slug;initialSeek=null;
 desiredCamera=camera||(same?$('angle').value:'wide');
 if(same)loadVideo(true);
 update();mobilePanel(true);if(selected?.slug===slug)writeViewAddress(pos);
}
function viewAddress(position){
 const url=new URL(location.href);url.searchParams.delete('recordings');
 url.searchParams.set('trial',selected.slug);url.searchParams.set('camera',$('angle').value);
 url.searchParams.set('time',String(Math.max(0,Number(position.toFixed(2)))));return url;
}
function writeViewAddress(position){if(selected&&$('angle').value&&!liveVisible())history.replaceState(null,'',viewAddress(position));}
function playerTime(){const v=$('movie');return v.readyState>=1&&!v.seeking?v.currentTime:(v.currentTime||resumeTime||0);}
async function copyCurrentView(){
 if(!selected||!$('angle').value)return;
 const url=viewAddress(playerTime()).href;history.replaceState(null,'',url);
 let copied=false;
 try{await navigator.clipboard.writeText(url);copied=true;}catch{}
 if(!copied){
  const input=$('share-address');input.value=url;$('manual-share').showModal();input.focus();input.select();
  try{copied=document.execCommand('copy');}catch{}
  if(copied)$('manual-share').close();
 }
 if(copied){clearTimeout(shareTimer);$('copy-view').textContent='Link copied';shareTimer=setTimeout(()=>$('copy-view').textContent='Copy view link',1800);}
}
$('find-camera').add(option('','Any camera'));
for(const [key,label] of cameraChoices({recording:true,policy_head:true,policy_wrist:true}))$('find-camera').add(option(key,label));
$('find-recording').onclick=openFinder;$('close-finder').onclick=()=>$('finder').close();
for(const id of ['find-query','find-camera','find-date','find-outcome']){
 $(id).addEventListener(id==='find-query'?'input':'change',()=>{resultLimit=30;$('find-rows').parentElement.scrollTop=0;listRecordings();});
}
$('clear-finder').onclick=()=>{for(const id of ['find-query','find-camera','find-date','find-outcome'])$(id).value='';resultLimit=30;listRecordings();$('find-query').focus();};
$('find-more').onclick=()=>{resultLimit+=30;listRecordings();};
$('go-live').onclick=()=>{followStation=true;selected=null;preferred=null;desiredCamera='wide';const url=new URL(location.href);['trial','camera','time','recordings'].forEach(k=>url.searchParams.delete(k));history.replaceState(null,'',url);update();mobilePanel(true);};
$('movie').addEventListener('seeked',()=>{
 const v=$('movie');if(selected&&v.paused&&v.getAttribute('src')===v.dataset.url&&new URL(location.href).searchParams.get('trial')===selected.slug)writeViewAddress(v.currentTime);
});
$('close-manual').onclick=()=>$('manual-share').close();
$('copy-view').onclick=copyCurrentView;
function loadVideo(preserve=false){
 const run=selected,angle=$('angle'),v=$('movie'),keys=cameraChoices(run),available=keys.length>0;
 const target=keys.some(([key])=>key===desiredCamera)?desiredCamera:keys[0]?.[0]||'';
 setOptions(angle,keys,target);angle.disabled=!available;$('copy-view').disabled=!available;
 const url=available?'/api/whole-body/video/'+encodeURIComponent('onboard-'+run.slug)+'/'+target:'';
 if(url===(v.dataset.url||''))return;
 const requested=available&&num(initialSeek)&&initialSeek>=0&&(!params.has('trial')||params.get('trial')===run.slug);
 const pos=preserve?(v.readyState?v.currentTime:resumeTime):requested?initialSeek:0;
 if(requested)initialSeek=null;
 const playing=preserve?(v.readyState?!v.paused:resumePlaying):false;
 resumeTime=pos;resumePlaying=playing;
 v.pause();v.dataset.url=url;
 const version=++mediaVersion;
 if(!url){v.removeAttribute('src');v.load();return;}
 v.onloadedmetadata=()=>{if(mediaVersion!==version)return;const target=Math.min(Math.max(0,pos),Math.max(0,v.duration-.04));v.currentTime=target;
  if(new URL(location.href).searchParams.get('trial')===run.slug)writeViewAddress(target);
  if(playing)v.play().catch(()=>{});};
 v.src=url;v.load();
}
function update(){
 const rows=data.runs;
 const live=liveVisible();$('go-live').hidden=!stationLive()||live||stationRecording();
 const specific=preferred&&rows.find(r=>r.slug===preferred);
 if(specific&&study!==null&&study!=='all')study=cohort(specific);
 const studies=[...new Set(rows.map(cohort))];
 setOptions($('study-choice'),[['all','All experiments'],...studies.map(s=>[s,human(s)])],study||'all');
 const filtered=!study||study==='all'?rows:rows.filter(r=>cohort(r)===study);
 const initial=filtered.find(r=>r.kind==='shipment'&&(r.recording||r.policy_head))||filtered.find(r=>r.recording||r.policy_head)||filtered[0];
 const chosen=followStation&&stationRecording()?data.station.slug:preferred||selected?.slug||initial?.slug;
 const missing=Boolean(preferred&&!followStation&&rows.length&&!rows.some(r=>r.slug===preferred));
 selected=missing?null:filtered.find(r=>r.slug===chosen)||initial||null;
 if(selected?.slug===preferred)preferred=null;
 const choices=filtered.map(r=>[r.slug,(study&&study!=='all'?'':cohort(r)+' · ')+data.profiles[r.profile]+' · '+mode(r)+' · seed '+r.seed+' · '+r.by_order.filter(placedUnaided).length+'/'+r.requested+' unaided']);
 if(stationLive()&&!stationRecording())choices.unshift(['live','Current order · '+data.profiles[data.station.profile]+' · seed '+data.station.seed]);
 setOptions($('run-choice'),choices.length?choices:[['','No scored runs']],live?'live':selected?.slug||'');
 $('run-choice').disabled=choices.length===0;
 if(live){
  $('movie').pause();$('movie').hidden=true;
  const options=[['live','G1 head · controller input']];
  if(data.station.observer&&data.station.status!=='rendering'){
   for(const name of ['wide','robot','grip','source','destination','eye'])options.push(['live-'+name,cameras[name]]);
  }
  if(!options.some(([key])=>key===liveAngle))liveAngle='live';
  setOptions($('angle'),options,liveAngle);$('angle').disabled=options.length===1;
  $('copy-view').disabled=true;$('record-title').textContent='Current order';$('record-stamp').textContent='Live on the 5090';
  selected=null;displayMeasurements();$('outcome').textContent='Scoring after the order';showStation();return;
 }
 if(observerAbort)observerAbort.abort();
 $('live-head').hidden=true;
 const visible=cameraChoices(selected).length>0;
 $('record-title').textContent=selected?routeTitle(selected):missing?'Trial unavailable':'Trial recording';
 $('record-stamp').textContent=selected?[stamp(selected),trialOutcome(selected).label].filter(Boolean).join(' · '):'';

 $('movie').hidden=!visible;$('no-film').hidden=visible;
 $('no-film').firstElementChild.textContent=selected?'Recording pending':'Waiting for a scored run';
 $('no-film').lastElementChild.textContent=selected?'The measurements are available. All seven views will open here when the export finishes.':'Seven camera views appear when a run is recorded.';
 $('play-title').textContent=selected?(selected.kind==='shipment'?'15-part shipment':'Single transfer'):'Run recording';
 $('play-detail').textContent=selected?(data.profiles[selected.profile]+' · seed '+selected.seed+(visible?' · '+number(selected.recording_seconds??selected.sim_seconds)+' s at 1×':'')+(selected.policy_head&&!selected.recording?' · Seven replay angles pending':'')):'No trial selected.';
 loadVideo();displayMeasurements();showStation();
 if(missing){$('no-film').firstElementChild.textContent='This trial could not be found';$('no-film').lastElementChild.textContent='Choose Find a recording to search saved trials.';}
 if(openComparison&&selected){openComparison=false;compare();}
}
const busyStates=['queued','running','rendering'];
function changeLiveImage(key){
 if(key===observerKey)return;
 if(observerAbort)observerAbort.abort();
 observerKey=key;observerSeq=-1;lastObserverFrame=0;
 const img=$('live-head');img.hidden=true;img.removeAttribute('src');
 delete img.dataset.pending;delete img.dataset.stamp;delete img.dataset.simTime;delete img.dataset.framePhase;delete img.dataset.sequence;
 if(observerUrl)URL.revokeObjectURL(observerUrl);observerUrl='';
}
async function readObserver(){
 if(observerBusy||document.hidden||!liveVisible()||liveAngle==='live')return;
 const key=data.station.slug+'/'+liveAngle;
 changeLiveImage(key);observerBusy=true;
 const abort=new AbortController();observerAbort=abort;
 const decoder=new TextDecoder('ascii');
 try{
  const reply=await fetch('/api/whole-body/onboard/'+data.station.slug+'/observer/'+liveAngle.slice(5)+'/stream',{signal:abort.signal});
  if(!reply.ok||!reply.body)return;
  const reader=reply.body.getReader();
  let buffer=new Uint8Array(0);
  while(!abort.signal.aborted&&liveVisible()&&data.station.slug+'/'+liveAngle===key){
   const {value,done}=await reader.read();if(done)break;
   const joined=new Uint8Array(buffer.length+value.length);joined.set(buffer);joined.set(value,buffer.length);buffer=joined;
   let newest=null;
   while(buffer.length){
    const head=decoder.decode(buffer.subarray(0,Math.min(buffer.length,650)));
    const end=head.indexOf('\r\n\r\n');if(end<0)break;
    const metadata=Object.fromEntries(head.slice(0,end).split('\r\n').slice(1).map(line=>{
     const k=line.indexOf(':');return [line.slice(0,k).toLowerCase(),line.slice(k+1).trim()];
    }));
    const size=Number(metadata['content-length']);if(!Number.isInteger(size)||size<1||size>1000000)throw Error('Invalid frame length');
    if(buffer.length<end+4+size+2)break;
    newest={metadata,blob:new Blob([buffer.subarray(end+4,end+4+size)],{type:'image/jpeg'})};
    buffer=buffer.slice(end+4+size+2);
   }
   if(newest&&liveVisible()&&data.station.slug+'/'+liveAngle===key){
    const {metadata,blob}=newest,img=$('live-head'),fresh=URL.createObjectURL(blob),old=observerUrl;
    observerUrl=fresh;observerSeq=Number(metadata['x-observer-sequence']);lastObserverFrame=performance.now();
    img.dataset.simTime=metadata['x-sim-time'];img.dataset.framePhase=metadata['x-controller-phase'];
    img.dataset.sequence=String(observerSeq);img.dataset.received=String(lastObserverFrame);
    img.dataset.serverAgeMs=metadata['x-server-frame-age-ms'];
    img.src=fresh;if(old)URL.revokeObjectURL(old);
   }
   if(buffer.length>1001500)throw Error('Invalid frame stream');
  }
 }catch{}finally{abort.abort();if(observerAbort===abort)observerAbort=null;observerBusy=false;}
}
async function pollObserver(){await readObserver();setTimeout(pollObserver,liveVisible()&&liveAngle!=='live'?30:120);}
pollObserver();
document.addEventListener('visibilitychange',()=>{if(document.hidden&&observerAbort)observerAbort.abort();});
function showStation(){
 const s=data.station||{},status=s.status,active=busyStates.includes(status);
 const phase=s.progress?.phase,clock=s.progress?.sim_seconds;
 const statusText=active?(status==='rendering'?'Rendering seven views':phase?stage(phase):human(status)):data.can_submit?'5090 ready':'Review station';
 $('station-status').textContent=statusText;
 if(liveVisible()){
  const img=$('live-head'),stamp=s.head_stamp;
  changeLiveImage(s.slug+'/'+liveAngle);
  const observer=liveAngle!=='live';
  $('play-title').textContent=observer?'Live '+cameras[liveAngle.slice(5)].replace(' · spectator','').toLowerCase():status==='rendering'?'Last head camera exposure':'Live G1 head camera';
  const captureTime=observer&&img.dataset.simTime?Number(img.dataset.simTime):clock;
  $('play-detail').textContent=stage((observer&&img.dataset.framePhase)||phase||status)+(num(captureTime)?' · '+number(captureTime,2)+' s':'')+' · '+(observer?'Spectator camera':data.profiles[s.profile]);
  img.alt=observer?'Live spectator view of the simulated workcell':'Latest G1 head image used by the controller';
  if(observer){
   const available=lastObserverFrame>0&&performance.now()-lastObserverFrame<1500;
   img.hidden=!available;$('no-film').hidden=available;
   if(!available){$('no-film').firstElementChild.textContent='Waiting for live camera';$('no-film').lastElementChild.textContent='A fresh frame appears as soon as this camera is ready.';}
  }else{
  if(stamp&&img.dataset.stamp!==s.slug+'-'+stamp&&!img.dataset.pending){
    img.dataset.pending='1';
    img.dataset.stamp=s.slug+'-'+stamp;img.src='/api/whole-body/onboard/'+s.slug+'/live-head.jpg?v='+stamp;
  }
  const seen=Boolean(stamp&&img.complete&&img.naturalWidth);
  img.hidden=!seen;$('no-film').hidden=seen;
  if(!seen){$('no-film').firstElementChild.textContent='Waiting for the head camera';$('no-film').lastElementChild.textContent='The first image appears when the controller receives it.';}
  }
 }
 $('submit').disabled=submitting||!data.can_submit||active;
 if(!submitting&&!$('request-status').dataset.error){
  $('request-status').textContent=active?((s.recipe?s.recipe_label+' · ':'')+data.profiles[s.profile]+' · seed '+s.seed+(num(clock)?' · '+number(clock)+' s':'')+'. '+(status==='rendering'?'The recording will appear under Results.':'Running on the shared workstation.')):
      !data.can_submit?'Use the team’s 5090 station to start an order.':status==='interrupted'?'The last station process ended early. Its saved measurements remain available.':
      status==='finished'?'The last order finished. Open Results to review it.':'The 5090 will run the order and record all seven views.';
 }
 if(!$('debug').hidden)showDebug();
}
function showDebug(){
 const live=liveVisible(),s=data.station,run=selected;
 const rows=[];let title='Controller details';
 if(live){
  title=stage(s.progress?.phase||s.status);
  rows.push(['Controller phase',s.progress?.phase||s.status],['Simulation time',num(s.progress?.sim_seconds)?number(s.progress.sim_seconds,2)+' s':'Starting'],
   ['Route',cell(s.progress?.source,'S')+' → '+cell(s.progress?.destination,'D')],['Policy vision',data.profiles[s.profile]],
   ['Starting pose seed',String(s.seed)]);
  if(liveAngle!=='live'&&$('live-head').dataset.simTime)rows.push(['Spectator frame',number(Number($('live-head').dataset.simTime),2)+' s'],
    ['Frame age at station',number(Number($('live-head').dataset.serverAgeMs))+' ms']);
 }else if(run){
  title=stage(run.stop)||'Scored work order';
  const v=run.sensors||{};
  rows.push(['Controller outcome',run.stop||'Unrecorded'],['Policy vision',data.profiles[run.profile]],
   ['Head and wrist exposures',String(v.camera_captures?.head??'—')+' / '+String(v.camera_captures?.wrist??'—')],
   ['Head tag fixes',String(v.head_tag_fixes??'—')],['SONIC tracker calls',String(v.sonic_tracker_calls??'—')],
   ['Sim / wall time',number(run.sim_seconds,2)+' s / '+number(run.wall_seconds,2)+' s']);
 }
 $('debug-title').textContent=title;$('debug-timeline').disabled=!run||live;
 const key=JSON.stringify(rows);
 if($('debug-rows').dataset.rows!==key){
  $('debug-rows').dataset.rows=key;$('debug-rows').replaceChildren(...rows.flatMap(([k,v])=>[node('dt',k),node('dd',v)]));
 }
}
async function refreshStatus(){
 if(statusLoading||document.hidden)return;statusLoading=true;
 try{
  const response=await fetch('/api/whole-body/onboard/status');if(!response.ok)return;
  const next=await response.json(),last=data.station||{};
  data.station=next;
  if(next.slug!==last.slug||next.status!==last.status){if(followStation&&['rendering','finished'].includes(next.status))preferred=next.slug;update();if(['rendering','finished'].includes(next.status))refresh();}
  else showStation();
 }catch{}finally{statusLoading=false}
}
async function refresh(){
 if(loading)return;loading=true;
 try{const r=await fetch('/api/whole-body/onboard');if(!r.ok)throw Error();data=await r.json();buildLibrary();update();if(wantedFinder){wantedFinder=false;openFinder();}}
 catch{$('station-status').textContent='Connection lost';$('submit').disabled=true;}
 finally{loading=false;}
}
function headings(names){const tr=document.createElement('tr');tr.append(...names.map(n=>node('th',n)));$('columns').replaceChildren(tr);$('rows').replaceChildren();}
function appendCells(fields){const tr=document.createElement('tr');tr.append(...fields.map(v=>node('td',v)));$('rows').append(tr);}
function inspect(){
 if(!selected)return;
 $('timeline-switch').hidden=false;$('timeline-switch').textContent='Run timeline';
 const rows=scopeRuns(selected);
 $('dialog-title').textContent=($('scope').value==='top'?'Top-rack part results':'Part results');
 $('dialog-info').textContent=data.profiles[selected.profile]+' · '+cohort(selected)+' · '+rows.length+' run'+(rows.length===1?'':'s')+'. '+dropDefinition;
 headings(['Seed','Route','Part','Outcome','Elapsed','Robot start (x/y/yaw)','Part start (x/y/yaw)','Stop']);
 for(const r of rows){for(const o of r.by_order){const outcome=!o.attempted?'Unattempted':placedUnaided(o)?'Placed unaided':o.accepted?'Placed · needs confirmation':o.drop?'Dropped':'Needs help';appendCells([r.seed,cell(o.source,'S')+' → '+cell(o.destination,'D'),families[o.family]||human(o.family),outcome,num(o.cycle_seconds)?number(o.cycle_seconds,2)+' s':'—',poseOffset(r.initial_pose?.robot)||'—',poseOffset(o.initial_pose)||'—',human(o.stop)||'—']);}}
 if(!$('inspection').open)$('inspection').showModal();
}
async function timeline(){
 if(!selected)return;
 const run=selected,dialog=$('inspection'),toggle=$('timeline-switch');
 toggle.textContent='Part results';$('dialog-title').textContent='Run timeline';
 $('dialog-info').textContent='Loading recorded events…';headings(['Time','Controller event','Measurement']);
 try{
  const response=await fetch('/api/whole-body/onboard/'+run.slug+'/score');
  if(!response.ok)throw Error();
  const score=await response.json(),vision=score.provenance?.vision||{};
  if(!dialog.open||selected?.slug!==run.slug||toggle.textContent!=='Part results')return;
  const counts=Object.entries(vision.camera_captures||{}).map(([camera,n])=>human(camera)+' '+n).join(', ');
  $('dialog-info').textContent=data.profiles[run.profile]+' · seed '+run.seed+' · Camera exposures: '+(counts||'unrecorded')+'. Head tag fixes: '+(vision.head_tag_fixes??'unrecorded')+'. SONIC tracker calls: '+(vision.sonic_tracker_calls??'unrecorded')+'.';
  const events=[...(vision.events||[])];
  if(num(score.sim_seconds)&&score.stop)events.push({t:score.sim_seconds,event:'Order ended',stop:score.stop});
  for(const event of events){
   const tr=document.createElement('tr'),stamp=node('td','');
   if(num(event.t)){
    const seek=node('button',number(event.t,2)+' s');seek.type='button';seek.className='time-link';
    seek.disabled=!run.recording&&!run.policy_head;
    seek.onclick=()=>{
     dialog.close();mobilePanel(true);
     const v=$('movie');const go=()=>{v.pause();v.currentTime=Math.min(event.t,Math.max(0,v.duration-.001));};
     if(v.readyState)go();else v.addEventListener('loadedmetadata',go,{once:true});
    };
    stamp.append(seek);
   }else stamp.textContent='—';
   const label=event.phase==='finished'?'Motion sequence ended':human(event.event||event.phase);
   const details=Object.entries(event).filter(([k])=>!['t','phase','event'].includes(k))
    .map(([k,v])=>human(k)+' '+(typeof v==='object'?JSON.stringify(v):human(v))).join(' · ');
   tr.append(stamp,node('td',label||'—'),node('td',details||'—'));$('rows').append(tr);
  }
 }catch{$('dialog-info').textContent='The recorded timeline could not be loaded.';}
}
function compare(){
 if(!selected)return;
 $('timeline-switch').hidden=true;
 const design=comparisonDesign(selected);
 const candidates=data.runs.filter(r=>r.kind===selected.kind&&r.revision===selected.revision&&design.cohorts.includes(cohort(r)));
 const top=$('scope').value==='top';
 const same=top?topRow(candidates):candidates;
 const tested=new Set(same.map(r=>r.profile));
 const profiles=design.profiles||Object.keys(data.profiles).filter(p=>tested.has(p));
 $('dialog-title').textContent='Sensor comparison';
 const description=design.title+(top?' · D01–D05':'')+' · '+(selected.kind==='shipment'?'continuous 15-part orders':'independent cell trials')+'. ';
 const names=profiles.map(p=>data.profiles[p]).join(' / ');
 if(tested.size<2||profiles.length<2){
  headings(['Vision','Scored runs']);
  for(const profile of profiles)appendCells([data.profiles[profile],String(same.filter(r=>r.profile===profile).length)]);
  $('dialog-info').textContent=description+'Only one sensor setup has scored runs. '+(profiles.length>1?'Planned comparison: '+names+'.':'A second setup with the same seed and route is needed for a comparison.');
  $('inspection').showModal();return;
 }
 const inputs=new Map();
 for(const r of same){
  const route=(r.fullOrders||r.by_order).map(row=>row.source+'-'+row.destination).join('/');
  const key=r.seed+'/'+route;
  if(!inputs.has(key))inputs.set(key,{});
  const trials=inputs.get(key);(trials[r.profile]??=[]).push(r);
 }
 const groupsByProfile=Object.fromEntries(profiles.map(k=>[k,[]]));
 const sharedCycles=Object.fromEntries(profiles.map(k=>[k,[]]));
 let matched=0;
 for(const trials of inputs.values()){
  const replicates=Math.min(...profiles.map(k=>trials[k]?.length||0));
  if(!replicates)continue;
  matched+=replicates;
  for(const k of profiles){trials[k].sort((a,b)=>a.modified-b.modified);groupsByProfile[k].push(...trials[k].slice(0,replicates));}
  for(let i=0;i<replicates;i++){
   for(const part of trials[profiles[0]][i].by_order){
    const results=profiles.map(k=>trials[k][i].by_order.find(o=>o.source===part.source&&o.destination===part.destination));
    if(results.every(o=>o&&placedUnaided(o)&&num(o.cycle_seconds))){
     profiles.forEach((k,j)=>sharedCycles[k].push(results[j].cycle_seconds));
    }
   }
  }
 }
 const shared=sharedCycles[profiles[0]].length;
 const all=profiles.length===2?'both setups':'all '+profiles.length+' setups';
 $('dialog-info').textContent=description+names+'. '+matched+' matched '+(matched===1?'start':'starts')+' per setup. '+(shared?shared+' '+(shared===1?'transfer succeeded':'transfers succeeded')+' without help in '+all+'. Paired cycles compare those same starts.':matched?'No transfers succeeded unaided in '+all+'. A speed ranking needs a shared success.':'The tested setups do not yet share a scored start.');
 headings(['Vision','Seeds','Placed unaided','Physically seated','Drops / attempted','Help / attempted','Median unaided cycle','Paired median cycle',...(!top&&selected.kind==='shipment'?['Complete shipments']:[])]);
 for(const key of profiles){
  const label=data.profiles[key];
  const rows=groupsByProfile[key];
  if(!rows.length){appendCells([label,'—',same.some(r=>r.profile===key)?'No common starts':'Not tested','—','—','—','—','—',...(!top&&selected.kind==='shipment'?['—']:[])]);continue;}
  const s=groups(rows);appendCells([label,[...new Set(rows.map(r=>r.seed))].sort((a,b)=>a-b).join(', '),s.unaided+' / '+s.planned,s.accepted+' / '+s.planned,percent(s.drops,s.attempts),percent(s.interventions,s.attempts),s.duration===null?'No unaided placements':number(s.duration,2)+' s',shared?number(median(sharedCycles[key]),2)+' s':'—',...(!top&&s.shipments?[s.complete+' / '+s.shipments]:[])]);
 }
 $('inspection').showModal();
}
for(let i=1;i<=15;i++)$('order').add(option(String(i),'Single transfer from '+cell(i,'S')));
$('study-choice').onchange=()=>{study=$('study-choice').value;preferred=null;selected=null;followStation=false;update();};
$('run-choice').onchange=()=>{const id=$('run-choice').value;if(id==='live'){$('finder').close();$('go-live').click();}else chooseTrial(id);};
$('live-head').onload=()=>{delete $('live-head').dataset.pending;if(liveVisible()&&(liveAngle==='live'||lastObserverFrame>0)){$('live-head').hidden=false;$('no-film').hidden=true;}};
$('live-head').onerror=()=>{delete $('live-head').dataset.pending;if(liveVisible()){$('live-head').hidden=true;$('no-film').hidden=false;}};
$('scope').onchange=displayMeasurements;$('angle').onchange=()=>{
 if(liveVisible()){liveAngle=$('angle').value;showStation();readObserver();}else{desiredCamera=$('angle').value;const pos=playerTime();loadVideo(true);writeViewAddress(pos);}
};
$('open-orders').onclick=inspect;$('compare').onclick=compare;$('close').onclick=()=>$('inspection').close();
$('timeline-switch').onclick=()=>$('timeline-switch').textContent==='Part results'?inspect():timeline();
function tab(which){
 for(const id of ['measure','command','debug']){$(id).hidden=id!==which;$(id+'-tab').setAttribute('aria-selected',String(id===which));}
 if(which==='debug')showDebug();
}
let freshPose=true;
function newPose(){
 const seed=new Uint32Array(1);crypto.getRandomValues(seed);$('seed').value=String(seed[0]);freshPose=true;
}
$('new-pose').onclick=newPose;$('seed').addEventListener('input',()=>{freshPose=false;});newPose();
$('measure-tab').onclick=()=>tab('measure');$('command-tab').onclick=()=>tab('command');
$('debug-tab').onclick=()=>tab('debug');$('debug-timeline').onclick=()=>{inspect();timeline();};
$('repeat-setup').onclick=()=>{
 if(!selected?.repeat_recipe)return;
 repeatRecipe=selected.repeat_recipe;freshPose=false;
 $('config').value=selected.profile;$('order').value=selected.kind==='lane'?String(selected.by_order[0].source):'';
 $('seed').value=String(selected.seed);$('recipe-label').textContent=selected.repeat_label||human(repeatRecipe);
 $('recipe-choice').hidden=false;delete $('request-status').dataset.error;tab('command');showStation();
};
$('clear-recipe').onclick=()=>{repeatRecipe=null;$('recipe-choice').hidden=true;showStation();};
$('command').onsubmit=async e=>{
 e.preventDefault();if(submitting||$('submit').disabled)return;
 submitting=true;delete $('request-status').dataset.error;$('submit').disabled=true;
 $('request-status').textContent='Starting the experiment…';
 try{const source=$('order').value;
  const body={profile:$('config').value,seed:Number($('seed').value),source:source?Number(source):null};
  if(repeatRecipe)body.recipe=repeatRecipe;
  const response=await fetch('/api/whole-body/onboard/start',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  const result=await response.json();if(!response.ok)throw Error(result.error||'Order could not start.');
  followStation=true;preferred=result.slug;data.station=result;
  if(freshPose)newPose();
  if(matchMedia('(max-width:740px)').matches)mobilePanel(true);
 }catch(e){$('request-status').dataset.error='1';$('request-status').textContent=e.message;}
 finally{submitting=false;showStation();refresh();}
};
$('command').oninput=()=>{delete $('request-status').dataset.error;showStation();};
$('movie').onerror=()=>{if($('movie').dataset.url){$('play-detail').textContent='The video could not load. Select another view or reload this page.';}};
if(location.hash==='#order')tab('command');
if(location.hash==='#debug')tab('debug');
function mobilePanel(camera){
 document.body.dataset.cameraOnly=String(camera);
 $('show-camera').setAttribute('aria-pressed',String(camera));
 $('show-results').setAttribute('aria-pressed',String(!camera));
}
$('show-camera').onclick=()=>mobilePanel(true);$('mobile-find').onclick=openFinder;
$('show-results').onclick=()=>mobilePanel(false);
mobilePanel(Boolean(params.get('camera')||params.get('recordings'))&&!openComparison);
async function pollStation(){
 await refreshStatus();
 const watching=liveVisible()&&data.station?.status==='running'&&!document.hidden;
 setTimeout(pollStation,watching?100:1200);
}
refresh();setInterval(refresh,10000);pollStation();

// This study compares the same orders under two physical marker layouts.
(() => {
 const dialog = $('tag-layouts');
 const selector = $('tag-study');
 if (!dialog || !selector) return;
 const arms = ['baseline', 'reduced'];
 const comparisons = {
  original:{key:'rows',labels:['136 tags','94 tags'],description:'The reduced layout removes 30 part stickers and 12 rack labels.',
   scope:'S08 and S14 were chosen after they succeeded with 136 tags. The other 13 orders were fixed before testing with 94 tags.'},
  fixed:{key:'fixed_rows',labels:['94 tags','49 fixed tags'],description:'Both layouts keep 49 fixed markers and the painted features on each part. The 94-tag setup also puts 45 stickers on the parts. The 49-tag setup removes every part sticker.',
   scope:'S01, S03 and S08 were chosen first. The remaining orders cover the rest of the original 15 starts.'}
 };
 let latest = JSON.parse($('tag-layout-data').textContent);
 let rows = [], matched = [], bothPlaced = [], config;
 selector.value = new URL(location.href).searchParams.get('tags')==='94-49' ? 'fixed' : 'original';
 function readRows() {
  config = comparisons[selector.value];
  rows = latest[config.key] || [];
  matched = rows.filter(row => row.baseline && row.reduced);
  bothPlaced = matched.filter(row => arms.every(arm => row[arm].success));
 }
 readRows();
 const camera = $('tag-camera');
 const stops = {
  no_pinch: 'Couldn’t secure the part', imu_tilt_limit: 'Tilt limit reached',
  head_localization_lost: 'Lost sight of rack markers', load_observation_missing: 'Lost sight of the load',
  orientation_unobserved: 'Couldn’t verify part orientation', placement_unverified_by_camera: 'Couldn’t confirm placement',
  head_localization_unavailable: 'Couldn’t locate the rack', placed: 'Placed without help'
 };
 for (const [id,label] of Object.entries(comparisonCameras)) {
  camera.add(option(id,label));
 }
 function tableRow(label,values) {
  const row = document.createElement('tr'), header = node('th',label);
  header.scope = 'row';
  row.append(header, ...values.map(value => node('td',value)));
  return row;
 }
 function rate(arm, field) {
  return matched.length ? percent(matched.filter(row => row[arm][field]).length, matched.length) : 'Pending';
 }
 function sharedCycle(arm) {
  if (!bothPlaced.length) return 'No shared successes';
  return number(median(bothPlaced.map(row => row[arm].cycle_s)),2)+' s';
 }
 function describe(arm) {
  const orders = matched.map(row => row[arm]);
  if (!orders.length) return 'Awaiting a verified pair.';
  const perOrder = order => ['human_video','teleoperation','simulation'].map(k => order.training_episodes[k]).join(' / ');
  const episodes = [...new Set(orders.map(perOrder))].join(', ');
  const devices = [...new Set(orders.map(o => o.hardware.inference_device))].join(', ');
  const physics = [...new Set(orders.map(o => o.hardware.physics_device))].join(', ');
  const times = orders.map(o => o.hardware.policy_update_ms?.p95).filter(num);
  const timing = times.length ? ' The 95th percentile for a policy update was '+number(Math.min(...times),1)+'–'+number(Math.max(...times),1)+' ms across runs.' : '';
  const edge = orders.every(o => o.hardware.jetson_orin_benchmarked === false) ? ' Jetson Orin remains untested.' : '';
  return 'Each run used '+episodes+' training episodes (human video / teleoperation / simulation). '+
   'The policy ran on '+devices.replaceAll('(R)','').replaceAll('(TM)','')+' and physics ran on '+physics+'.'+timing+edge;
 }
 function resultCell(result,layout,route) {
  const cell = document.createElement('td');
  if (!result) {
   cell.append(node('small','Awaiting verification'));
   return cell;
  }
  const title = result.success ? 'Placed without help' : result.drop ? 'Dropped part' : result.help ? 'Needed help' : 'Stopped';
  const heading = node('strong',title);
  heading.className = result.success ? 'tag-placed' : 'tag-help';
  cell.append(heading);
  const elapsed = result.success ? number(result.cycle_s,2)+' s cycle' : 'Stopped at '+number(result.seconds,2)+' s';
  const why = result.success ? '' : (stops[result.stop] || human(result.stop))+' · ';
  cell.append(node('small',why+elapsed));
  const link = node('a','Watch run');
  link.href = '/history?'+new URLSearchParams({run:result.run,camera:camera.value});
  link.setAttribute('aria-label','Watch '+route+' with '+layout+', '+camera.selectedOptions[0].text);
  cell.append(link);
  return cell;
 }
 function fillOrders() {
  $('tag-orders').replaceChildren(...rows.map(order => {
   const tableRow = document.createElement('tr'), header = document.createElement('th');
   const route = cell(order.source,'S')+' → '+cell(order.destination,'D');
   header.scope = 'row';
   header.append(node('strong',route),node('small',families[order.part] || human(order.part)));
   tableRow.append(header,resultCell(order.baseline,config.labels[0],route),resultCell(order.reduced,config.labels[1],route));
   return tableRow;
  }));
 }
 function show() {
  const complete = matched.length === 15;
  $('tag-progress').textContent = (complete ? 'Complete' : 'Incomplete')+' · '+matched.length+' of 15 matched orders verified';
  $('tag-description').textContent=config.description+' The G1 uses one head camera (color and depth), joint encoders and an IMU to sense tilt. Each pair uses the original rack and the same robot and part starts.';
  $('tag-scope').textContent='The totals count only orders verified on both layouts. '+config.scope;
  for(const body of [$('tag-metrics'), $('tag-orders')]){
   const headers=body.closest('table').tHead.rows[0].cells;
   headers[1].textContent=config.labels[0];headers[2].textContent=config.labels[1];
  }
  $('tag-metrics').replaceChildren(...[
   ['Placed without help',arms.map(arm => rate(arm,'success'))],
   ['Dropped parts',arms.map(arm => rate(arm,'drop'))],
   ['Needed an operator',arms.map(arm => rate(arm,'help'))],
   ['Median cycle · '+bothPlaced.length+' shared '+(bothPlaced.length===1?'success':'successes'),arms.map(sharedCycle)]
  ].map(([label,values]) => tableRow(label,values)));
  $('tag-compute-body').replaceChildren(...arms.map((arm,i) => {
   const p = document.createElement('p');
   p.append(node('strong',config.labels[i]+'. '),document.createTextNode(describe(arm)));
   return p;
  }));
  fillOrders();
  if (!dialog.open) dialog.showModal();
 }
 function syncHash() {
  const sections = {'#shipments':'shipment-comparison', '#head-color':'channel-comparison'};
  const panel = document.getElementById(sections[location.hash] || '');
  if(panel) {
   selector.value = 'fixed';
   readRows();
   show();
   panel.open = true;
   panel.scrollIntoView({block:'start'});
  }
  else if(location.hash === '#tag-layouts') show();
  else if(dialog.open) dialog.close();
 }
 $('close-tag-layouts').onclick = () => dialog.close();
 dialog.addEventListener('close',() => {
  if(['#tag-layouts', '#shipments', '#head-color'].includes(location.hash)) {
   const url = new URL(location.href);
   url.hash = '';
   history.replaceState(null,'',url);
  }
  $('open-tag-layouts').focus({preventScroll:true});
 });
 selector.onchange = () => {
  const url = new URL(location.href);
  if(selector.value==='fixed') url.searchParams.set('tags','94-49');
  else url.searchParams.delete('tags');
  history.replaceState(null,'',url);readRows();show();
 };
 camera.onchange = fillOrders;
 window.addEventListener('hashchange',syncHash);
 let refreshing = false;
 setInterval(async () => {
  if (!dialog.open || document.hidden || Object.values(comparisons).every(c => (latest[c.key] || []).filter(r=>r.reduced).length===15) || refreshing) return;
  refreshing = true;
  try {
   const response = await fetch('/onboard', {cache:'no-store'});
   if (!response.ok) return;
   const page = new DOMParser().parseFromString(await response.text(),'text/html');
   const snapshot = JSON.parse(page.getElementById('tag-layout-data').textContent);
   if (Object.values(comparisons).some(c => (snapshot[c.key] || []).filter(r=>r.reduced).length > (latest[c.key] || []).filter(r=>r.reduced).length)) {
    latest=snapshot;readRows();
    if (dialog.open) show();
   }
  } catch {} finally { refreshing = false; }
 }, 60000);
 syncHash();
})();

// Share one matched physical comparison, including its original head-camera recordings.
(() => {
 const dialog = $('rack-tests');
 if (!dialog) return;
 const selector = $('rack-test-choice');
 const camera = $('rack-test-camera');
 if (camera) for (const [key,label] of Object.entries(comparisonCameras)) camera.add(option(key,label));
 function display() {
  for (const section of dialog.querySelectorAll('[data-rack-test]')) {
   section.hidden = section.dataset.rackTest !== selector.value;
   if (camera && !section.hidden) {
    for (const link of section.querySelectorAll('.tag-orders a')) {
     const url = new URL(link.href);
     url.searchParams.set('camera', camera.value);
     link.href = url;
    }
   }
  }
 }
 function openSharedTest() {
  if (location.hash !== '#rack-tests') {
   if (dialog.open) dialog.close();
   return;
  }
  const shared = new URL(location.href).searchParams;
  const selected = shared.get('test');
  if (camera) camera.value = Object.hasOwn(comparisonCameras,shared.get('view')) ? shared.get('view') : 'policy-head';
  if ([...selector.options].some(o => o.value === selected)) selector.value = selected;
  display();
  if (!dialog.open) dialog.showModal();
 }
 function changeSelection() {
  const url = new URL(location.href);
  url.searchParams.set('test', selector.value);
  if (camera && camera.value !== 'policy-head') url.searchParams.set('view',camera.value);
  else url.searchParams.delete('view');
  history.replaceState(null, '', url);
  display();
 }
 selector.addEventListener('change', changeSelection);
 camera?.addEventListener('change', changeSelection);
 $('close-rack-tests').addEventListener('click', () => dialog.close());
 dialog.addEventListener('close', () => {
  if (location.hash === '#rack-tests') {
   const url = new URL(location.href);
   url.hash = '';
   url.searchParams.delete('test');
   url.searchParams.delete('view');
   history.replaceState(null, '', url);
  }
  $('open-rack-tests').focus({preventScroll:true});
 });
 window.addEventListener('hashchange', openSharedTest);
 openSharedTest();
})();
