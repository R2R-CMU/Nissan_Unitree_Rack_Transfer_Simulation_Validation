'use strict';
const el=id=>document.getElementById(id);
const pageSize=20;
const params=new URLSearchParams(location.search);
let query=params.get('q')||'',page=1,chosen=params.get('run')||'',panel='logs',details=null;
let origin=params.get('origin')==='all'?'all':'team';
let listVersion=0,detailVersion=0,searchTimer,videoTime=null,selectedCamera='';
const statuses={needs_help:'Needs help',completed:'Completed',failed:'Failed',canceled:'Canceled',interrupted:'Interrupted',queued:'Queued',running:'Running',rendering:'Preparing recordings'};
const statusName=value=>statuses[value]||String(value||'Unknown').replaceAll('_',' ');
const dateFormat=new Intl.DateTimeFormat(undefined,{month:'short',day:'numeric',year:'numeric',hour:'numeric',minute:'2-digit',second:'2-digit',timeZoneName:'short'});
function seconds(value){
 if(typeof value!=='string'||!value.trim())return null;
 const match=value.trim().match(/^(?:(\d+):([0-5]\d(?:\.\d+)?)|(\d+(?:\.\d+)?))$/);
 if(!match)return null;
 const number=match[3]===undefined?Number(match[1])*60+Number(match[2]):Number(match[3]);
 return Number.isFinite(number)?number:null;
}
function playbackPosition(){const v=el('video');return videoTime??(v.readyState>0?v.currentTime:0);}
function clipToDuration(value,video){return Math.min(Math.max(0,value),Math.max(0,video.duration-.04));}
function cameraKey(url){return new URL(url,location.origin).pathname.split('/').filter(Boolean).pop();}
function filmAddress(url){
 if(chosen&&panel==='films'){
  url.searchParams.set('camera',selectedCamera||cameraKey(el('angle').value||'/default'));
  url.searchParams.set('time',String(Number(playbackPosition().toFixed(2))));
 }
 return url;
}
function timeText(value){
 if(value===null||value===undefined||value==='')return '';
 const d=typeof value==='number'?new Date(value*1000):new Date(value);
 return Number.isNaN(d.getTime())?'':dateFormat.format(d);
}
function item(tag,text){const e=document.createElement(tag);e.textContent=text;return e;}
function localUrl(value){
 if(typeof value!=='string'||!value)return null;
 try{const u=new URL(value,location.origin);return u.origin===location.origin&&['http:','https:'].includes(u.protocol)?u.href:null;}catch{return null;}
}
function address(){
 const u=new URL('/history',location.origin);
 if(chosen)u.searchParams.set('run',chosen);
 if(query)u.searchParams.set('q',query);
 if(origin==='all')u.searchParams.set('origin','all');
 return filmAddress(u);
}
function requestAddress(push=false){history[push?'pushState':'replaceState'](null,'',address());}
async function json(path){const r=await fetch(path,{cache:'no-store'});if(!r.ok)throw Error(String(r.status));return r.json();}
function markRows(){for(const button of el('runs').querySelectorAll('button')){if(button.dataset.id===chosen)button.setAttribute('aria-current','true');else button.removeAttribute('aria-current');}}
function message(id,text){const e=el(id);e.textContent=text;e.hidden=!text;}
function rowEntry(row){
 const li=document.createElement('li'),button=document.createElement('button');button.className='run';button.type='button';button.dataset.id=row.id;
 button.append(item('strong',row.label||row.id),item('small',[row.station,statusName(row.status),timeText(row.started)].filter(Boolean).join(' · ')));
 button.onclick=()=>selectRun(row.id,true);li.append(button);return li;
}
async function list(){
 const seq=++listVersion;
 try{
  const args=new URLSearchParams({query,page:String(page),size:String(pageSize)});if(origin==='team')args.set('origin','team');
  const response=await json('/api/whole-body/history?'+args);if(seq!==listVersion)return;
  const total=response.total,rows=response.runs,maxPage=Math.max(1,Math.ceil(total/pageSize));
  if(!Array.isArray(rows)||!Number.isFinite(total))throw Error();
  if(page>maxPage){page=maxPage;return list();}
  el('runs').replaceChildren(...rows.map(rowEntry));markRows();
  el('total').textContent=total.toLocaleString()+(query?' matching ':' ')+(origin==='team'?(total===1?'team order':'team orders'):(total===1?'run':'runs'));
  el('page-count').textContent=total?'Page '+page+' of '+maxPage:'';
  el('previous').disabled=page<=1;el('next').disabled=page>=maxPage;
  message('list-message',rows.length?'':query?'No runs match this search.':'No runs have been saved yet.');
 }catch{if(seq===listVersion){message('list-message','Could not load team runs. Retrying…');el('total').textContent='Connection interrupted';}}
}
function presentTab(next){
 panel=next;
 for(const name of ['logs','films','files']){
  el(name).hidden=next!==name;el(name+'-tab').setAttribute('aria-pressed',String(next===name));
 }
 if(next!=='films')el('video').pause();else updateVideo();
 el('share').textContent=next==='films'?'Copy playback link':'Copy run link';
}
function updateVideo(){
 const video=el('video'),src=el('angle').value;
 if(!src||!el('angle').options.length){if(video.getAttribute('src')){video.removeAttribute('src');video.load();}return;}
 if(panel!=='films')return;
 function applyPosition(){
  if(video.getAttribute('src')!==src||videoTime===null||!Number.isFinite(video.duration))return;
  const seek=clipToDuration(videoTime,video);videoTime=null;if(Math.abs(video.currentTime-seek)>.008)video.currentTime=seek;
 }
 if(video.getAttribute('src')===src){applyPosition();return;}
 videoTime=playbackPosition();video.onloadedmetadata=applyPosition;
 video.src=src;
}
function renderDetails(data){
 const row=data.run;
 el('record').hidden=false;message('detail-message','');el('label').textContent=row.label||row.id;el('station').textContent=row.station||'';
 el('state').dataset.state=row.status;el('state').textContent=statusName(row.status);
 const parts=[];
 if(Number.isFinite(row.completed)&&Number.isFinite(row.requested))parts.push(row.completed+' of '+row.requested+(row.station==='Onboard'?' placed without help':' completed'));
 if(Number.isFinite(row.attempted))parts.push(row.attempted+' attempted');
 const started=timeText(row.started),finished=timeText(row.finished);if(started)parts.push('Started '+started);if(finished)parts.push('Ended '+finished);el('summary').textContent=parts.join(' · ');
 const runHref=localUrl(row.run_url);el('open-run').hidden=!runHref;if(runHref)el('open-run').href=runHref;
 const events=Array.isArray(data.events)?data.events:[];el('log-empty').hidden=Boolean(events.length);
 const files=(Array.isArray(data.files)?data.files:[]).filter(f=>localUrl(f.url));el('files-empty').hidden=Boolean(files.length);
 el('file-links').replaceChildren(...files.map(file=>{const li=document.createElement('li'),a=item('a',file.label||'Open file');a.href=localUrl(file.url);a.target='_blank';a.rel='noopener';li.append(a);return li;}));
 const views=(Array.isArray(data.views)?data.views:[]).filter(f=>localUrl(f.url));
 if(!views.length&&localUrl(row.recording_url))views.push({label:'Run recording',url:row.recording_url});
 el('events').replaceChildren(...events.map(event=>{
  const li=document.createElement('li'),text=item('span',event.message||'');
  if(Number.isFinite(event.sim_seconds)&&views.length){
   const jump=item('button',event.sim_seconds.toFixed(2)+' s');jump.type='button';jump.className='event-time';
   jump.setAttribute('aria-label','Watch '+(event.message||'this event')+' at '+jump.textContent);
   jump.onclick=()=>{videoTime=event.sim_seconds;presentTab('films');requestAddress(true);el('angle').focus();};li.append(jump);
  }else{const t=Number.isFinite(event.sim_seconds)?event.sim_seconds.toFixed(2)+' s':timeText(event.time);if(t)li.append(item('time',t));else text.className='no-time';}
  li.append(text);return li;
 }));
 el('video-empty').hidden=Boolean(views.length);el('video-content').hidden=!views.length;
 const angle=el('angle');angle.replaceChildren(...views.map(v=>new Option(v.label||'Camera',localUrl(v.url))));
 if(selectedCamera&&selectedCamera!=='default'&&views.length){
  const match=views.find(v=>cameraKey(v.url)===selectedCamera);
  if(match){angle.value=localUrl(match.url);message('film-message','');}
  else {
   const pending=new Option('Requested camera unavailable','',true,true);pending.disabled=true;angle.prepend(pending);angle.value='';
   message('film-message','This camera has no recording for this run. Choose an available view.');
  }
 }else if(angle.value)selectedCamera=cameraKey(angle.value);
 presentTab(panel);
}
async function loadDetails(isNew){
 if(!chosen)return;const sequence=++detailVersion,id=chosen;
 if(isNew){el('record').hidden=true;message('detail-message','Loading run…');}
 try{const data=await json('/api/whole-body/history/'+encodeURIComponent(id));if(sequence!==detailVersion||id!==chosen)return;
  if(!isNew&&details&&JSON.stringify(details)===JSON.stringify(data))return;
  details=data;renderDetails(data);
 }catch{if(sequence===detailVersion&&id===chosen){el('record').hidden=true;message('detail-message','This run could not be loaded. Select another run or retry.');}}
}
function selectRun(id,push,fromURL=null){
 document.body.dataset.detail='true';
 if(id!==chosen||!details||fromURL){
  chosen=id;details=null;selectedCamera=fromURL?.get('camera')||'';videoTime=seconds(fromURL?.get('time'))??0;
  panel=fromURL&&(fromURL.has('camera')||fromURL.has('time'))?'films':'logs';
  el('video').pause();el('video').removeAttribute('src');el('video').load();el('copy-status').textContent='';el('logs').scrollTop=0;el('seek-to').value='';message('film-message','');
 }
 if(push)requestAddress(true);markRows();loadDetails(true);
}
function showList(push){
 chosen='';details=null;++detailVersion;el('record').hidden=true;message('detail-message','Select a run to see its log and recordings.');el('video').pause();document.body.dataset.detail='false';markRows();if(push)requestAddress(true);
}
function markOrigin(){el('team-orders').setAttribute('aria-pressed',String(origin==='team'));el('all-runs').setAttribute('aria-pressed',String(origin==='all'));}
for(const [button,scope] of [['team-orders','team'],['all-runs','all']])el(button).onclick=()=>{
 if(origin===scope)return;origin=scope;page=1;markOrigin();el('runs').scrollTop=0;requestAddress(true);list();
};
el('query').value=query;
el('query').addEventListener('input',()=>{++listVersion;clearTimeout(searchTimer);searchTimer=setTimeout(()=>{query=el('query').value.trim();page=1;requestAddress();list();el('runs').scrollTop=0;},180);});
for(const [control,step] of [['previous',-1],['next',1]])el(control).onclick=()=>{page+=step;el('previous').disabled=el('next').disabled=true;el('runs').scrollTop=0;list();};
for(const t of ['logs','films','files'])el(t+'-tab').onclick=()=>{presentTab(t);el('copy-status').textContent='';requestAddress();};
el('angle').onchange=()=>{videoTime=playbackPosition();selectedCamera=cameraKey(el('angle').value);message('film-message','');updateVideo();requestAddress();};
el('seek-form').onsubmit=e=>{
 e.preventDefault();const at=seconds(el('seek-to').value),video=el('video');
 if(at===null||!el('angle').value){message('film-message','Choose a camera and enter a time such as 1:05 or 65.');return;}
 if(Number.isFinite(video.duration)&&at>video.duration){message('film-message','This recording lasts '+video.duration.toFixed(2)+' seconds.');return;}
 message('film-message','');videoTime=at;updateVideo();requestAddress();
};
el('video').addEventListener('seeked',()=>{if(panel==='films'&&el('video').getAttribute('src')===el('angle').value)requestAddress();});
el('back').onclick=()=>showList(true);
el('share').onclick=async()=>{
 const url=new URL('/history',location.origin);url.searchParams.set('run',chosen);filmAddress(url);requestAddress();const output=el('copy-status');
 try{if(!navigator.clipboard?.writeText)throw Error();await navigator.clipboard.writeText(url.href);output.textContent='Link copied';}
 catch{const box=document.createElement('textarea');box.value=url.href;box.style.position='fixed';box.style.left='-9999px';document.body.append(box);box.select();const copied=document.execCommand('copy');box.remove();output.textContent=copied?'Link copied':'Copy the address in your browser.';el('share').focus();}
};
window.addEventListener('popstate',()=>{const p=new URLSearchParams(location.search);query=p.get('q')||'';origin=p.get('origin')==='all'?'all':'team';markOrigin();el('query').value=query;page=1;list();if(p.get('run'))selectRun(p.get('run'),false,p);else showList(false);});
document.body.dataset.detail=String(Boolean(chosen));
markOrigin();list();if(chosen)selectRun(chosen,false,params);
// The scorer can finish before the recordings and final event log are ready.
setInterval(()=>{if(document.hidden)return;list();if(chosen)loadDetails(false);},15000);
