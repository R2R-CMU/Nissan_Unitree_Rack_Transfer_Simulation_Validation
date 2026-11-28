// Record a genuine operator session in a disposable industrial simulator.
const fs = require('node:fs');
const path = require('node:path');
const {spawn} = require('node:child_process');
const {once} = require('node:events');
const {chromium} = require(process.env.PLAYWRIGHT_MODULE || 'playwright');
const delay = ms => new Promise(resolve => setTimeout(resolve, ms));

async function run() {
  const base=process.argv[2];
  const directory=process.argv[3];
  const walking=process.argv.includes("--walking");
  if(!base || !directory || !['localhost','127.0.0.1'].includes(new URL(base).hostname)){
    throw Error('Supply a disposable local console URL and an output directory.');
  }
  fs.mkdirSync(directory,{recursive:true});
  const browser=await chromium.launch({headless:true,executablePath:process.env.CHROME_PATH || undefined});
  let processVideo, recording, streamDone, frameError;
  try {
    const page=await browser.newPage({viewport:{width:1440,height:900},deviceScaleFactor:1});
    await page.goto(base+'/#operator');
    await page.waitForFunction(()=>document.querySelector('#camera').naturalWidth>0);
    const read=()=>page.evaluate(async()=>await(await fetch('/api/state')).json());
    const initial=await read();
    if(initial.workcell!=='industrial' || initial.history.length)throw Error('Use a fresh industrial console.');
    if(walking){
      await page.selectOption('#transport','walking');
      await page.waitForFunction(async()=>(await(await fetch('/api/state')).json()).transport==='walking');
    }
    await page.click('#example');await page.waitForFunction(()=>document.querySelectorAll('#order li').length===3);
    const name=walking?'walking-carry':'operator';
    const movie=path.join(directory,name+'.mp4'), poster=path.join(directory,name+'.png');
    processVideo=spawn(process.env.FFMPEG || 'ffmpeg',['-y','-loglevel','error','-f','image2pipe','-framerate','8','-vcodec','mjpeg','-i','pipe:0','-an','-c:v','libx264','-preset','veryfast','-crf','21','-pix_fmt','yuv420p','-movflags','+faststart',movie],{stdio:['pipe','ignore','inherit']});
    const exit=once(processVideo,'exit');
    let frames=0;recording=true;
    streamDone=(async()=>{
      const started=performance.now();
      while(recording && performance.now()-started<110000){
        const jpg=await page.screenshot({type:'jpeg',quality:82});
        const due=Math.floor((performance.now()-started)*8/1000)+1;
        while(frames<due){
          if(!processVideo.stdin.write(jpg))await once(processVideo.stdin,'drain');
          frames++;
        }
        await delay(Math.max(0,(frames*1000/8)-(performance.now()-started)));
      }
    })().catch(error=>{frameError=error;});
    await delay(800);await page.click('#b-start');
    let source=false,dest=false,aisle=false,posterReady=false;const end=Date.now()+100000;
    while(Date.now()<end){
      const s=await read();
      if(['attention','failed','estop'].includes(s.status))throw Error('A move stopped while recording: '+JSON.stringify(s.simulation.events.slice(-2)));
      const first=s.queue[0].status==='running';
      if(first && !source && ['approach','reach','close_hand'].includes(s.phase)){
        source=true;await page.selectOption('#camera-select','rack_view');
      }
      if(first && source && !aisle && ['lift_clear','carry'].includes(s.phase)){
        aisle=true;await page.selectOption('#camera-select',walking?'hand_view':'factory_view');
      }
      if(first && aisle && !posterReady && s.phase==='carry' && (!walking || Math.min(...s.simulation.walking_coupling.ground_contacts)>=2)){
        await delay(300);await page.screenshot({path:poster});posterReady=true;
      }
      if(first && !dest && ['preplace','insert_target'].includes(s.phase)){
        dest=true;await page.selectOption('#camera-select','loading_view');
      }
      if(!first && s.queue[0].status==='completed' && s.camera!=='factory_view'){
        await page.selectOption('#camera-select','factory_view');
      }
      if(s.queue.every(j=>j.status==='completed'))break;
      await delay(100);
    }
    const final=await read();
    if(!final.queue.every(j=>j.status==='completed') || !source || !dest || !posterReady)throw Error('The recorded kit or required camera sequence did not finish.');
    await delay(700);await page.click('#tab-manager');await page.locator('#day-log').waitFor({state:'visible'});await delay(1100);
    recording=false;await streamDone;if(frameError)throw frameError;
    processVideo.stdin.end();const [code]=await exit;if(code!==0)throw Error('Video encoding failed.');
    console.log(JSON.stringify({movie,poster,parts:final.kpis.successes,frames,duration_s:frames/8}));
  } finally {
    recording=false;
    if(streamDone)await streamDone;
    if(processVideo && processVideo.exitCode===null)processVideo.kill();
    await browser.close();
  }
}
run().catch(error=>{console.error(error);process.exitCode=1;});
