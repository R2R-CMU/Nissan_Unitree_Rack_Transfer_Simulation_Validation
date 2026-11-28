/* Run against a disposable console with an empty --state-dir. This drives the real UI. */
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {chromium} = require(process.env.PLAYWRIGHT_MODULE || 'playwright');

async function main() {
  const base = process.argv[2] || 'http://127.0.0.1:8878';
  if (!['127.0.0.1','localhost'].includes(new URL(base).hostname)) throw Error('Use a disposable local simulation console.');
  const out = process.env.SCREENSHOT_DIR;
  if(out) fs.mkdirSync(out,{recursive:true});
  const browser = await chromium.launch({headless:true,executablePath:process.env.CHROME_PATH||undefined});
  const errors=[];
  try {
    const page=await browser.newPage({viewport:{width:1440,height:1000}});
    page.on('pageerror',e=>errors.push(e.message));
    const state=()=>page.evaluate(async()=>await(await fetch('/api/state')).json());
    const status=s=>page.waitForFunction(expected=>document.querySelector('#b-state').textContent===expected,s,{timeout:60000});
    const wait=async verify=>{const deadline=Date.now()+85000;while(Date.now()<deadline){const s=await state();if(verify(s))return s;await page.waitForTimeout(160);}throw Error('Timed out on condition: '+verify);};
    const upload=async obj=>page.locator('#import').setInputFiles({name:'browser-test.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(obj))});
    await page.goto(base+'/#operator');await status('READY');
    await page.waitForFunction(()=>document.querySelector('#camera').naturalWidth>=640);
    if(process.argv.includes('--verify-restart')){
      const restored=await state();
      assert(restored.catalog.parts.includes('spacer_block'));
      assert.equal(restored.catalog.labels.spacer_block,'Spacer block');
      assert.equal(restored.history.filter(r=>r.part==='spacer_block' && r.status==='completed').length,1);
      assert.equal(restored.kpis.successes,4);
      await page.click('#tab-manager');await page.locator('#catalog').getByText('Spacer block').waitFor({state:'visible'});
      await page.click('#tab-operator');await page.selectOption('#part','spacer_block');
      const persistence={verified:true,mode:'Restarted the Python process with the same SQLite history. Verified manager catalog, operator dropdown, completed run and KPI totals in Chrome.',saved_completed_transfers:restored.kpis.successes,checked_utc:new Date().toISOString()};
      if(process.env.SMOKE_RESULT){
        const result=JSON.parse(fs.readFileSync(process.env.SMOKE_RESULT,'utf8'));result.after_server_restart=persistence;
        fs.writeFileSync(process.env.SMOKE_RESULT,JSON.stringify(result,null,2)+'\n');
      }
      console.log(JSON.stringify(persistence));return;
    }
    if((await state()).history.length)throw Error('Use a fresh state directory for the smoke test.');
    const startMode=(await state()).workcell;
    if(startMode==='industrial'){
      await page.selectOption('#workcell','open_tote');await wait(s=>s.workcell==='open_tote'&&s.simulation.workcell==='open_tote');
      await page.selectOption('#workcell','industrial');await wait(s=>s.workcell==='industrial'&&s.simulation.workcell==='industrial');
      await page.selectOption('#transport','walking');await wait(s=>s.transport==='walking' && !!s.simulation.walking_coupling && s.kpis.gait_policy==='Pretrained Unitree gait');
      await page.selectOption('#transport','supported');await wait(s=>s.transport==='supported');
      if((await state()).walking_replay_available){
        const clip=await browser.newPage();await clip.goto(base+'/media/walking-carry.mp4');
        await clip.waitForFunction(()=>document.querySelector('video')?.readyState>=2);await clip.close();
      }
    }
    await page.selectOption('#grip','taught');await wait(s=>s.grasp_profile==='taught' && s.simulation.events.some(e=>e.type==='grasp_profile_loaded') && s.kpis.grasp_teaching.human_video===1 && s.kpis.grasp_teaching.teleoperation===0);
    await page.selectOption('#grip','commissioned');await wait(s=>s.grasp_profile==='commissioned'&&s.kpis.grasp_teaching.human_video===0);
    await page.click('#b-start');await status('RUNNING');await page.click('#b-pause');await status('PAUSED');
    const paused=await state();await page.waitForTimeout(400);
    assert.equal((await state()).phase,paused.phase);
    await page.click('#b-resume');await status('RUNNING');await page.click('#b-stop');await status('STOPPED');
    assert.equal((await state()).history[0].status,'stopped');
    await page.click('#reset');await status('READY');await page.click('#b-start');await status('RUNNING');
    await page.click('#estop');await status('EMERGENCY STOP');assert(await page.locator('#b-start').isDisabled());assert(await page.locator('#b-resume').isDisabled());
    await page.click('#estop');await status('STOPPED');await page.click('#reset');await status('READY');
    await page.click('#example');await wait(s=>s.queue.length===3 && s.recipe_source?.episodes===3);
    const loaded=(await state()).queue.map(j=>j.id);
    const move={part_type:'air_duct',source_slot:0,target_slot:2};
    await upload({moves:[move,{...move,source_slot:1}]});await page.waitForFunction(()=>document.querySelector('#notice').classList.contains('error'));
    assert.deepEqual((await state()).queue.map(j=>j.id),loaded);
    const industrial=(await state()).workcell==='industrial';
    const cameras=['rack_view','loading_view','hand_view','overview',...(industrial?['factory_view']:[])];
    for(const cam of cameras){
      const first=await state();
      await page.selectOption('#camera-select',cam);
      await wait(s=>s.camera===cam && s.frame_id>first.frame_id && s.camera_available);
      await page.waitForTimeout(300);
    }
    assert.equal((await state()).stock.length,2);
    await page.click('#b-start');await status('RUNNING');
    const reach=await wait(s=>s.status==='running' && ['lift','carry','release','place','preplace','unseat','retract_source','lift_clear','insert_target'].includes(s.phase));
    assert(reach.simulation.gripper_contact || reach.phase==='release');
    if(out) await page.screenshot({path:path.join(out,'operator-running.png')});
    let second=await wait(s=>s.queue.filter(j=>j.status==='completed').length>=1 && s.queue.some(j=>j.status==='running'));
    assert(second.stock.some(r=>r.rack==='target' && r.slot===2));
    const all=await wait(s=>s.queue.every(j=>j.status==='completed'));
    const finalSlots=all.stock.filter(r=>r.rack==='target' && r.in_slot!==false).map(r=>r.slot);
    finalSlots.push(all.simulation.target_slot);
    assert.deepEqual([...finalSlots].sort(),[0,1,2]);
    assert.equal(all.kpis.successes,3);assert.equal(all.kpis.attempts,3);assert.equal(all.kpis.dropped_parts,0);
    await page.waitForFunction(()=>[...document.querySelectorAll('#rack .cell.full')].length===3);
    await page.click('#tab-manager');await page.waitForSelector('#day-log:visible');
    assert.equal(await page.locator('#history li').count(),5);
    if(out)await page.screenshot({path:path.join(out,'manager-complete.png')});
    await page.click('#tab-operator');await page.click('#clear');await status('READY');
    await page.selectOption('#fault','persistent_miss');await page.click('#add');await wait(s=>s.queue.length===1 && s.queue[0].fault==='persistent_miss');
    await page.click('#b-start');await status('OPERATOR NEEDED');await page.waitForSelector('#attention:visible');
    const fault=await state();assert.equal(fault.kpis.interventions,1);assert.equal(fault.kpis.attempts,4);assert.equal(fault.simulation.retries,1);
    const diagnostic=await page.locator('#a-title').innerText();assert(diagnostic.length>5);
    await page.click('#a-retry');await status('READY');
    await page.click('#clear');await page.click('#tab-manager');const registrationStart=Date.now();await page.click('#open-part');
    await page.fill('#new-label','Spacer block');assert.equal(await page.locator('#new-id').inputValue(),'spacer_block');
    await page.click('#part-form button[type="submit"]');
    await wait(s=>s.catalog.parts.includes('spacer_block'));
    const registeredAt=Date.now();
    await page.waitForFunction(()=>!document.querySelector('#part-dialog').open);
    await page.click('#open-part');await page.fill('#new-label','Spacer block');await page.click('#part-form button[type="submit"]');
    await page.waitForSelector('#part-error:visible');assert.match(await page.locator('#part-error').innerText(),/already/);
    await page.click('#cancel-part');await page.click('#tab-operator');await page.selectOption('#part','spacer_block');
    await page.selectOption('#fault','');await page.click('#add');await wait(s=>s.queue.length===1 && s.queue[0].part==='spacer_block');
    const transferStart=Date.now();await page.click('#b-start');await status('TRIAL COMPLETE');
    const newest=await state(),finishedAt=Date.now();assert.equal(newest.kpis.successes,4);
    const newRun=newest.history.find(r=>r.part==='spacer_block');assert.equal(newRun.status,'completed');
    await page.setViewportSize({width:390,height:844});await page.waitForTimeout(300);
    assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),'Mobile view overflows horizontally');
    assert.deepEqual(errors,[]);
    const result={workcell:all.workcell,observed_utc:new Date().toISOString(),browser:await browser.version(),controls:['start','pause','resume','stop','estop','reset_estop','reset'],
      physical_kit_moves:all.kpis.successes,occupied_fixture_slots_zero_based:finalSlots.sort(),cameras_tested:cameras.length,operator_handoff:diagnostic,
      duplicate_destination_rejected:true,manager_logged_trials:5,video_derived_grip_loaded:true,new_registered_part_placed:true,duplicate_catalog_entry_rejected:true,mobile_width_checked:390,station_selector_checked:startMode==='industrial',walking_selector_checked:startMode==='industrial',js_errors:errors,
      new_part:{id:'spacer_block',base_profile:'sill_trim',length_mm:36,width_mm:120,height_mm:88,mass_g:85,color:'#b833a3',seed:1,
        ui_form_fill_to_save_wall_s:(registeredAt-registrationStart)/1000,ui_start_to_completed_wall_s:(finishedAt-transferStart)/1000,
        form_open_to_placed_wall_s:(finishedAt-registrationStart)/1000,timing_method:'Automated browser actions; end-to-end includes the duplicate-entry rejection test. A person was not timed.',
        simulation_rate_requested:newest.speed,simulated_cycle_s:newRun.seconds,placement_error_m:newRun.metrics.placement_error_m,actual_part_xyz_m:newest.simulation.part_xyz,target_xyz_m:newest.simulation.target_xyz,actual_center_to_target_m:Math.hypot(...newest.simulation.part_xyz.map((v,i)=>v-newest.simulation.target_xyz[i])),status:newRun.status}};
    if(process.env.SMOKE_RESULT)fs.writeFileSync(process.env.SMOKE_RESULT,JSON.stringify(result,null,2)+'\n');
    console.log(JSON.stringify(result,null,2));
  } finally {await browser.close();}
}
main().catch(e=>{console.error(e);process.exitCode=1;});
