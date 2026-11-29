/* Read-only check of the team's published tag layout comparison. */
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {chromium} = require(process.env.PLAYWRIGHT_MODULE || 'playwright');

async function main() {
  const base = process.argv[2] || 'http://127.0.0.1:8770';
  const study = path.join(__dirname, '../fullstack/results/backend/stock-rack-holdout/nov29-all-cell-tag-comparison');
  const original = JSON.parse(fs.readFileSync(path.join(study, 'results.json')));
  const fixedPath = path.join(study,'../nov29-no-part-tags/all-cells/results.json');
  const fixed = fs.existsSync(fixedPath) ? JSON.parse(fs.readFileSync(fixedPath)) : {pairs:[]};
  const browser = await chromium.launch({executablePath: process.env.CHROME_PATH || undefined});
  try {
    for (const [width,height] of [[390,844], [1024,600], [1366,768]]) {
      const page = await browser.newPage({viewport:{width,height}});
      const errors = [];
      page.on('pageerror', err => errors.push(err.message));
      if (process.env.STATION_STATIC_PREVIEW) {
        for (const [route,file,mime] of [
          ['onboard','onboard.html','text/html'], ['onboard.js','onboard.js','text/javascript'],
          ['onboard.css','onboard.css','text/css'],
        ]) {
          await page.route(url => url.origin === new URL(base).origin && url.pathname === '/'+route,
            request => request.fulfill({path:path.join(process.env.STATION_STATIC_PREVIEW,file),contentType:mime}));
        }
      }
      await page.goto(base+'/onboard');
      await page.getByRole('link', {name:'Compare tag layouts'}).click();
      await page.locator('#tag-layouts[open]').waitFor();
      assert.equal(await page.locator('#tag-study').inputValue(),'original');
      for (const [key,group,baselineCount] of [['original',original,15],['fixed',fixed,original.pairs.length]]) {
      const {pairs}=group;
      await page.selectOption('#tag-study',key);
      const cols=await page.getByRole('table', {name:'All 15 work orders and recordings'}).locator('thead th').allTextContents();
      assert.deepEqual(cols,key==='original'?['Order','136 tags','94 tags']:['Order','94 tags','49 fixed tags']);
      assert.ok((await page.locator('#tag-progress').textContent()).includes(pairs.length+' of 15'));
      assert.equal(await page.locator('#tag-orders tr').count(), 15);
      assert.equal(await page.locator('#tag-orders a').count(), baselineCount+pairs.length);
      assert.equal(await page.getByText('Awaiting verification', {exact:true}).count(), 30-baselineCount-pairs.length);
      const metrics = page.locator('#tag-metrics tr');
      for (const [i,field] of ['success','drop','help'].entries()) {
        for (const [column,arm] of ['baseline','reduced'].entries()) {
          const count = pairs.filter(p => p[arm][field]).length;
          const expected = pairs.length ? count+' / '+pairs.length+' ('+Math.round(100*count/pairs.length)+'%)' : 'Pending';
          assert.equal(await metrics.nth(i).locator('td').nth(column).textContent(),expected);
        }
      }
      assert.equal(await page.locator('#tag-camera option').count(),8);
      await page.selectOption('#tag-camera','destination');
      assert.ok((await page.locator('#tag-orders a').evaluateAll(as => as.map(a => a.href)))
        .every(href => new URL(href).searchParams.get('camera') === 'destination'));
      assert.ok(await page.evaluate(() => {
        const root=document.documentElement, content=document.querySelector('.tag-content');
        return root.scrollWidth===innerWidth && root.scrollHeight===innerHeight && content.scrollWidth===content.clientWidth;
      }));
      if (pairs.length && width===390) {
        const row=page.locator('#tag-orders tr').nth(pairs[0].destination-1);
        const url = await row.locator('a').last().getAttribute('href');
        assert.equal(new URL(url,base).searchParams.get('run'),pairs[0].reduced.run);
        const clip = await browser.newPage();
        await clip.goto(new URL(url,base).href);
        await clip.waitForFunction(() => document.querySelector('#video')?.readyState>=1);
        const video = await clip.locator('#video').evaluate(v => ({src:v.currentSrc,duration:v.duration}));
        assert.ok(video.src.endsWith('/destination') && Math.abs(video.duration-pairs[0].reduced.seconds)<0.1);
        await clip.close();
      }
      }
      await page.keyboard.press('Escape');
      await page.waitForFunction(() => !document.querySelector('#tag-layouts').open && location.hash!=='#tag-layouts');
      for (const [fragment, panel, headings, links] of [
        ['shipments','shipment-comparison',['Recording','Placed / tried','Drops','Help','Elapsed'],4],
        ['head-color','channel-comparison',['Order','Color only','Color + depth'],8],
      ]) {
        await page.goto(base+'/onboard?tags=94-49#'+fragment);
        await page.locator('#'+panel+'[open]').waitFor();
        const section = page.locator('#'+panel);
        assert.deepEqual(await section.locator('thead th').allTextContents(), headings);
        assert.equal(await section.locator('tbody tr').count(),4);
        assert.equal(await section.locator('tbody a').count(),links);
        assert.ok(await section.evaluate(el => el.scrollWidth === el.clientWidth));
        await page.keyboard.press('Escape');
        await page.waitForFunction(() => !document.querySelector('#tag-layouts').open && !location.hash);
      }
      const newResults = JSON.parse(fs.readFileSync(path.join(study,'../nov29-entry-progress/station-results.json'),'utf8'));
      await page.goto(base+'/onboard?test=floor#rack-tests');
      const tests = page.locator('#rack-tests[open]');
      await tests.waitFor();
      assert.equal(await tests.locator('#rack-test-choice option').count(),newResults.length);
      for (const group of newResults) {
        await tests.locator('#rack-test-choice').selectOption(group.id);
        const visible = tests.locator('section:visible');
        assert.equal(await visible.count(),1);
        const links = await visible.getByRole('table',{name:'Matched recordings'}).locator('tbody a').evaluateAll(items => items.map(a => a.href));
        assert.deepEqual(links.map(h => new URL(h).searchParams.get('run')),group.rows.flatMap(r => r.arms.map(a => a.run_id)));
        assert.ok(links.every(h => new URL(h).searchParams.get('camera') === 'policy-head'));
        assert.ok(await visible.evaluate(el => el.scrollWidth===el.clientWidth));
        assert.equal(new URL(page.url()).searchParams.get('test'),group.id);
      }
      const cameras=tests.locator('#rack-test-camera');
      assert.equal(await cameras.locator('option').count(),8);
      await cameras.selectOption('grip');
      const gripLinks=await tests.locator('section:visible .tag-orders a').evaluateAll(items=>items.map(a=>a.href));
      assert.ok(gripLinks.length && gripLinks.every(h=>new URL(h).searchParams.get('camera')==='grip'));
      await page.reload();
      assert.equal(await cameras.inputValue(),'grip');
      assert.equal(new URL(await tests.locator('section:visible .tag-orders a').first().getAttribute('href'),base).searchParams.get('camera'),'grip');
      await page.keyboard.press('Escape');
      await page.waitForFunction(() => !document.querySelector('#rack-tests').open && !location.hash);
      await page.locator('#command-tab').click();
      assert.equal(await page.locator('#config').inputValue(),'head-rgb');
      assert.equal(await page.locator('#order').inputValue(),'');
      assert.deepEqual(errors,[]);
      await page.close();
      console.log(width+' × '+height+' passed, '+original.pairs.length+' original and '+fixed.pairs.length+' fixed-only pairs, eight camera choices.');
    }
  } finally { await browser.close(); }
}
main().catch(error => { console.error(error); process.exitCode=1; });
