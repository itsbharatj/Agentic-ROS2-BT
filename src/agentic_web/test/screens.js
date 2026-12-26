// node screens.js <base url or export .html> <out dir> [run:episode_bt run:episode_only]   Screenshots and checks in Chromium.
const {chromium} = require('playwright');
const [base, out, bt, only] = process.argv.slice(2);
const isFile = base.endsWith('.html');
(async () => {
  const b = await chromium.launch();
  const problems = [], shots = [];
  for (const [size, width, height] of [['desktop', 1280, 900], ['phone', 390, 844]]) {
    for (const theme of ['light', 'dark']) {
      const ctx = await b.newContext({viewport: {width, height}, colorScheme: theme});
      const p = await ctx.newPage();
      p.on('pageerror', e => problems.push(`${size} ${theme}: ${e.message}`));
      p.on('console', m => { if (m.type() === 'error' && !/404/.test(m.text())) problems.push(`${size} ${theme} console: ${m.text()}`); });
      p.on('dialog', d => { problems.push('a script from the logs ran: ' + d.message()); d.dismiss(); });
      p.on('request', r => { if (!r.url().startsWith(isFile ? 'file:' : base) && !/^(data|blob):/.test(r.url())) problems.push('external request ' + r.url()); });
      const url = h => (isFile ? 'file://' + base : base + '/') + h;
      const views = [['runs', '#/'], ['run', `#/run/${bt.split(':')[0]}`], ['episode_bt', `#/episode/${bt}`], ['episode_only', `#/episode/${only}`], ['compare', '#/compare'], ...(isFile ? [] : [['live', '#/live']])];
      for (const [name, hash] of views) {
        await p.goto(url(hash));
        await p.reload();
        await p.waitForSelector('main h1', {timeout: 8000}).catch(() => problems.push(`${name}: no heading`));
        await p.waitForTimeout(500);
        if (name === 'episode_bt') {  // go to a failed grasp through the slider
          await p.locator('.scrub button', {hasText: 'Back'}).click();
          await p.locator('tr.pick', {hasText: 'missed_grasp'}).first().click();
          await p.waitForTimeout(300);
          if (!await p.locator('.node.RUNNING').count()) problems.push('scrubbing shows no running node');
        }
        if (name === 'episode_only') { await p.locator('tr.pick', {hasText: 'VLM'}).nth(1).click(); await p.waitForTimeout(500); }
        if (name === 'episode_bt' && theme === 'dark') { await p.locator('tr.pick', {hasText: 'locate'}).first().click(); await p.waitForTimeout(500); }
        const wide = await p.evaluate(() => document.documentElement.scrollWidth - innerWidth);
        if (wide > 0) problems.push(`${size} ${name}: page is ${wide}px too wide`);
        const f = `${out}/${isFile ? 'export' : 'server'}_${name}_${size}_${theme}.png`;
        await p.screenshot({path: f, fullPage: true});
        shots.push(f);
      }
      await ctx.close();
    }
  }
  await b.close();
  console.log(JSON.stringify({shots: shots.length, problems}, null, 1));
  process.exit(problems.length ? 1 : 0);
})();
