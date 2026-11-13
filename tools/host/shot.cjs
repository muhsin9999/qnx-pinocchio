// Screenshot a page at given times: node tools/host/shot.cjs <url> <outprefix> <seconds...>
// Needs Playwright (PLAYWRIGHT_MODULE=/path/to/node_modules/playwright).
const { chromium } = require(process.env.PLAYWRIGHT_MODULE || 'playwright');
(async () => {
  const [url, out, ...times] = process.argv.slice(2);
  const b = await chromium.launch({ headless: true, args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const p = await b.newPage({ viewport: { width: +(process.env.VW || 1440), height: +(process.env.VH || 860) } });
  p.on('console', (m) => { if (m.type() === 'error') console.log('console:', m.text()); });
  p.on('pageerror', (e) => console.log('pageerror:', e.message));
  await p.goto(url);
  let t = 0;
  for (const s of times.map(Number)) {
    await p.waitForTimeout((s - t) * 1000); t = s;
    await p.screenshot({ path: `${out}-${s}s.png` });
  }
  await b.close();
})();
