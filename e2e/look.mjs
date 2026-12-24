import { chromium } from 'playwright';
const b = await chromium.launch({ channel: 'chrome', args: ['--ignore-gpu-blocklist'] }), p = await b.newPage({ viewport: { width: 1600, height: 900 } }); p.setDefaultTimeout(8000);
const done = async () => { await p.waitForTimeout(500); await p.waitForFunction(() => { const s = studio.get(); return s.result && !s.busy && !s.stale; }, null, { timeout: 40000 }); };
try {
await p.goto(process.argv[2]); await done(); await p.click('.lside >> text="ThreeTipStartLoaded"'); await done(); await p.evaluate(() => studio.set({ time: 6 })); await p.waitForTimeout(6000); await p.screenshot({ path: 'shots/look-1.png' });
await p.click('main >> text=Top'); await p.click('.rside nav >> text=Problems'); await p.click('.lside nav >> text=Robot'); await p.waitForTimeout(500); await p.screenshot({ path: 'shots/look-2.png' });
await p.click('.rside nav >> text=Graphs'); await p.click('.lside nav >> text=Field'); await p.setViewportSize({ width: 1280, height: 720 }); await p.waitForTimeout(500); await p.screenshot({ path: 'shots/look-3.png' });
} catch (e) { console.log(String(e).slice(0, 400)); await p.screenshot({ path: 'shots/look-fail.png' }); }
await b.close();
