// Runs the bundled make_water_reference.ts in headless Chromium (WebGL2 on its software renderer)
// and writes data/water_ref.f32.   node run_water_reference.mjs <bundle.js> <data dir>
import { createRequire } from 'node:module';
const { chromium } = createRequire(import.meta.url)('playwright');
import { readFileSync, writeFileSync } from 'node:fs';

const [bundle, dataDir] = process.argv.slice(2);
const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
const page = await browser.newPage();
page.on('console', (m) => console.log('page:', m.text()));
page.on('pageerror', (e) => console.log('page error:', e.message));
await page.setContent('<!doctype html><html><body></body></html>');
await page.addScriptTag({ content: readFileSync(bundle, 'utf8') });
const t0 = Date.now();
const b64 = await page.evaluate(() => window.makeWaterReference(), undefined, { timeout: 0 });
const buf = Buffer.from(b64, 'base64');
writeFileSync(`${dataDir}/water_ref.f32`, buf);
console.log(`water_ref.f32: ${buf.length / 4} floats in ${((Date.now() - t0) / 1000).toFixed(1)} s`);
await browser.close();
