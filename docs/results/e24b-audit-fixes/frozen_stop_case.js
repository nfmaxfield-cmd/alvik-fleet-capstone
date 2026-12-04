// (e24b, simulator only) Audit finding 1: the page with a FROZEN server (SIGSTOP: requests hang, they do not fail).
// Mission Control must be running in practice mode at BASE; MC_PID is its process id (only that PID is signalled).
//   node frozen_stop_case.js BASE OUT_DIR MC_PID TAG
// Steps: a typed order with an unknown sticker + Start (must be refused, naming it); a practice Visit points run;
// freeze the server; read the band; press STOP; read the bar after 1.5 s and after 6 s; thaw; STOP for real.
// Prints one JSON line and saves screenshots TAG-*.png. Works on the page before e24b too (the "before" evidence).
// Changelog: 2026-12-04e24b first version (after the audit's pw/run.js).
const { chromium } = require('playwright');
const http = require('http');
const BASE = process.argv[2], OUT = process.argv[3], MCPID = +process.argv[4], TAG = process.argv[5] || 'case';
function api(p, body) { return new Promise((res) => { const d = body ? JSON.stringify(body) : null;
  const r = http.request(BASE + p, { method: body ? 'POST' : 'GET', headers: d ? { 'Content-Type': 'application/json', 'Content-Length': Buffer.byteLength(d) } : {}, timeout: 20000 },
    (x) => { let s = ''; x.on('data', c => s += c); x.on('end', () => { try { res(JSON.parse(s)); } catch (e) { res({ raw: s.slice(0, 200) }); } }); });
  r.on('error', e => res({ error: String(e) })); r.on('timeout', () => { r.destroy(); res({ error: 'timeout' }); }); if (d) r.write(d); r.end(); }); }
const txt = (page, id) => page.evaluate((i) => { const e = document.getElementById(i); return e ? e.innerText.replace(/\s+/g, ' ').slice(0, 700) : null; }, id);
const bandOn = (page) => page.evaluate(() => { const b = document.getElementById('deadband'); return !!b && b.className.includes('on'); });
(async () => {
  const R = { tag: TAG };
  const browser = await chromium.launch();
  const page = await (await browser.newContext({ viewport: { width: 1366, height: 768 } })).newPage();
  const ph = await (await browser.newContext({ viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true })).newPage();
  const errs = []; for (const p of [page, ph]) { p.on('pageerror', e => errs.push(String(e).slice(0, 200))); p.on('dialog', d => d.accept()); }
  await page.goto(BASE + '/', { waitUntil: 'domcontentloaded' }); await page.waitForTimeout(2500);
  await page.click('button[data-k=visit]'); await page.waitForTimeout(1500);
  // 1. an order typed with one unknown sticker, then Start (without "Use it")
  await page.fill('#vptype', 'P01,P99'); await page.click('#start'); await page.waitForTimeout(1500);
  if (await page.$('#startyes')) await page.click('#startyes').catch(() => {});
  await page.waitForTimeout(3000);
  let st = (await api('/api/start')).status || {};
  R.unknown_sticker = { toast: await txt(page, 'toasts'), run_started: !!st.running, kind: st.kind || null };
  await page.screenshot({ path: `${OUT}/${TAG}-1-unknown-sticker.png` });
  if (st.running) { await api('/api/start/stop', {}); for (let i = 0; i < 60; i++) { await page.waitForTimeout(1000); st = (await api('/api/start')).status || {}; if (!st.running) break; } }
  // 1b. the server's own refusal, then what "Run again" would run
  const ref = await api('/api/start/run', { kind: 'visit', attended: false, clear_space: true, order: 'P01,P99' });
  R.server_refusal = ref.error || ref; R.run_again_after_refusal = ((await api('/api/start')).last_order || {}).words || null;
  // 2. a practice run with two short lists
  await page.reload({ waitUntil: 'domcontentloaded' }); await page.waitForTimeout(2500);
  R.bar_after_refusal = await txt(page, 'runbar');
  if (await page.$('#newrun')) { await page.click('#newrun'); await page.waitForTimeout(800); }
  await page.click('button[data-k=visit]', { timeout: 8000 }).catch(() => {}); await page.waitForTimeout(1200);
  await page.fill('#vptype', 'Alpha:P01,P02,P03;Bravo:P21,P22,P23'); await page.click('#vptypego'); await page.waitForTimeout(800);
  // phone: the list sheet open and a message on screen: do they overlap?
  await ph.goto(BASE + '/', { waitUntil: 'domcontentloaded' }); await ph.waitForTimeout(2500);
  if (await ph.$('#newrun')) { await ph.click('#newrun').catch(() => {}); await ph.waitForTimeout(800); }
  await ph.selectOption('#kindsel', 'visit').catch(() => {}); await ph.waitForTimeout(1200);
  R.phone_has_sheet_button = !!(await ph.$('#sheetbtn'));
  if (await ph.$('#sheetbtn')) { await ph.click('#sheetbtn'); await ph.waitForTimeout(500);
    await ph.evaluate(() => flash('A message while the list sheet is open')); await ph.waitForTimeout(400);
    R.phone_toast_over_sheet = await ph.evaluate(() => { const t = document.querySelector('#toasts .toast'), s = document.querySelector('.runbar.sheet .planlists');
      if (!t || !s) return { toast: !!t, sheet: !!s }; const a = t.getBoundingClientRect(), b = s.getBoundingClientRect();
      return { overlap: !(a.bottom <= b.top || a.top >= b.bottom), toast_top: Math.round(a.top), sheet_top: Math.round(b.top) }; });
    await ph.screenshot({ path: `${OUT}/${TAG}-2-phone-sheet-toast.png` }); await ph.click('#sheetbtn').catch(() => {}); }
  await page.click('#start'); await page.waitForTimeout(1500); if (await page.$('#startyes')) await page.click('#startyes').catch(() => {});
  let phase = '';
  for (let i = 0; i < 60; i++) { await page.waitForTimeout(3000); phase = (await txt(page, 'phase')) || ''; if (/Driving/.test(phase)) break; }
  R.phase_before_freeze = phase;
  // how quickly the server answers when it is well (for the timeout's derivation)
  const ts = []; for (let i = 0; i < 20; i++) { const t0 = Date.now(); await api('/api/start'); ts.push(Date.now() - t0); }
  ts.sort((a, b) => a - b); R.api_start_ms = { median: ts[10], max: ts[19] };
  // 3. freeze the server (requests hang), wait, read the band
  process.kill(MCPID, 'SIGSTOP');
  await page.waitForTimeout(7000);
  R.frozen_7s = { band_on: await bandOn(page), band: await txt(page, 'deadband') };
  await page.screenshot({ path: `${OUT}/${TAG}-3-frozen-band.png` });
  // 4. STOP while frozen
  await page.click('#stoptop').catch(e => { R.stop_click_err = String(e).slice(0, 100); });
  await page.waitForTimeout(1500);
  R.stop_frozen_1s = { runbar: await txt(page, 'runbar') };
  await page.screenshot({ path: `${OUT}/${TAG}-4-stop-asking.png` });
  await page.waitForTimeout(4500);
  R.stop_frozen_6s = { runbar: await txt(page, 'runbar'), toast: await txt(page, 'toasts'), band_on: await bandOn(page) };
  R.says_stop_sent_while_frozen = /STOP sent/.test((R.stop_frozen_1s.runbar || '') + (R.stop_frozen_6s.runbar || '') + (R.stop_frozen_6s.toast || ''));
  await page.screenshot({ path: `${OUT}/${TAG}-5-stop-frozen.png` });
  // 5. thaw: the band goes, and a STOP now is answered
  process.kill(MCPID, 'SIGCONT'); await page.waitForTimeout(5000);
  st = (await api('/api/start')).status || {};
  R.after_thaw = { running: !!st.running, stopping: !!st.stopping, band_on: await bandOn(page), runbar: await txt(page, 'runbar') };
  if (st.running && !st.stopping) { await page.click('#stoptop'); await page.waitForTimeout(1200); }
  R.stop_answered = { runbar: await txt(page, 'runbar'), toast: await txt(page, 'toasts') };
  await page.screenshot({ path: `${OUT}/${TAG}-6-stop-answered.png` });
  for (let i = 0; i < 60; i++) { await page.waitForTimeout(1000); st = (await api('/api/start')).status || {}; if (!st.running) break; }
  await page.waitForTimeout(3000);
  R.ended = { running: !!st.running, endcard: ((await txt(page, 'endcard')) || '').slice(0, 160) };
  R.page_errors = errs;
  console.log(JSON.stringify(R));
  await browser.close();
})();
