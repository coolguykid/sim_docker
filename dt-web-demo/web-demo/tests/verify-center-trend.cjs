/* Independent checks against baseline frames, plus real browser rendering and fallback. */
'use strict';
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),http=require('node:http');
const M=require('../center-model.js'),P=require('../center-projection.js');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
const root=path.resolve(__dirname,'..'),out=path.resolve('output/playwright/center-history-trend-20261114'),report={checks:[],errors:[]};
const check=(name,value)=>{assert(value,name);report.checks.push(name);console.log('PASS '+name);};
for(const [scenario,quality,region]of [['peak','normal','R15'],['normal','missing','R09'],['reserve','missingLayer','R12'],['peak','empty','R04']]){
 const engine=P.createTrend(region,15,300,scenario,quality),actual=[];let frame;while((frame=engine.advance()))actual.push(frame);
 const expected=P.compare(P.capture(15,scenario,300,quality),'baseline').baseline.frames.map(f=>{const cells=f.cells.filter(c=>c.regionId===region);return{t:f.time,layers:[cells,...M.layers.map(l=>cells.filter(c=>c.layerId===l.id))].map(group=>{const {n,speed,flow,density}=M.aggregate(group);return{n,speed,flow,density};})};});
 check('compact trend equals independent baseline frames: '+scenario+' '+quality,JSON.stringify(actual)===JSON.stringify(expected));
}
const long=P.createTrend('R15',0,1800),longFrames=[];let item;while((item=long.advance()))longFrames.push(item);
check('thirty-minute trend has 361 five-second samples',longFrames.length===361&&longFrames.at(-1).t===30);
const server=http.createServer((req,res)=>{const name=decodeURIComponent(new URL(req.url,'http://localhost').pathname),file=path.resolve(root,'.'+(name==='/'?'/index.html':name));if(!file.startsWith(root+path.sep))return res.writeHead(403).end();fs.readFile(file,(error,data)=>{if(error)return res.writeHead(404).end();res.setHeader('Content-Type',name.endsWith('.js')?'application/javascript':name.endsWith('.css')?'text/css':'text/html');res.end(data);});});
(async()=>{
 await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));let browser;
 try{
  fs.mkdirSync(out,{recursive:true});browser=await chromium.launch({headless:true,executablePath:process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE});
  const page=await browser.newPage({viewport:{width:2560,height:1440},reducedMotion:'reduce'});page.on('pageerror',e=>report.errors.push(e.message));
  const url='http://127.0.0.1:'+server.address().port,settle=()=>page.waitForFunction(()=>CenterDemo.forecastLayout()?.dtReady);
  await page.goto(url);await page.evaluate(()=>{S.t=30;S.playing=false;render();});await settle();await page.waitForFunction(()=>CenterHistoryUI.inspect().history?.ready);
  check('all twelve center metric captions show provisional status',await page.locator('.cd-metric-pending').count()===12&&(await page.locator('.cd-metric-pending').allTextContents()).every(t=>t==='（待定）'));
  check('all twelve accessible metric descriptions preserve provisional status',await page.locator('.cd-comparison-charts canvas').evaluateAll(nodes=>nodes.every(el=>el.getAttribute('aria-label').includes('（待定）'))));
  const trend=await page.evaluate(()=>CenterDemo.forecastLayout());
  check('center trend has independent observed DT and future series',trend.observed.length>1&&trend.dt.length>1&&trend.predicted.length>1&&trend.mode==='worker');
  const expected=P.compare(P.capture(trend.anchor,'peak',900),'baseline').baseline.frames.map(f=>({x:f.time,y:M.aggregate(f.cells.filter(c=>c.regionId===trend.regionId)).n}));
  check('browser historical DT is the computed center baseline',JSON.stringify(trend.dt)===JSON.stringify(expected));
  const strokes=await page.evaluate(()=>{const result=[],p=CanvasRenderingContext2D.prototype,stroke=p.stroke;p.stroke=function(...args){if(this.canvas.id==='cdForecastPlot')result.push({color:this.strokeStyle,dash:this.getLineDash()});return stroke.apply(this,args);};try{CenterDemo.resize();}finally{p.stroke=stroke;}return result;});
  check('canvas draws solid blue history and dashed purple prediction',strokes.some(s=>s.color==='#316e91'&&!s.dash.length)&&strokes.some(s=>s.color==='#7556a0'&&s.dash.length===2));
  const legend=await page.locator('#cdForecastLegend i').evaluateAll(nodes=>nodes.map(el=>({color:getComputedStyle(el).borderTopColor,line:getComputedStyle(el).borderTopStyle})));
  check('legend matches green observed blue DT and purple dashed future',JSON.stringify(legend)===JSON.stringify([{color:'rgb(40, 100, 82)',line:'solid'},{color:'rgb(49, 110, 145)',line:'solid'},{color:'rgb(117, 86, 160)',line:'dashed'}]));
  await page.locator('#cdForecast').uncheck();check('hiding the future keeps historical DT',await page.evaluate(()=>CenterDemo.forecastLayout().dt.length>1&&!CenterDemo.forecastLayout().predicted.length)&&await page.locator('#cdTrendFutureLegend').isHidden());await page.locator('#cdForecast').check();
  for(const metric of ['speed','flow','density','n']){
   await page.locator('#cdPredMetric').selectOption(metric);await settle();
   const got=await page.evaluate(()=>CenterDemo.forecastLayout());
   const points=P.compare(P.capture(got.anchor,'peak',900),'baseline').baseline.frames.map(f=>({x:f.time,y:M.aggregate(f.cells.filter(c=>c.regionId===got.regionId))[metric]}));
   check('historical curve matches selected '+metric,JSON.stringify(got.dt)===JSON.stringify(points));
  }
  await page.locator('#cdLayer').selectOption('2');await settle();
  const layer=await page.evaluate(()=>CenterDemo.forecastLayout());const layerPoints=P.compare(P.capture(layer.anchor,'peak',900),'baseline').baseline.frames.map(f=>({x:f.time,y:M.aggregate(f.cells.filter(c=>c.regionId===layer.regionId&&c.layerId==='L3')).n}));
  check('direction layer selection scopes historical DT correctly',JSON.stringify(layer.dt)===JSON.stringify(layerPoints));
  for(const [t,region,scenario,horizon]of [[0,14,'peak','30'],[2,11,'reserve','5'],[60,8,'normal','30']]){
   await page.evaluate(({t,region,scenario})=>{S.t=t;S.region=region;S.scenario=scenario;render();},{t,region,scenario});await page.locator('#cdHorizon').selectOption(horizon);await settle();
   check('history bounds and cache hold at '+t+' minutes',await page.evaluate(()=>{const h=CenterDemo.forecastLayout();return h.cacheSize<=2&&h.dt.length>0&&h.dt.every(p=>p.x>=Math.max(0,h.from)&&p.x<=h.to)&&h.dtError===null;}));
  }
  await page.evaluate(()=>{S.t=30;S.region=14;S.layer='all';S.scenario='peak';render();});await page.locator('#cdHorizon').selectOption('15');await settle();
  await page.waitForFunction(()=>CenterHistoryUI.inspect().history?.ready);await page.evaluate(()=>CenterDemo.presentation(true));
  for(const width of [1920,2560,3840]){
   await page.setViewportSize({width,height:width*9/16});await page.waitForTimeout(100);
   const fit=await page.evaluate(()=>{const labels=[...document.querySelectorAll('.cd-metric-pending')];return labels.every(el=>{const r=el.getBoundingClientRect(),caption=el.closest('figcaption'),c=caption.getBoundingClientRect(),b=caption.querySelector('button').getBoundingClientRect();return r.left>=c.left&&r.right<=b.left&&r.bottom<=c.bottom;})&&[...document.querySelectorAll('.cd-analysis .cd-card')].every(el=>el.scrollHeight<=el.clientHeight+1);});
   check('metric captions units and buttons fit at '+width,fit);
   const legendFit=await page.locator('#cdForecastLegend').evaluate(el=>{const box=el.getBoundingClientRect(),graph=el.parentElement.getBoundingClientRect();return box.bottom<=graph.bottom&&el.scrollWidth<=el.clientWidth;});
   check('historical legend fits its panel at '+width,legendFit);
   if(width===2560)await page.screenshot({path:path.join(out,'center-history-empty-2560.png')});
  }
  await page.setViewportSize({width:2560,height:1440});
  await page.locator('.cd-history-card .dt-chart-zoom').first().click();check('expanded metric title keeps provisional label',(await page.locator('#dtFocusTitle').textContent()).includes('（待定）'));await page.keyboard.press('Escape');
  const before=await page.evaluate(()=>CenterDemo.forecastLayout().dt);await page.locator('#cdProjectionHorizon').selectOption('600');await page.locator('#cdProjectionRun').click();await page.waitForFunction(()=>CenterProjectionUI.active());await settle();
  const projected=await page.evaluate(()=>CenterDemo.forecastLayout());
  check('manual future replay retains the historical curve at its source time',projected.to===30&&projected.dt.every(p=>p.x<=30)&&projected.predicted.at(-1).x===40&&before.length>projected.dt.length);
  check('recorded effectiveness labels remain provisional',await page.locator('.cd-policy-card canvas').evaluateAll(nodes=>nodes.every(el=>el.getAttribute('aria-label').includes('（待定）'))));
  await page.screenshot({path:path.join(out,'center-history-recorded-2560.png')});
  for(const kind of ['constructor','runtime']){
   const fallback=await browser.newPage();fallback.on('pageerror',e=>report.errors.push(e.message));
   if(kind==='constructor')await fallback.addInitScript(()=>{window.Worker=function(){throw Error('forced worker failure');};});else await fallback.route('**/center-trend-worker.js',route=>route.fulfill({contentType:'application/javascript',body:'throw Error("forced trend worker failure");'}));
   await fallback.goto(url);await fallback.evaluate(()=>{S.t=1;S.playing=false;render();});await fallback.waitForFunction(()=>CenterDemo.forecastLayout()?.dtReady);
   check('trend falls back after worker '+kind+' failure',await fallback.evaluate(()=>{const h=CenterDemo.forecastLayout();return h.mode==='cooperative'&&h.dt.length===13&&h.dtError===null;}));await fallback.close();
  }
  check('no browser errors',report.errors.length===0);report.result='PASS';console.log('PASS '+report.checks.length+' center trend checks');
 }finally{fs.writeFileSync(path.join(out,'report.json'),JSON.stringify(report,null,2));await browser?.close();await new Promise(resolve=>server.close(resolve));}
})().catch(error=>{console.error(error);process.exitCode=1;});
