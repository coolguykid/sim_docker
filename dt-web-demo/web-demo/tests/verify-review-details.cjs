/* Targeted 16:9 review details, including Canvas text and real pending history. */
'use strict';
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),http=require('node:http');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
const root=path.resolve(__dirname,'..'),out=path.resolve(process.env.DT_REVIEW_OUTPUT||path.resolve(root,'../output/playwright/review-details-20261104'));
const server=http.createServer((req,res)=>{const url=decodeURIComponent(new URL(req.url,'http://localhost').pathname),file=path.resolve(root,'.'+(url==='/'?'/index.html':url));if(!file.startsWith(root+path.sep))return res.writeHead(403).end();fs.readFile(file,(error,data)=>{if(error)return res.writeHead(404).end();res.setHeader('Content-Type',url.endsWith('.js')?'application/javascript':url.endsWith('.css')?'text/css':'text/html');res.end(data);});});
(async()=>{
 await new Promise((resolve,reject)=>{server.once('error',reject);server.listen(Number(process.env.DT_REVIEW_PORT)||18773,'127.0.0.1',resolve);});let browser;
 const report={checks:[],errors:[]};const check=(name,value)=>{assert(value,name);report.checks.push(name);console.log('PASS '+name);};
 try{
  fs.mkdirSync(out,{recursive:true});browser=await chromium.launch({headless:true,executablePath:process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE});
  const page=await browser.newPage({viewport:{width:2560,height:1440},reducedMotion:'reduce'});page.on('pageerror',error=>report.errors.push(error.message));
  await page.goto('http://127.0.0.1:'+server.address().port);await page.evaluate(()=>{S.playing=false;S.t=30;render();CenterDemo.presentation(true);});
  await page.waitForFunction(()=>CenterHistoryUI.inspect().history?.ready);
  check('center heatmap and drone controls are removed',await page.locator('#cdHeat,.cd-heat-card,#cdArrows,.cd-scene-hint').count()===0);
  const scene=await page.evaluate(()=>{const proto=CanvasRenderingContext2D.prototype,original=proto.arc,radii=[];proto.arc=function(x,y,r,...args){if(this.canvas.id==='cdScene')radii.push(r);return original.call(this,x,y,r,...args);};try{CenterDemo.resize();}finally{proto.arc=original;}return{radii,scale:document.querySelector('#centerDemo').getBoundingClientRect().width/1920,info:CenterDemo.inspect()};});
  check('center topology retains all regions/layers and draws no aircraft dots',scene.info.sceneHits>=216&&scene.info.sceneVehicles.length===0&&scene.radii.length>0&&scene.radii.every(r=>r>=3*scene.scale));
  check('topology scene fills the overview height',await page.locator('.cd-scene-card').evaluate(scene=>Math.abs(scene.getBoundingClientRect().height-scene.parentElement.getBoundingClientRect().height)<1));
  const forecastText=()=>page.evaluate(()=>{const texts=[],original=CanvasRenderingContext2D.prototype.fillText;CanvasRenderingContext2D.prototype.fillText=function(value,...args){if(this.canvas.id==='cdForecastPlot')texts.push(String(value));return original.call(this,value,...args);};try{CenterDemo.resize();}finally{CanvasRenderingContext2D.prototype.fillText=original;}return texts;});
  check('presentation forecast removes the three in-chart labels',!(await forecastText()).some(t=>['模拟历史','模拟预测','起报'].includes(t)));
  check('forecast accessible description keeps history and prediction semantics',(await page.locator('#cdForecastPlot').getAttribute('aria-label')).includes('模拟历史'));
  const geometry=await page.evaluate(()=>CenterModel.regions.map(region=>({model:region.polygon,display:CenterDemo.sceneRegion(region)})));
  check('center uses equal square regions with uniform gutters and aligned layer cells',geometry.length===36&&geometry.every(({display:{center,polygon}},i)=>polygon.every((p,j)=>Math.hypot(p.x-polygon[(j+1)%4].x,p.y-polygon[(j+1)%4].y)===780)&&center.x===(i%6-2.5)*900&&center.y===(Math.floor(i/6)-2.5)*900));
  check('selected center retains only 216 region cells, without transfer-arrow hit targets',scene.info.sceneHits===216);
  await page.screenshot({path:path.join(out,'center-2560.png')});
  await page.locator('#cdSlideEnterRegion').click();
  check('regional destination remains in 16:9',await page.locator('#rdViewToggle').getAttribute('aria-pressed')==='true');
  await page.evaluate(()=>{S.t=60;S.playing=false;render();});
  check('test reaches actual pending history state',await page.locator('#rdHistoryMessage').getAttribute('data-state')==='pending');
  check('pending computation text is hidden in regional presentation',!await page.locator('#rdHistoryMessage').isVisible());
  await page.screenshot({path:path.join(out,'region-pending-2560.png')});
  await page.waitForFunction(()=>RegionEvaluation.inspect().history?.ready);
  await page.evaluate(()=>{S.t=30;render();});await page.waitForFunction(()=>RegionEvaluation.inspect().history?.ready);
  await page.waitForFunction(()=>RegionDemo.inspect().historyChart?.dtReady);
  const history=await page.evaluate(()=>RegionDemo.inspect().historyChart);
  check('object quantity history has independent observed, historical DT and predicted series',history.metric==='count'&&history.observed.length>1&&history.dt.length>1&&history.predicted.length>1&&history.dt.every(p=>p.t>=history.from&&p.t<=history.to));
  const expected=await page.evaluate(({anchor,objectId,from,to})=>BranchSimulation.simulate(RegionDemo.captureBranch(360,{preserveView:true,time:anchor}),false).frames.filter(f=>anchor+f.elapsed>=Math.max(0,from)&&anchor+f.elapsed<=to).map(f=>({t:anchor+f.elapsed,y:f.states[objectId]?.n??null})),{anchor:history.dtAnchor,objectId:history.objectId,from:history.from,to:history.to});
  check('historical DT quantities equal the existing baseline simulator',JSON.stringify(history.dt)===JSON.stringify(expected));
  const blue=await page.evaluate(()=>{const proto=CanvasRenderingContext2D.prototype,original=proto.stroke,lines=[];proto.stroke=function(...args){if(this.canvas.id==='rdHistory'&&this.strokeStyle==='#316e91')lines.push(this.getLineDash());return original.apply(this,args);};try{RegionDemo.resize();}finally{proto.stroke=original;}return lines;});
  check('historical DT is rendered as a blue solid line',blue.length===1&&blue[0].length===0);
  const objectLegend=await page.locator('#rdObjectHistoryLegend').evaluate(el=>[...el.children].map(item=>({text:item.textContent.trim(),color:getComputedStyle(item.querySelector('i')).borderTopColor,line:getComputedStyle(item.querySelector('i')).borderTopStyle})));
  check('object legend identifies green observed, blue DT and purple dashed prediction',JSON.stringify(objectLegend.map(i=>[i.color,i.line]))===JSON.stringify([['rgb(56, 125, 105)','solid'],['rgb(49, 110, 145)','solid'],['rgb(117, 86, 160)','dashed']]));
  await page.keyboard.press('Escape');
  await page.locator('#rdPrediction').uncheck();
  check('hiding future prediction preserves historical DT',await page.evaluate(()=>RegionDemo.inspect().historyChart.dt.length>1&&RegionDemo.inspect().historyChart.predicted.length===0));
  await page.locator('#rdPrediction').check();
  await page.locator('[data-chart="speed"]').click();
  check('historical quantity DT is hidden on other metric tabs',await page.locator('#rdHistoryDtLegend').isHidden()&&await page.evaluate(()=>RegionDemo.inspect().historyChart.dt.length===0));
  await page.locator('[data-chart="count"]').click();
  for(const [minute,region,scenario] of [[0,0,'peak'],[20,1,'peak'],[20,1,'reserve'],[30,14,'peak']]){
    await page.evaluate(({minute,region,scenario})=>{S.t=minute;S.region=region;S.scenario=scenario;render();},{minute,region,scenario});
    await page.locator('[data-focus="overview"]').click();
    await page.waitForFunction(()=>RegionDemo.inspect().historyChart?.dtReady);
    const state=await page.evaluate(()=>RegionDemo.inspect());
    check('object DT remains scoped and clipped at '+minute+'m '+region+' '+scenario,state.historyChart.to===minute*60&&state.historyChart.dt.every(p=>p.t>=Math.max(0,minute*60-180)&&p.t<=minute*60));
  }
  await page.waitForFunction(()=>RegionEvaluation.inspect().history?.ready);
  await page.locator('#rdViewToggle').click();
  await page.screenshot({path:path.join(out,'region-layout-check-2560.png')});
  check('all twelve performance metrics include the pending label',await page.locator('.rd-metric-pending').count()===12&&(await page.locator('.rd-metric-pending').allTextContents()).every(text=>text==='（待定）'));
  for(const width of [1920,2560,3840]){
    await page.setViewportSize({width,height:width*9/16});
    const fit=await page.locator('.rd-metric-pending').evaluateAll(labels=>labels.every(label=>{const r=label.getBoundingClientRect(),caption=label.closest('figcaption'),c=caption.getBoundingClientRect(),button=caption.querySelector('button')?.getBoundingClientRect();return r.left>=c.left&&r.right<=c.right&&(!button||r.right<=button.left)&&r.bottom<=c.bottom;}));
    check('pending metric labels fit without zoom-button overlap at '+width,fit);
    const fits=await page.locator('#rdObjectHistoryLegend').evaluate(el=>{const panel=el.closest('.panel').getBoundingClientRect(),r=el.parentElement.getBoundingClientRect(),timeline=document.querySelector('.rd-time').getBoundingClientRect();return r.bottom<=panel.bottom&&r.right<=panel.right&&timeline.top-panel.bottom>=7.5*document.querySelector('#regionalDemo').getBoundingClientRect().width/1920;});
    check('object history legend and caption fit above timeline at '+width,fits);
  }
  await page.setViewportSize({width:2560,height:1440});
  const legend=await page.locator('.rd-limits-legend').evaluate(el=>[...el.children].map(item=>{const style=getComputedStyle(item.querySelector('i'));return{text:item.textContent.trim(),color:style.borderTopColor,line:style.borderTopStyle};}));
  report.legend=legend;
  check('constraint legend lists all four exact line meanings',JSON.stringify(legend.map(i=>i.text))===JSON.stringify(['安全距离下限 · m','运行最小纵向间距 · m','速度上限 · m/s','运行最高速度 · m/s']));
  check('constraint legend matches chart gold/blue and dashed/solid styles',JSON.stringify(legend.map(i=>[i.color,i.line]))===JSON.stringify([['rgb(172, 123, 44)','dashed'],['rgb(172, 123, 44)','solid'],['rgb(49, 110, 145)','dashed'],['rgb(49, 110, 145)','solid']]));
  for(const minute of [20,40]){
   await page.evaluate(minute=>{S.t=minute;render();},minute);
   const strokes=await page.evaluate(()=>{
    const proto=CanvasRenderingContext2D.prototype,original={beginPath:proto.beginPath,moveTo:proto.moveTo,lineTo:proto.lineTo,stroke:proto.stroke},lines=[];let points=[];
    proto.beginPath=function(...args){if(this.canvas.id==='rdLimits')points=[];return original.beginPath.apply(this,args);};
    for(const method of ['moveTo','lineTo'])proto[method]=function(x,y){if(this.canvas.id==='rdLimits')points.push({x,y});return original[method].call(this,x,y);};
    proto.stroke=function(...args){if(this.canvas.id==='rdLimits'&&this.getLineDash().length&&['#ac7b2c','#316e91'].includes(this.strokeStyle))lines.push({color:this.strokeStyle,points:points.slice()});return original.stroke.apply(this,args);};
    try{RegionDemo.resize();}finally{Object.assign(proto,original);}
    return lines;
   });
   const distance=strokes.find(s=>s.color==='#ac7b2c'),speed=strokes.find(s=>s.color==='#316e91');
   check('both constraint dashed lines stay separately visible at minute '+minute,distance?.points.length>1&&speed?.points.length>1&&Math.abs(distance.points.at(-1).y-speed.points.at(-1).y)>3);
   await page.screenshot({path:path.join(out,'region-constraints-'+minute+'-2560.png')});
  }
  await page.evaluate(()=>{S.t=30;render();});await page.waitForFunction(()=>RegionEvaluation.inspect().history?.ready);
  const fit=await page.locator('.rd-limits-legend').evaluate(el=>{const panel=el.closest('.panel').getBoundingClientRect(),timeline=document.querySelector('.rd-time').getBoundingClientRect(),children=[...el.querySelectorAll('span'),document.querySelector('#rdLimitsNote')].map(i=>{const r=i.getBoundingClientRect();return{x:r.x,y:r.y,right:r.right,bottom:r.bottom};});return{children,panel:{x:panel.x,y:panel.y,right:panel.right,bottom:panel.bottom},timelineTop:timeline.top};});
  check('legend and current values fit their panel above timeline',fit.children.every(r=>r.x>=fit.panel.x&&r.right<=fit.panel.right&&r.bottom<=fit.panel.bottom)&&fit.panel.bottom<fit.timelineTop);
  await page.waitForFunction(()=>RegionDemo.inspect().historyChart?.dtReady);
  await page.screenshot({path:path.join(out,'region-2560.png')});
  await page.locator('#rdSlideEnterCenter').click();await page.keyboard.press('Escape');
  check('desktop forecast retains the historical legend and origin marker',(await page.locator('#cdForecastLegend').textContent()).includes('历史DT推演（模拟）')&&(await forecastText()).includes('起报'));
  check('no browser errors',report.errors.length===0);report.result='PASS';console.log('PASS '+report.checks.length+' review detail checks at 2560x1440');
 }finally{fs.writeFileSync(path.join(out,'report.json'),JSON.stringify(report,null,2));await browser?.close();await new Promise(resolve=>server.close(resolve));}
})().catch(error=>{console.error(error);process.exitCode=1;});
