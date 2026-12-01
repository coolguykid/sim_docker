/* Coordinated layer display contract: geometry, picking, isolation and desktop fit. */
'use strict';
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),http=require('node:http');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
const root=path.resolve(__dirname,'..'),out=path.resolve(process.env.DT_LAYER_OUTPUT||'output/playwright/center-layer-switch-20261114');
const server=http.createServer((req,res)=>{const name=decodeURIComponent(new URL(req.url,'http://localhost').pathname),file=path.resolve(root,'.'+(name==='/'?'/index.html':name));if(!file.startsWith(root+path.sep))return res.writeHead(403).end();fs.readFile(file,(error,data)=>{if(error)return res.writeHead(404).end();res.setHeader('Content-Type',name.endsWith('.js')?'application/javascript':name.endsWith('.css')?'text/css':'text/html');res.end(data);});});
(async()=>{
 await new Promise(resolve=>server.listen(18775,'127.0.0.1',resolve));let browser;const report={checks:[],errors:[],layouts:[]};
 const check=(name,ok)=>{assert(ok,name);report.checks.push(name);console.log('PASS '+name);};
 try{
  fs.mkdirSync(out,{recursive:true});browser=await chromium.launch({headless:true,executablePath:process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE});
  const page=await browser.newPage({viewport:{width:2560,height:1440},reducedMotion:'reduce'});page.on('pageerror',error=>report.errors.push(error.message));
  await page.goto('http://127.0.0.1:'+server.address().port);await page.evaluate(()=>{S.t=30;S.playing=false;render();});
  await page.waitForFunction(()=>CenterHistoryUI.inspect().history?.ready);
  const pick=async(region,layer,hover=false)=>{const point=await page.evaluate(({region,layer})=>{const box=document.querySelector('#cdScene').getBoundingClientRect(),cell=CenterDemo.sceneLayout().cells.find(cell=>cell.region===region&&cell.layer===layer);if(!cell)throw Error('cell not visible');return{x:box.x+(cell.polygon[0].x+cell.polygon[2].x)/2,y:box.y+(cell.polygon[0].y+cell.polygon[2].y)/2};},{region,layer});if(hover)await page.mouse.move(point.x,point.y);else await page.mouse.click(point.x,point.y);};
  check('original display is the default with its button active',await page.locator('#cdView').inputValue()==='layers'&&await page.locator('#cdSceneOriginal').getAttribute('aria-pressed')==='true'&&await page.locator('#cdSceneMultiples').getAttribute('aria-pressed')==='false');
  const originalState=await page.evaluate(()=>({t:S.t,region:S.region,scenario:S.scenario,layer:S.layer}));
  await page.locator('#cdSceneMultiples').click();
  check('display switch preserves time region scenario and layer',await page.evaluate(before=>S.t===before.t&&S.region===before.region&&S.scenario===before.scenario&&S.layer===before.layer,originalState));
  check('parallel button is active after switching',await page.locator('#cdSceneOriginal').getAttribute('aria-pressed')==='false'&&await page.locator('#cdSceneMultiples').getAttribute('aria-pressed')==='true');
  check('parallel button opens six independent layer maps',await page.locator('#cdView').inputValue()==='multiples'&&await page.locator('.cd-layer-open:visible').count()===6);
  check('desktop overview has all 216 cells',await page.evaluate(()=>CenterDemo.sceneLayout().cells.length===216));
  for(const width of [1920,2560,3840]){
   await page.setViewportSize({width,height:width*9/16});await page.waitForTimeout(100);
   const normal=await page.evaluate(()=>{const {panels,cells}=CenterDemo.sceneLayout();return{count:cells.length,size:cells[0].polygon[2].x-cells[0].polygon[0].x,panels:panels.length};});
   check('desktop maps remain readable with all cells at '+width,normal.count===216&&normal.panels===6&&normal.size>=25);
   if(width===2560)await page.screenshot({path:path.join(out,'center-desktop-2560.png')});
  }
  await page.evaluate(()=>CenterDemo.presentation(true));
  for(const width of [1920,2560,3840]){
   await page.setViewportSize({width,height:width*9/16});await page.waitForTimeout(100);await page.mouse.move(0,0);
   const layout=await page.evaluate(()=>{const canvas=document.querySelector('#cdScene'),r=canvas.getBoundingClientRect(),scale=document.querySelector('#centerDemo').getBoundingClientRect().width/1920,data=CenterDemo.sceneLayout();return{width:r.width,height:r.height,scale,panels:data.panels,cells:data.cells,headers:[...document.querySelectorAll('.cd-layer-open')].filter(el=>!el.hidden).map(el=>{const b=el.getBoundingClientRect();return{x:b.x-r.x,y:b.y-r.y,width:b.width,height:b.height};})};});
   check('all layers and 216 cells fit the scene at '+width,layout.panels.length===6&&layout.cells.length===216&&layout.panels.every(p=>p.x>=0&&p.y>=0&&p.x+p.width<=layout.width+.1&&p.y+p.height<=layout.height+.1));
   check('layers have equal map scale and no overlap at '+width,layout.panels.every(p=>Math.abs(p.unit-layout.panels[0].unit)<1e-8)&&layout.panels.every((p,i)=>layout.panels.slice(i+1).every(q=>p.x+p.width<=q.x||q.x+q.width<=p.x||p.y+p.height<=q.y||q.y+q.height<=p.y)));
   check('all 216 region squares are readable and unclipped at '+width,layout.cells.every(cell=>{const a=cell.polygon[0],b=cell.polygon[2];return Math.abs((b.x-a.x)-(b.y-a.y))<.01&&(b.x-a.x)/layout.scale>=28;}));
   check('layer headers fit above their maps at '+width,layout.headers.every((r,i)=>{const p=layout.panels[i];return r.x>=p.x-.1&&r.x+r.width<=p.x+p.width+.1&&r.y+r.height<=p.plot.y;}));
   const controls=await page.evaluate(()=>{const a=document.querySelector('#cdSceneOriginal').getBoundingClientRect(),b=document.querySelector('#cdSceneMultiples').getBoundingClientRect(),head=document.querySelector('.cd-scene-card .cd-head').getBoundingClientRect(),title=document.querySelector('.cd-scene-card .cd-head>div').getBoundingClientRect();return a.left>=title.right&&a.right<=b.left&&b.right<=head.right&&a.top>=head.top&&b.bottom<=head.bottom;});
   check('switch buttons fit without title overlap at '+width,controls);
   report.layouts.push({width,cellSize:(layout.cells[0].polygon[2].x-layout.cells[0].polygon[0].x)/layout.scale});
   await page.screenshot({path:path.join(out,'center-six-layers-'+width+'.png')});
  }
  await page.setViewportSize({width:2560,height:1440});
  await page.evaluate(()=>new Promise(resolve=>requestAnimationFrame(()=>{CenterDemo.resize();resolve();})));
  await pick(21,3,true);
  check('hover links the same region across six layers',await page.evaluate(()=>CenterDemo.sceneLayout().hoverRegion===21&&CenterDemo.sceneLayout().cells.filter(cell=>cell.region===21).length===6));
  const linkedStrokes=await page.evaluate(()=>{let strokes=0;const proto=CanvasRenderingContext2D.prototype,original=proto.stroke;proto.stroke=function(...args){if(this.canvas.id==='cdScene'&&this.strokeStyle==='#316e91'&&this.lineWidth>2)strokes++;return original.apply(this,args);};try{CenterDemo.resize();}finally{proto.stroke=original;}return strokes;});
  check('linked hover is actually painted in every map',linkedStrokes>=6);
  await pick(21,3);check('one click selects both the region and layer',await page.evaluate(()=>S.region===21&&S.layer==='3'&&CenterDemo.sceneLayout().mode==='multiples'));
  const before=await page.evaluate(()=>({time:S.t,region:S.region,scenario:S.scenario}));
  await page.locator('[data-open-layer="3"]').click();
  check('layer header opens a full-size single layer',await page.evaluate(()=>CenterDemo.sceneLayout().mode==='layer'&&CenterDemo.sceneLayout().panels.length===1&&CenterDemo.sceneLayout().cells.length===36&&S.layer==='3'));
  await pick(35,3);check('single-layer picking follows the clicked region',await page.evaluate(()=>S.region===35&&S.layer==='3'));
  await page.mouse.move(0,0);await page.screenshot({path:path.join(out,'center-single-L4-2560.png')});
  await page.keyboard.press('Escape');check('Escape returns to all six layers and keeps presentation',await page.evaluate(()=>CenterDemo.sceneLayout().mode==='multiples'&&document.querySelector('#centerDemo').classList.contains('cd-slide')&&S.t===30));
  await page.locator('#cdView').selectOption('layer');await page.locator('#cdLayerBack').click();
  check('back control restores the overview without changing clock or scenario',await page.evaluate(before=>S.t===before.time&&S.scenario===before.scenario&&S.region===35,before));
  const canvas=await page.locator('#cdScene').boundingBox();await page.mouse.move(canvas.x+canvas.width/2,canvas.y+canvas.height/2);await page.mouse.wheel(0,-160);
  const zoomed=await page.evaluate(()=>CenterDemo.sceneLayout());
  check('wheel zoom is shared by all six maps',zoomed.zoom>1&&zoomed.panels.every(p=>Math.abs(p.unit-zoomed.panels[0].unit)<1e-8));
  await page.mouse.down();await page.mouse.move(canvas.x+canvas.width/2+24,canvas.y+canvas.height/2+18,{steps:3});await page.mouse.up();
  const panned=await page.evaluate(()=>CenterDemo.sceneLayout());
  check('panning keeps all visible click targets inside their own map',panned.cells.every(cell=>{const p=panned.panels.find(p=>p.layer===cell.layer).plot;return cell.polygon.every(v=>v.x>=p.x-.01&&v.x<=p.x+p.width+.01&&v.y>=p.y-.01&&v.y<=p.y+p.height+.01);}));
  await page.locator('#cdReset').click();await page.locator('#cdSceneOriginal').click();
  check('original 3D topology remains available',await page.evaluate(()=>CenterDemo.sceneLayout().mode==='layers'&&CenterDemo.inspect().sceneHits===216));
  await page.mouse.move(0,0);await page.screenshot({path:path.join(out,'center-3d-2560.png')});
  await page.locator('#cdSceneMultiples').focus();await page.keyboard.press('Enter');
  check('keyboard activates the parallel display button',await page.locator('#cdView').inputValue()==='multiples');
  await page.locator('#cdLabels').uncheck();check('label toggle preserves all region hit targets',await page.evaluate(()=>CenterDemo.sceneLayout().cells.length===216));await page.locator('#cdLabels').check();
  await page.locator('#cdConnections').uncheck();await page.locator('#cdConnections').check();await page.locator('#cdZones').uncheck();await page.locator('#cdZones').check();
  await page.evaluate(()=>{S.t=41;S.scenario='reserve';render();});
  check('scenario and version boundary preserve the full coordinated topology',await page.evaluate(()=>CenterDemo.sceneLayout().cells.length===216&&CenterDemo.inspect().time===41));
  check('single-layer colors use the same source metric as all-layer views',await page.evaluate(()=>{const info=CenterDemo.sceneLayout(),model=CenterModel.state(S.t,S.scenario,'normal');return info.cells.every(cell=>{const v=model.cells[cell.region*6+cell.layer].u;return cell.label.includes(v===null?'暂无数据':(v*100).toLocaleString('zh-CN',{minimumFractionDigits:1,maximumFractionDigits:1}));});}));
  await page.locator('#cdSlideEnterRegion').click();check('regional navigation still preserves 16:9',await page.locator('#rdViewToggle').getAttribute('aria-pressed')==='true');
  await page.locator('#rdSlideEnterCenter').click();check('center navigation restores the coordinated view',await page.locator('#cdView').inputValue()==='multiples');
  await page.evaluate(()=>{S.t=30;S.scenario='peak';S.layer='all';render();});
  await page.locator('#cdProjectionHorizon').selectOption('300');await page.locator('#cdProjectionRun').click();
  await page.waitForFunction(()=>CenterProjectionUI.active()&&!CenterProjectionUI.busy());
  await page.locator('#cdTime').evaluate(el=>{el.value=300;el.dispatchEvent(new Event('input',{bubbles:true}));});
  check('coordinated maps use actual replay-frame quantities',await page.evaluate(()=>{const frame=CenterProjectionUI.current();return CenterDemo.sceneLayout().cells.length===216&&CenterDemo.sceneLayout().cells.every(cell=>{const value=frame.cells[cell.region*6+cell.layer].u;return cell.label.includes(value===null?'暂无数据':(value*100).toLocaleString('zh-CN',{minimumFractionDigits:1,maximumFractionDigits:1}));});}));
  const replayBefore=await page.evaluate(()=>({elapsed:CenterProjectionUI.current().elapsed,region:S.region,layer:S.layer}));
  await page.locator('#cdSceneOriginal').click();await page.locator('#cdSceneMultiples').click();
  check('display switch preserves the active projection frame and selection',await page.evaluate(before=>CenterProjectionUI.active()&&CenterProjectionUI.current().elapsed===before.elapsed&&S.region===before.region&&S.layer===before.layer&&CenterDemo.sceneLayout().cells.length===216,replayBefore));
  await page.locator('[data-open-layer="2"]').click();
  check('single layer preserves the computed replay endpoint',await page.evaluate(()=>CenterProjectionUI.current().elapsed===300&&CenterDemo.sceneLayout().cells.length===36&&S.layer==='2'));
  await page.locator('#cdLayerBack').click();await page.locator('#cdProjectionExit').click();
  check('returning to source keeps the six-layer layout',await page.evaluate(()=>!CenterProjectionUI.active()&&CenterDemo.sceneLayout().cells.length===216&&S.t===30));
  check('no browser errors',report.errors.length===0);report.result='PASS';console.log('PASS '+report.checks.length+' layer-view checks');
 }finally{fs.writeFileSync(path.join(out,'report.json'),JSON.stringify(report,null,2));await browser?.close();await new Promise(resolve=>server.close(resolve));}
})().catch(error=>{console.error(error);process.exitCode=1;});
