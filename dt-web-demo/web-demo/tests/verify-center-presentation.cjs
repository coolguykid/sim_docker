// Uses the same local Playwright installation as verify-center.cjs.
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),http=require('node:http');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
const root=path.resolve(__dirname,'..'),out=path.resolve(root,'../output/playwright/center-dashboard-20261031');
const server=http.createServer((req,res)=>{const name=decodeURIComponent(new URL(req.url,'http://localhost').pathname),file=path.resolve(root,'.'+(name==='/'?'/index.html':name));if(!file.startsWith(root+path.sep))return res.writeHead(403).end();fs.readFile(file,(err,data)=>{if(err)return res.writeHead(404).end();res.setHeader('Content-Type',name.endsWith('.js')?'application/javascript':name.endsWith('.css')?'text/css':'text/html');res.end(data);});});
(async()=>{
  await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));let browser;
  const report={checks:[],layouts:[],errors:[]};
  try{
    fs.mkdirSync(out,{recursive:true});browser=await chromium.launch({headless:true,executablePath:process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE});
    const page=await browser.newPage({viewport:{width:1920,height:1080},reducedMotion:'reduce'});page.on('pageerror',err=>report.errors.push(err.message));
    await page.goto('http://127.0.0.1:'+server.address().port);await page.evaluate(()=>{S.t=30;S.playing=false;render();});
    const record=async(name,fn)=>{await fn();report.checks.push(name);console.log('PASS '+name);};
    const settle=()=>page.evaluate(()=>new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(resolve))));
    const pointFor=async(region,layer)=>page.evaluate(({region,layer})=>{const box=document.getElementById('cdScene').getBoundingClientRect(),r=CenterDemo.sceneRegion(CenterModel.regions[region]),z=CenterModel.layers[layer].height,yaw=-.55,scale=Math.min(box.width/7100,box.height/5700);return {x:box.x+box.width/2+(r.center.x*Math.cos(yaw)-r.center.y*Math.sin(yaw))*scale,y:box.y+box.height*.79+((r.center.x*Math.sin(yaw)+r.center.y*Math.cos(yaw))*.27-z*3.5)*scale};},{region,layer});
    const twoStage=async()=>{
      await page.selectOption('#cdView','layers');await page.locator('#cdReset').click();await settle();
      let point=await pointFor(0,5);await page.mouse.click(point.x,point.y);
      let state=await page.evaluate(()=>CenterDemo.inspect());assert.equal(state.regionId,'R01');assert.equal(state.layerId,'all');assert.equal(state.selectionStage,'layer');assert.equal(state.layout,'dashboard');
      point=await pointFor(0,2);await page.mouse.click(point.x,point.y);state=await page.evaluate(()=>CenterDemo.inspect());assert.equal(state.regionId,'R01');assert.equal(state.layerId,'L3');assert(state.sceneVehicles.every(v=>v.layerId==='L3'));
      point=await pointFor(35,2);await page.mouse.click(point.x,point.y);state=await page.evaluate(()=>CenterDemo.inspect());assert.equal(state.regionId,'R36');assert.equal(state.layerId,'all');assert.equal(state.selectionStage,'layer');
      point=await pointFor(35,5);await page.mouse.click(point.x,point.y);state=await page.evaluate(()=>CenterDemo.inspect());assert.equal(state.regionId,'R36');assert.equal(state.layerId,'L6');
      const box=await page.locator('#cdScene').boundingBox();await page.mouse.click(box.x+box.width-8,box.y+8);state=await page.evaluate(()=>CenterDemo.inspect());assert.equal(state.selectionStage,'region');assert.equal(state.layerId,'all');
      const before={region:state.regionId,layer:state.layerId};await page.mouse.move(box.x+box.width*.6,box.y+box.height*.5);await page.mouse.down();await page.mouse.move(box.x+box.width*.6+65,box.y+box.height*.5+15,{steps:4});await page.mouse.up();state=await page.evaluate(()=>CenterDemo.inspect());assert.deepEqual({region:state.regionId,layer:state.layerId},before);await page.locator('#cdReset').click();
    };
    await record('removed operations page and controls are absent',async()=>{assert.equal(await page.locator('#centerDemo [data-tab="operations"],#centerDemo [data-pane="operations"],#cdQuality,#cdRestore,#cdVersionTable,#cdPerformance').count(),0);assert.equal(await page.locator('#centerDemo [data-tab],#centerDemo [data-pane],#cdTransferGraph,#cdNeighbor,#cdMFDPlot,#cdErrorPlot,#cdOD,#cdPredictionTable,#cdPolicyTable').count(),0);assert.equal(await page.locator('.cd-dashboard .cd-card:visible').count(),6);});
    await record('center removes the heatmap and aircraft samples while preserving the complete topology',async()=>{
      assert.equal(await page.locator('#cdHeat,.cd-heat-card,#cdArrows,.cd-scene-hint').count(),0);
      assert.equal(await page.evaluate(()=>CenterDemo.inspect().sceneVehicles.length),0);
      assert.equal(await page.evaluate(()=>CenterDemo.inspect().sceneHits),216);
      assert(await page.locator('#cdConnections').isChecked());await page.locator('#cdConnections').uncheck();await page.locator('#cdConnections').check();
    });
    await record('normal canvas selects a region first and then its layer; other regions and drag remain independent',twoStage);
    await record('toggle preserves the current center data, selection and clock',async()=>{const before=await page.evaluate(()=>CenterDemo.inspect());await page.locator('#cdViewToggle').click();await settle();assert.equal(await page.locator('#cdViewToggle').getAttribute('aria-pressed'),'true');const after=await page.evaluate(()=>CenterDemo.inspect());for(const key of ['time','regionId','layerId','layout','summary'])assert.deepEqual(after[key],before[key]);assert.equal(await page.evaluate(()=>S.playing),false);});
    await record('all six cards and controls fit the single 16:9 dashboard in four window sizes',async()=>{
      for(const [width,height] of [[1920,1080],[1600,900],[1280,720],[1600,1100]]){
        await page.setViewportSize({width,height});await settle();assert.equal(await page.locator('#centerDemo .cd-foot').isVisible(),false);
        const layout=await page.evaluate(()=>{const root=document.getElementById('centerDemo'),pane=root.querySelector('.cd-dashboard'),box=root.getBoundingClientRect(),rect=el=>{const r=el.getBoundingClientRect();return {x:r.x,y:r.y,right:r.right,bottom:r.bottom,width:r.width,height:r.height};};return {root:rect(root),pane:rect(pane),overflow:root.scrollHeight>root.clientHeight+1,cards:[...pane.querySelectorAll('.cd-card')].map(card=>({title:card.querySelector('h3')?.textContent,rect:rect(card),overflow:card.scrollHeight>card.clientHeight+1})),canvases:[...pane.querySelectorAll('canvas')].map(c=>({id:c.id,rect:rect(c),pixels:c.width})),scale:box.width/1920,documentOverflow:document.documentElement.scrollWidth>innerWidth+1};});
        const context=width+'x'+height;assert.equal(layout.cards.length,6);assert(Math.abs(layout.root.width/layout.root.height-16/9)<.001,context+' ratio');assert(layout.root.x>=-.5&&layout.root.y>=-.5&&layout.root.right<=width+.5&&layout.root.bottom<=height+.5,context+' outside window');assert(!layout.overflow,context+' root overflow');assert(!layout.documentOverflow,context+' document overflow');
        for(const card of layout.cards){assert(card.rect.width>10&&card.rect.height>10,context+' missing '+card.title);assert(card.rect.bottom<=layout.pane.bottom+1&&card.rect.right<=layout.pane.right+1,context+' clipped '+card.title);assert(!card.overflow,context+' card content clipped '+card.title);}
        for(const canvas of layout.canvases.filter(c=>c.rect.height>0))assert(canvas.rect.height>=90*layout.scale&&canvas.pixels>0,context+' unreadable '+canvas.id);
        for(const selector of ['#cdViewToggle','#cdSlideScenario','#cdSlideRegion','#cdSlideEnterRegion','#cdPlay','#cdRate','#cdTime','#cdLive','#cdClock','#cdTimeMode','#cdView','#cdLayer','#cdMetric','#cdHorizon','#cdPredMetric','#cdForecast','#cdPolicy','#cdProjectionHorizon','#cdProjectionRun','#cdProjectionBase','#cdProjectionPolicy','#cdHistoryPolicy','#cdHistoryWindow']){
          assert(await page.locator(selector).evaluate(el=>{const r=el.getBoundingClientRect(),top=document.elementFromPoint(r.x+r.width/2,r.y+r.height/2);return r.width>0&&r.height>0&&(el.contains(top)||top===el);}),context+' clipped control '+selector);
        }
        report.layouts.push({viewport:[width,height],...layout});await page.screenshot({path:path.join(out,'center-dashboard-'+width+'x'+height+'.png')});
      }
    });
    await record('two-stage selection remains accurate in a scaled 16:9 canvas',async()=>{await page.setViewportSize({width:1280,height:720});await settle();await twoStage();});
    await record('presentation playback retains a topology-only scene',async()=>{await page.emulateMedia({reducedMotion:'no-preference'});await page.locator('#cdPlay').click();assert.equal(await page.evaluate(()=>CenterDemo.inspect().sceneVehicles.length),0);await page.locator('#cdPlay').click();await page.emulateMedia({reducedMotion:'reduce'});});
    await record('scenario and region selectors synchronize with detail controls',async()=>{await page.selectOption('#cdSlideScenario','reserve');assert.equal(await page.evaluate(()=>S.scenario),'reserve');assert.equal(await page.locator('#scenario').inputValue(),'reserve');await page.selectOption('#cdSlideRegion','20');assert.equal(await page.evaluate(()=>CenterDemo.inspect().regionId),'R21');await page.locator('#cdRanks [data-region="14"]').click();await page.selectOption('#cdLayer','2');assert.equal(await page.locator('#cdSlideRegion').inputValue(),'14');assert.equal(await page.evaluate(()=>CenterDemo.inspect().layerId),'L3');});
    await record('scaled canvas picks the region under the pointer after a resize',async()=>{await page.setViewportSize({width:1280,height:720});await page.selectOption('#cdLayer','all');await page.selectOption('#cdView','plan');await page.locator('#cdReset').click();await settle();const point=await page.evaluate(()=>{const box=document.getElementById('cdScene').getBoundingClientRect(),r=CenterDemo.sceneRegion(CenterModel.regions[0]),yaw=-.55,scale=Math.min(box.width/7100,box.height/4300);return {x:box.x+box.width/2+(r.center.x*Math.cos(yaw)-r.center.y*Math.sin(yaw))*scale,y:box.y+box.height*.53+(r.center.x*Math.sin(yaw)+r.center.y*Math.cos(yaw))*.72*scale};});await page.mouse.click(point.x,point.y);assert.equal(await page.evaluate(()=>CenterDemo.inspect().regionId),'R01');});
    await record('the complete 36-region ranking remains scrollable',async()=>{const rank=page.locator('#cdRanks');await rank.evaluate(el=>el.scrollTop=el.scrollHeight);assert(await rank.evaluate(el=>el.scrollTop>0));assert.equal(await rank.locator('button').count(),36);});
    await record('timeline replay and playback controls work in presentation mode',async()=>{await page.locator('#cdTime').evaluate(el=>{el.value='12';el.dispatchEvent(new Event('input',{bubbles:true}));});assert.equal(await page.evaluate(()=>S.t),12);assert.equal(await page.evaluate(()=>S.playing),false);await page.locator('#cdPlay').click();assert.equal(await page.evaluate(()=>S.playing),true);await page.locator('#cdPlay').click();assert.equal(await page.evaluate(()=>S.playing),false);});
    await record('presentation links open the destination in 16:9 at all target sizes and preserve source state',async()=>{
      const before=await page.evaluate(()=>({region:S.region,layer:S.layer,t:S.t,playing:S.playing,scenario:S.scenario}));
      for(const [width,height] of [[1920,1080],[2560,1440],[3840,2160]]){
        await page.setViewportSize({width,height});await settle();
        await page.locator('#cdSlideEnterRegion').click();await settle();
        assert(await page.locator('#regionalDemo').isVisible());assert.equal(await page.locator('#rdViewToggle').getAttribute('aria-pressed'),'true');
        const region=await page.locator('#regionalDemo').boundingBox();assert(Math.abs(region.width/region.height-16/9)<.001);assert(region.x>=-.5&&region.y>=-.5&&region.x+region.width<=width+.5&&region.y+region.height<=height+.5);
        assert(await page.locator('#rdSlideEnterCenter').isVisible());await page.screenshot({path:path.join(out,'regional-navigation-'+width+'.png')});
        await page.locator('#rdSlideEnterCenter').click();await settle();
        assert(await page.locator('#centerDemo').isVisible());assert.equal(await page.locator('#cdViewToggle').getAttribute('aria-pressed'),'true');
        assert.deepEqual(await page.evaluate(()=>({region:S.region,layer:S.layer,t:S.t,playing:S.playing,scenario:S.scenario})),before);
      }
      await page.locator('#cdEnterRegion').click();assert.equal(await page.locator('#rdViewToggle').getAttribute('aria-pressed'),'true');
      await page.locator('#rdViewToggle').click();await page.locator('nav [data-view="center"]').click();
      await page.locator('#cdSlideEnterRegion').click();assert.equal(await page.locator('#rdViewToggle').getAttribute('aria-pressed'),'true','override last regional desktop mode');
      await page.locator('#cdViewToggle').evaluate(el=>el.click());
      await page.locator('#rdSlideEnterCenter').click();assert.equal(await page.locator('#cdViewToggle').getAttribute('aria-pressed'),'true','override last center desktop mode');
      assert.equal(await page.evaluate(()=>CenterDemo.inspect().layout),'dashboard');
    });
    await record('Escape restores detail layout without changing data or playback',async()=>{const state=await page.evaluate(()=>({region:S.region,layer:S.layer,t:S.t,playing:S.playing,scenario:S.scenario,layout:CenterDemo.inspect().layout}));await page.keyboard.press('Escape');await settle();assert.equal(await page.locator('#cdViewToggle').getAttribute('aria-pressed'),'false');assert.deepEqual(await page.evaluate(()=>({region:S.region,layer:S.layer,t:S.t,playing:S.playing,scenario:S.scenario,layout:CenterDemo.inspect().layout})),state);assert((await page.locator('#cdScene').boundingBox()).height>=300);assert(await page.locator('#centerDemo .cd-foot').isVisible());await page.locator('#cdViewToggle').click();await page.locator('#cdViewToggle').click();assert.equal(await page.locator('#cdViewToggle').getAttribute('aria-pressed'),'false');});
    await record('topology-only playback avoids redundant canvas redraws between clock updates',async()=>{
      await page.waitForFunction(()=>CenterHistoryUI.inspect().history?.ready);await page.emulateMedia({reducedMotion:'no-preference'});await page.selectOption('#cdRate','1');await page.locator('#cdPlay').click();
      const counts=await page.evaluate(()=>new Promise(resolve=>{const proto=CanvasRenderingContext2D.prototype,original=proto.clearRect,counts={};proto.clearRect=function(...args){counts[this.canvas.id]=(counts[this.canvas.id]||0)+1;return original.apply(this,args);};setTimeout(()=>{proto.clearRect=original;resolve(counts);},250);}));
      assert.equal(counts.cdScene||0,0);for(const id of ['cdForecastPlot','cdPolicyPlot'])assert.equal(counts[id]||0,0,id+' redraws every frame');await page.locator('#cdPlay').click();await page.emulateMedia({reducedMotion:'reduce'});
    });
    await record('normal desktop dashboard keeps all cards and has no horizontal overflow',async()=>{for(const width of [1280,1440,1920]){await page.setViewportSize({width,height:1080});await settle();assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));assert.equal(await page.locator('.cd-dashboard .cd-card:visible').count(),6);const clipped=await page.locator('.cd-dashboard .cd-card').evaluateAll(cards=>cards.filter(el=>el.scrollHeight>el.clientHeight+1).map(el=>el.querySelector('h3').textContent));assert.deepEqual(clipped,[],width+' card overflow');}await page.screenshot({path:path.join(out,'center-dashboard-normal.png'),fullPage:true});});
    assert.deepEqual(report.errors,[]);report.browser=browser.version();report.result='PASS';console.log('PASS '+report.checks.length+' center presentation checks; '+report.layouts.length+' layouts; no page errors');
  }finally{fs.writeFileSync(path.join(out,'report.json'),JSON.stringify(report,null,2));if(browser)await browser.close();await new Promise(resolve=>server.close(resolve));}
})().catch(err=>{console.error(err);process.exitCode=1;});
