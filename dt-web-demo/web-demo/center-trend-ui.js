/* Bounded, incremental historical trend cache, isolated from manual future projections. */
window.CenterTrendUI=(()=>{
  'use strict';
  const cache=new Map();let current=null,queued=false;
  function repaint(entry){if(entry!==current||queued||entry.disposed)return;queued=true;requestAnimationFrame(()=>{queued=false;if(entry===current&&!entry.disposed)entry.refresh();});}
  function create(config){
    const entry={frames:[],to:-5,target:0,mode:'worker',worker:null,timer:null,disposed:false,error:null,refresh:()=>{}};
    const receive=batch=>{if(entry.disposed)return;entry.frames.push(...batch.frames);entry.to=batch.to;repaint(entry);};
    function fallback(){
      if(entry.disposed||entry.mode==='cooperative')return;entry.worker?.terminate();entry.worker=null;entry.mode='cooperative';entry.to=-5;entry.frames=[];
      try{
        const engine=CenterProjection.createTrend(config.regionId,config.anchor,config.horizon,config.scenario,config.quality);
        entry.pump=()=>{entry.timer=null;if(entry.disposed||entry.to>=entry.target)return;try{
          const started=performance.now(),frames=[];let to=entry.to;
          do{const frame=engine.advance();if(!frame)throw Error('历史推演超出计算范围');frames.push(frame);to+=5;}while(to<entry.target&&performance.now()-started<8);
          receive({to,frames});if(entry.to<entry.target)entry.timer=setTimeout(entry.pump,0);
        }catch(error){entry.error=error.message;repaint(entry);}};
        entry.timer=setTimeout(entry.pump,0);
      }catch(error){entry.error=error.message;repaint(entry);}
    }
    entry.request=to=>{entry.target=to;if(entry.worker)entry.worker.postMessage({type:'target',to});else if(entry.pump&&entry.timer===null&&entry.to<to&&!entry.error)entry.timer=setTimeout(entry.pump,0);};
    try{
      entry.worker=new Worker('center-trend-worker.js');
      entry.worker.onmessage=({data})=>{if(entry.mode!=='worker'||entry.disposed)return;if(data.error)fallback();else receive(data);};
      entry.worker.onerror=event=>{event.preventDefault();fallback();};
      entry.worker.postMessage({type:'init',...config,to:0});
    }catch(error){fallback();}
    return entry;
  }
  function read({regionId,layerId,t,span,scenario,quality,metric},refresh){
    const from=Math.max(0,t-span),anchor=Math.floor(from/5)*5,horizon=Math.min(3600,Math.ceil((span+5)*60/5)*5),to=Math.max(0,Math.floor((t-anchor)*60/5)*5);
    const config={regionId,anchor,horizon,scenario,quality},key=JSON.stringify(config);
    if(!cache.has(key))cache.set(key,create(config));current=cache.get(key);cache.delete(key);cache.set(key,current);current.refresh=refresh;
    while(cache.size>2){const oldest=cache.keys().next().value,entry=cache.get(oldest);entry.disposed=true;entry.worker?.terminate();clearTimeout(entry.timer);cache.delete(oldest);}
    if(current.target!==to||current.to<0)current.request(to);
    const layer=layerId==='all'?0:Number(layerId.slice(1));
    return {anchor,from,to:t,ready:current.to>=to,error:current.error,mode:current.mode,cacheSize:cache.size,points:current.frames.filter(frame=>frame.t>=from&&frame.t<=t).map(frame=>({x:frame.t,y:frame.layers[layer][metric]}))};
  }
  return {read};
})();
