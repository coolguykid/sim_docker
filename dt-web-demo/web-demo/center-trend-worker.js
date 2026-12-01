/* Region/layer historical trends: compact metrics from the existing center baseline. */
'use strict';
importScripts('center-model.js','center-projection.js');
let engine,target=0,to=-5,timer=null;
function pump(){
  timer=null;const started=performance.now(),frames=[];
  do{const frame=engine.advance();if(!frame)break;frames.push(frame);to+=5;}while(to<target&&performance.now()-started<8);
  postMessage({to,frames});if(to<target)timer=setTimeout(pump,0);
}
onmessage=({data})=>{try{
  if(data.type==='init'){engine=CenterProjection.createTrend(data.regionId,data.anchor,data.horizon,data.scenario,data.quality);to=-5;}
  target=data.to;if(timer===null&&to<target)timer=setTimeout(pump,0);
}catch(error){postMessage({error:error.message});}};
