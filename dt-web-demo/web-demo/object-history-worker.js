/* Object-level baseline history: existing simulator, compact counts only. */
'use strict';
importScripts('branch-simulation.js');
onmessage=({data:input})=>{
  try{
    const counts=Object.fromEntries(Object.keys(input.facilities).map(id=>[id,[]]));
    const runner=BranchSimulation.createRunner(input,false,null,{retainFrames:false,onFrame:frame=>{
      for(const id of Object.keys(counts))counts[id].push({t:input.time+frame.elapsed,y:frame.states[id]?.n??null});
    }});
    runner.advance(input.horizon);postMessage({counts});
  }catch(error){postMessage({error:error.message});}
};
