/* Coordinated orthographic layer views. Geometry here is display-only. */
(function(){
  'use strict';
  function layout(w,h,scale,single){
    const inset=12*scale,gap=16*scale,cols=single?1:3,rows=single?1:2;
    const width=(w-inset*2-gap*(cols-1))/cols,height=(h-inset*2-gap*(rows-1))/rows;
    return Array.from({length:single?1:6},(_,i)=>({x:inset+i%cols*(width+gap),y:inset+Math.floor(i/cols)*(height+gap),width,height}));
  }
  function draw({c,w,h,scale,top,snapshot,state,metric,settings,geometry,color,format}){
    const single=settings.view==='layer',rects=layout(w,h,scale,single),layers=single?[Number(state.layer)]:[0,1,2,3,4,5],hits=[],panels=[];
    c.textBaseline='alphabetic';
    for(const [index,layer] of layers.entries()){
      const box=rects[index],padding=8*scale,head=38*scale,foot=26*scale;
      const plot={x:box.x+padding,y:box.y+head,width:box.width-padding*2,height:box.height-head-foot};
      const unit=Math.min(plot.width,plot.height)/5500*settings.zoom;
      const focus=settings.focus?geometry(top.regions[state.region]).center:{x:0,y:0};
      const P=p=>({x:plot.x+plot.width/2+(p.x-focus.x+settings.panX)*unit,y:plot.y+plot.height/2+(p.y-focus.y+settings.panY)*unit});
      const line=(a,b,stroke,width=1,dash=[])=>{c.beginPath();c.moveTo(a.x,a.y);c.lineTo(b.x,b.y);c.strokeStyle=stroke;c.lineWidth=width*scale;c.setLineDash(dash.map(v=>v*scale));c.stroke();c.setLineDash([]);};
      const polygon=(points,fill,stroke,width=1,dash=[])=>{c.beginPath();points.forEach((p,i)=>i?c.lineTo(p.x,p.y):c.moveTo(p.x,p.y));c.closePath();if(fill){c.fillStyle=fill;c.fill();}c.strokeStyle=stroke;c.lineWidth=width*scale;c.setLineDash(dash.map(v=>v*scale));c.stroke();c.setLineDash([]);};
      c.fillStyle='#FFFEFA';c.fillRect(box.x,box.y,box.width,box.height);
      line({x:box.x,y:box.y+30*scale},{x:box.x+box.width,y:box.y+30*scale},'#D9DFD4');
      c.save();c.beginPath();c.rect(plot.x,plot.y,plot.width,plot.height);c.clip();
      if(settings.connections)for(const edge of top.connections){const a=top.regions.find(r=>r.id===edge.from),b=top.regions.find(r=>r.id===edge.to);line(P(geometry(a).center),P(geometry(b).center),edge.open?'#D2DCD3':'#94621E',edge.open?.8:1,edge.open?[]:[3,3]);}
      const selected=state.region,hover=settings.hoverRegion;
      for(const region of top.regions){
        const value=snapshot.cells[region.index*6+layer],display=geometry(region),points=display.polygon.map(P),center=P(display.center),selectedCell=selected===region.index,hoverCell=hover===region.index;
        const cellColor=color(value[metric]);
        polygon(points,value.missing?'#E4E5DD':cellColor+'32',hoverCell?'#316E91':selectedCell?'#286452':cellColor+'A0',hoverCell||selectedCell?2:1,value.stale?[3,2]:[]);
        // Clip hit polygons to each plot, so zooming never creates hidden click targets.
        const left=Math.max(plot.x,points[0].x),right=Math.min(plot.x+plot.width,points[2].x),topY=Math.max(plot.y,points[0].y),bottom=Math.min(plot.y+plot.height,points[2].y);
        if(left<right&&topY<bottom)hits.push({region:region.index,layer,polygon:[{x:left,y:topY},{x:right,y:topY},{x:right,y:bottom},{x:left,y:bottom}],label:region.id+' / L'+(layer+1)+' · '+format(value[metric])+(value.missing?' · 缺失':value.stale?' · 过期':'')});
        if(settings.labels&&780*unit>=25*scale||selectedCell||hoverCell){c.font=(single?12:11)*scale+'px "Segoe UI","Microsoft YaHei",sans-serif';c.textAlign='center';c.fillStyle=selectedCell?'#234E3D':'#40584B';c.fillText(value.missing?'缺失':region.id,center.x,center.y+4*scale);}
      }
      if(settings.zones)for(const zone of top.zones){
        if(top.layers[layer].height<zone.bottom||top.layers[layer].height>zone.top)continue;
        const points=zone.polygon.map(P);polygon(points,'#AA514614','#AA5146',1,[3,3]);
        c.save();c.beginPath();points.forEach((p,i)=>i?c.lineTo(p.x,p.y):c.moveTo(p.x,p.y));c.closePath();c.clip();
        const minX=Math.min(...points.map(p=>p.x)),maxX=Math.max(...points.map(p=>p.x)),minY=Math.min(...points.map(p=>p.y)),maxY=Math.max(...points.map(p=>p.y));
        for(let x=minX-(maxY-minY);x<maxX;x+=6*scale)line({x,y:maxY},{x:x+maxY-minY,y:minY},'#AA514650',.6);c.restore();
      }
      if(settings.pads)for(const pad of top.pads){const p=P(pad);c.beginPath();c.arc(p.x,p.y,4*scale,0,Math.PI*2);c.fillStyle='#FFFEFA';c.fill();c.strokeStyle='#316E91';c.lineWidth=scale;c.stroke();if(single){c.textAlign='left';c.font=11*scale+'px "Segoe UI",sans-serif';c.fillStyle='#316E91';c.fillText(pad.id,p.x+7*scale,p.y-5*scale);}}
      // Highlight neighboring connections only on demand, keeping the shared overview quiet.
      if(settings.connections&&hover!=null)for(const edge of top.connections){const a=top.regions.find(r=>r.id===edge.from),b=top.regions.find(r=>r.id===edge.to);if(a.index===hover||b.index===hover)line(P(geometry(a).center),P(geometry(b).center),'#316E91',1.4,edge.open?[]:[3,3]);}
      c.restore();c.textAlign='left';c.fillStyle='#40584B';c.font=11*scale+'px "Segoe UI","Microsoft YaHei",sans-serif';
      const region=hover==null?selected:hover,value=snapshot.cells[region*6+layer];
      c.fillText(top.regions[region].id+' · '+format(value[metric])+(value.missing?' · 缺失':value.stale?' · 过期':''),box.x+2*scale,box.y+box.height-5*scale);
      c.textAlign='right';c.fillStyle='#647169';c.font=10*scale+'px "Segoe UI",sans-serif';c.fillText('N ↑',box.x+box.width-2*scale,box.y+box.height-5*scale);c.textAlign='left';
      panels.push({...box,plot,layer,unit});
    }
    return {hits,panels};
  }
  window.CenterLayerView={layout,draw};
})();
