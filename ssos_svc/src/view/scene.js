// Orthographic projection of the G0 station about its fixed module.
globalThis.Scene = (() => {
  "use strict";
  const dot = (a,b) => a.reduce((s,x,i) => s+x*b[i],0);
  const cross = ([a,b,c],[x,y,z]) => [b*z-c*y,c*x-a*z,a*y-b*x];
  const unit = v => v.map(x => x/Math.hypot(...v));

  function frame(state, camera) {
    const [x,y,z,w] = state.q_eci_from_body_xyzw, q = [x,y,z];
    const down = unit(state.r_eci_m).map(a => -a);
    const normal = unit(cross(state.v_eci_m_s,state.r_eci_m));
    const forward = cross(normal,down);
    return p => {
      if (camera === "body") return p;
      const a = cross(q,p), b = cross(q,a);
      const u = p.map((v,i) => v+2*(w*a[i]+b[i]));
      return camera === "lvlh" ? [dot(u,forward),dot(u,normal),dot(u,down)] : u;
    };
  }

  function draw(canvas,g,view) {
    const {mode,row,parts,side} = g, color = side ? "#ffb865" : "#55d9c2";
    const ctx = canvas.getContext("2d");
    if (canvas.width !== 1200) { canvas.width=1200; canvas.height=680; }
    ctx.setTransform(2,0,0,2,0,0);
    const y0 = mode==="eps" ? 129 : mode==="thermal" ? 151 : 170;
    const scale = (mode==="eps"?34:mode==="thermal"?39:mode==="mass"?40:45)*view.zoom;
    const rotate = frame(row.state,view.camera);
    const ca = Math.cos(view.az), sa = Math.sin(view.az);
    const ce = Math.cos(view.el), se = Math.sin(view.el);
    function camera([x,y,z]) {
      const d=ca*x+sa*y;
      return [ca*y-sa*x, se*d-ce*z, ce*d+se*z];
    }
    function project(v) {
      const [x,y,z]=camera(rotate(v));
      return [300+view.panX+scale*x,y0+view.panY+scale*y,z];
    }
    const bg = ctx.createRadialGradient(300,155,15,300,155,350);
    bg.addColorStop(0,"#152e44"); bg.addColorStop(1,"#091524");
    ctx.fillStyle=bg; ctx.fillRect(0,0,600,340);
    ctx.fillStyle="#789abc39";
    for(let i=0;i<600;i+=20) for(let j=0;j<340;j+=20) ctx.fillRect(i,j,1,1);
    const labels=[];
    function label(p,text,ink) {
      if(!text) return;
      let [x,y] = project(p);
      ctx.font="600 12px system-ui";
      const width=ctx.measureText(text).width+12;
      x=Math.max(4,Math.min(596-width,x+6)); y=Math.min(y0*2-22,Math.max(3,y-22));
      for(let t=0;t<10 && labels.some(r=>x<r.x+r.width && x+width>r.x && Math.abs(y-r.y)<20);t++)
        y=y+21>y0*2-20 ? 5 : y+21;
      labels.push({x,y,width,text,ink});
    }
    function line(a,b,ink,width=1,dashed=false) {
      ctx.beginPath(); ctx.moveTo(...project(a).slice(0,2)); ctx.lineTo(...project(b).slice(0,2));
      ctx.strokeStyle=ink; ctx.lineWidth=width; ctx.setLineDash(dashed?[6,4]:[]);
      ctx.stroke(); ctx.setLineDash([]);
    }
    function arrow(a,b,ink,name) {
      const [x,y]=project(b), [u,v]=project(a);
      line(a,b,ink,2);
      if(Math.hypot(y-v,x-u)>5){
        ctx.save();ctx.translate(x,y);ctx.rotate(Math.atan2(y-v,x-u));
        ctx.fillStyle=ink;ctx.fill(new Path2D("M0 0 L-10 -4 L-10 4 Z"));ctx.restore();
      }
      label(b,name,ink);
    }
    Object.assign(g,{ctx,scale,project,line,arrow,label});
    function polygon(points,fill,stroke,width) {
      if(points.length<3) return;
      ctx.beginPath();
      for(const p of points) ctx.lineTo(...project(p).slice(0,2));
      ctx.closePath();ctx.fillStyle=fill;ctx.fill();
      if(stroke){ ctx.strokeStyle=stroke;ctx.lineWidth=width;ctx.stroke(); }
    }
    const shadow=mode==="light"?ViewB.shadow(g):[];
    ctx.lineJoin="round";
    for(const p of [...parts].sort((a,b)=>project(a.center_body_m)[2]-project(b.center_body_m)[2])) {
      const selected=p.component_id===view.part;
      for(const face of p.faces) {
        const n=face.normal_local, depth=project(n)[2];
        if(depth<=1e-10) continue;
        const axis=n.findIndex(Math.abs);
        const points=[[-1,-1],[1,-1],[1,1],[-1,1]].map(([i,j])=>{
          const q=p.center_body_m.map((c,k)=>c+face.center_local_m[k]);
          q[(axis+1)%3]+=i/2; q[(axis+2)%3]+=j/2;
          return q;
        });
        const receiver=face.face_id==="center.-X";
        const tint=selected?(side?32:172):210;
        let fill="hsl("+tint+" "+(selected?44:30)+"% "+(24+depth*35)+"%)";
        if(receiver && mode==="light" && row.interval)
          fill=row.interval.earth_eclipse||row.interval.sun_body[0]>=0?"#243244":"#ffda81";
        if(receiver && (mode==="thermal"||mode==="eps")) fill=ViewC.color(g);
        polygon(points,fill,selected?color:"#9bb7cc",selected?1.8:.9);
        if(receiver && mode==="light") polygon(shadow,"#432f30","#ffac72",1.2);
      }
    }
    if(mode==="gnc") {
      const trail=g.history.map(r => frame(r.state,"eci")([3,0,0]));
      if(view.camera==="eci"||view.camera==="free"){
        ctx.beginPath();
        for(const v of trail){const [x,y]=camera(v);ctx.lineTo(300+view.panX+x*scale,y0+view.panY+y*scale);}
        ctx.strokeStyle=color;ctx.lineWidth=1.5;ctx.setLineDash([3,3]);ctx.stroke();ctx.setLineDash([]);
      }
    }
    ctx.save(); g.provider.draw(g); ctx.restore();
    for(const {x,y,width,text,ink} of labels) {
      ctx.fillStyle="#07131eef";ctx.fillRect(x,y,width,19);
      ctx.font="600 12px system-ui";ctx.fillStyle=ink;ctx.fillText(text,x+6,y+14);
    }
    function triad(x,y,transform,title) {
      ctx.font="11px monospace";ctx.fillStyle="#acc1d5";ctx.fillText(title,x-14,y+42);
      [[1,0,0],[0,1,0],[0,0,1]].forEach((axis,j)=>{
        const [a,b]=camera(transform(axis));
        ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x+24*a,y+24*b);
        ctx.strokeStyle=ctx.fillStyle=["#ff999b","#7ae1ac","#83bfff"][j];
        ctx.lineWidth=1.6;ctx.stroke();ctx.fillText("XYZ"[j],x+32*a-3,y+32*b+3);
      });
    }
    triad(47,43,rotate,"BODY");
    if(mode==="gnc" && view.camera!=="body") triad(550,43,p=>p,view.camera==="lvlh"?"LVLH":view.camera==="body"?"BODY":"ECI");
    if(mode==="light" && row.interval) {
      const [x,y,z]=camera(rotate(row.interval.sun_body));
      ctx.save();ctx.translate(547,50);ctx.fillStyle="#ffda81";ctx.font="12px system-ui";
      ctx.fillText("Sun",-11,37);
      if(Math.hypot(x,y)<.01){
        ctx.font="24px sans-serif";ctx.fillText(z>0?"⊙":"⊗",-10,8);
        ctx.restore();return;
      }
      ctx.rotate(Math.atan2(y,x));
      ctx.fill(new Path2D("M-22 -1 H14 V-6 L26 0 L14 6 V1 H-22 Z"));ctx.restore();
    }
  }
  return {draw,frame};
})();
