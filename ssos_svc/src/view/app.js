(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const cards=[...document.querySelectorAll("article")];
  const modes={config:"Configuration",mass:"Mass properties",gnc:"GNC",light:"Illumination",
               thermal:"Thermal",eps:"EPS"};
  const providers={config:ViewA,mass:ViewA,gnc:ViewB,light:ViewB,thermal:ViewC,eps:ViewC};
  const defaults={az:-2.27,el:.52,zoom:1,panX:0,panY:0};
  const view={...defaults,camera:"eci",part:"moving"};
  let mode="light", runs=[], timer=null, last=0, position=0;
  const seek=$("seek"), play=$("play"), picker=$("profiles");
  const status=(msg,err=false)=>{
    $("status").textContent=msg;
    $("status").setAttribute("role",err?"alert":"status");
  };
  function pause(){
    cancelAnimationFrame(timer);
    timer=null;
    play.textContent="Play";
  }
  function fail(err){
    pause();
    $("main").hidden=true;
    $("empty").hidden=false;
    runs=[];
    status("Cannot replay · "+err.message,true);
  }
  function stat(container,[title,value]){
    const block=document.createElement("div");
    for(const [tag,text] of [["small",title],["b",value]]){
      const el=document.createElement(tag);
      el.textContent=text;
      block.append(el);
    }
    container.append(block);
  }
  function summary(){
    const [a,b]=runs;
    const left=a.meta.case_id,right=b.meta.case_id;
    const delta=k=>b.summary.final_state[k]-a.summary.final_state[k];
    const fmt=(v,n=2)=>(v>=0?"+":"")+v.toFixed(n);
    const soc=a.summary.final_state.soc!==null;
    const dT=delta("temperature_k"), dPV=b.wh-a.wh;
    $("delta").textContent="Engineering summary · "+right+" − "+left;
    $("change").replaceChildren();
    const breakdown=$("breakdown");
    breakdown.replaceChildren();
    const addRow=(entries,tag)=>{
      const tr=breakdown.insertRow();
      for(const entry of entries) {
        const el=document.createElement(tag);
        el.textContent=entry;
        tr.append(el);
      }
    };
    addRow(["Quantity","Left · "+left,"Right · "+right,"Δ"],"th");
    const value=(title,fn,n=3)=>{
      const x=fn(a),y=fn(b);
      addRow([title,x.toFixed(n),y.toFixed(n),fmt(y-x,n)],"td");
    };
    value("Total mass · kg",r=>r.mass.total_mass_kg);
    for(const [j,axis] of ["X","Y","Z"].entries()) value("COM "+axis+" · m",r=>r.mass.com_body_m[j]);
    for(const [i,j] of [[0,0],[1,1],[2,2],[0,1],[0,2],[1,2]])
      value("I"+"xyz"[i]+"xyz"[j]+" · kg·m²",r=>r.mass.inertia_com_body_kg_m2[i][j]);
    value("PV energy · Wh",r=>r.wh);
    value("Panel · K",r=>r.summary.final_state.temperature_k);
    value("Unserved · J",r=>r.summary.final_state.unserved_energy_j);
    if(soc){
      value("SOC · % (Δ pp)",r=>100*r.summary.final_state.soc);
      value("Stored · kJ",r=>r.summary.final_state.stored_energy_j/1000);
    }
    const offset=Math.hypot(...a.mass.com_body_m.map((v,j)=>b.mass.com_body_m[j]-v));
    for(const pair of [
      ["Mass change",fmt(b.mass.total_mass_kg-a.mass.total_mass_kg)+" kg"],
      ["COM displacement",offset.toFixed(3)+" m"],
      ["PV energy",fmt(dPV,3)+" Wh"],
      ["Panel temperature",fmt(dT)+" K"],
      ["Battery SOC",soc?fmt(100*delta("soc"),3)+" pp":"—"],
      ["Stored energy",soc?fmt(delta("stored_energy_j")/1000)+" kJ":"—"]
    ]) stat($("change"),pair);
    const compare=Math.abs(dPV)<1e-7?"Equal PV energy in both cases.":
      (dPV>0?right:left)+" generated more electrical energy.";
    const heat=Math.abs(dT)<1e-7?"Equal final panel temperatures.":
      (dT>0?right:left)+" ended "+Math.abs(dT).toFixed(2)+" K warmer.";
    $("interpret").textContent=compare+" "+heat+" "+(a.meta.profile_id==="T4-E"?
      "The 6,251 W request exceeded converter capacity. Both loads were shed despite high SOC.":
      "No operating temperature limit is specified. Thermal viability remains unassessed.");
  }
  function render(){
    if(!runs.length) return;
    try {
      const k=Number(seek.value),provider=providers[mode];
      $("clock").textContent=(k/10).toFixed(1)+" s";
      $("legend").textContent=provider.legend(mode)+" · Drag to orbit · Shift-drag to pan · Scroll to zoom";
      runs.forEach(({lines,parts,mass},side)=>{
        const card=cards[side],row=JSON.parse(lines[k]);
        const history=[];
        if(mode==="gnc") for(let j=k;j>=Math.max(0,k-150);j-=10) history.unshift(JSON.parse(lines[j]));
        const g={provider,mode,side,row,parts,mass,history,other:runs[1-side].parts,otherMass:runs[1-side].mass};
        Scene.draw(card.querySelector("canvas"),g,view);
        const stats=card.querySelector(".stats");
        stats.replaceChildren();
        for(const entry of provider.metrics(g)) stat(stats,entry);
        const i=row.interval;
        card.querySelector(".flag").textContent=!i?"FINAL STATE":
          (i.earth_eclipse?"EARTH ECLIPSE":"OUTSIDE ECLIPSE")+(i.shed?" · SHED":"");
      });
      Trend.render(mode,k);
    } catch(e){fail(e);}
  }
  function select(next){
    mode=next;
    for(const b of $("modes").children) b.setAttribute("aria-pressed",b.dataset.mode===mode);
    render();
  }
  for(const [key,title] of Object.entries(modes)){
    const b=document.createElement("button");
    b.textContent=title;b.dataset.mode=key;b.onclick=()=>select(key);
    $("modes").append(b);
  }
  function tick(now){
    position+=(now-last)*Number($("speed").value)/100;
    last=now;
    seek.value=Math.floor(position);render();
    if(position>=+seek.max||!runs.length) pause();
    else timer=requestAnimationFrame(tick);
  }
  play.onclick=()=>{
    if(timer!==null) return pause();
    position=seek.value===seek.max?0:+seek.value;
    last=performance.now();play.textContent="Pause";
    timer=requestAnimationFrame(tick);
  };
  $("start").onclick=()=>{pause();seek.value=0;render();};
  $("home").onclick=()=>{Object.assign(view,defaults);render();};
  $("camera").onchange=e=>{view.camera=e.target.value;if(view.camera!=="free")Object.assign(view,defaults);render();};
  $("part").onchange=e=>{view.part=e.target.value;render();};
  $("metric").onchange=render;
  seek.oninput=()=>{pause();render();};
  window.addEventListener("resize",render);
  const trend=$("trend");
  trend.onpointerdown=e=>{trend.setPointerCapture(e.pointerId);pause();seek.value=Trend.seekAt(e);render();};
  trend.onpointermove=e=>{if(trend.hasPointerCapture(e.pointerId)){seek.value=Trend.seekAt(e);render();}};
  for(const c of document.querySelectorAll(".scene")){
    let prev;
    c.onpointerdown=e=>{prev=e;c.setPointerCapture(e.pointerId);};
    c.onpointermove=e=>{
      if(!c.hasPointerCapture(e.pointerId))return;
      if(view.camera==="eci"||e.shiftKey) view.camera=$("camera").value="free";
      if(e.shiftKey){
        view.panX+=600*(e.clientX-prev.clientX)/c.clientWidth;
        view.panY+=340*(e.clientY-prev.clientY)/c.clientHeight;
        prev=e;render();return;
      }
      view.az+=(e.clientX-prev.clientX)*.01;
      view.el=Math.max(-1.5,Math.min(1.5,view.el+(e.clientY-prev.clientY)*.01));
      prev=e;render();
    };
    c.onwheel=e=>{e.preventDefault();view.zoom=Math.max(.5,Math.min(2,view.zoom*Math.exp(-e.deltaY*.001)));render();};
  }

  // Older packaged replays omit mass.json. Recover the exact unit-cube
  // tensor from the stored centers and compare any available readback.
  function geometry(parts,record){
    const centers=parts.map(p=>p.center_body_m);
    if(parts.length!==3||parts.some(p=>p.mass_kg!==1||p.size_m.some(v=>v!==1)||
        p.q_body_from_local_xyzw.slice(0,3).some(v=>v!==0))) throw Error("Unsupported geometry");
    const com=[0,1,2].map(j=>centers.reduce((a,r)=>a+r[j],0)/3);
    const offsets=centers.map(p=>p.map((v,j)=>v-com[j]));
    const tensor=com.map((_,i)=>com.map((_,j)=>offsets.reduce((a,r)=>
      a+(i===j?1/6+r.reduce((s,v)=>s+v*v,0):0)-r[i]*r[j],0)));
    if(record){
      const close=(a,b)=>Number.isFinite(a)&&Math.abs(a-b)<1e-9;
      if(record.total_mass_kg!==3 || com.some((x,i)=>!close(record.com_body_m[i],x)) ||
         tensor.some((r,i)=>r.some((v,j)=>!close(record.applied_inertia_com_body_kg_m2[i][j],v)||
           !close(record.inertia_com_body_kg_m2[i][j],v)))) throw Error("Inconsistent mass readback");
      return record;
    }
    return {total_mass_kg:3,com_body_m:com,inertia_com_body_kg_m2:tensor,
            applied_inertia_com_body_kg_m2:tensor};
  }
  function check(run){
    const {lines,meta,parts}=run;
    let wh=0;
    if(lines.length!==meta.settings.N+1) throw Error("Incomplete run");
    for(let k=0;k<lines.length;k++){
      const row=JSON.parse(lines[k]),i=row.interval;
      if(row.k!==k||row.time_ns!==k*1e8||row.run_id!==meta.run_id||
         row.case_id!==meta.case_id||row.profile_id!==meta.profile_id||row.quality!=="VALID"||
         (k===lines.length-1?i!==null:i?.face_id!=="center.-X"))
        throw Error("Invalid frame at step "+k);
      if(![...row.state.omega_body_rad_s,...row.state.q_eci_from_body_xyzw,
           ...row.state.r_eci_m,...row.state.v_eci_m_s,row.state.temperature_k,
           row.state.unserved_energy_j].every(Number.isFinite)) throw Error("Missing state at step "+k);
      if(i){
        if(![i.pv_extracted_w,i.irradiance_w_m2,i.visible_fraction,...i.sun_body,
             i.demand_w,i.served_w,i.unserved_w,i.heat_input_w,i.heat_rejected_w].every(Number.isFinite))
          throw Error("Missing interval sample at step "+k);
        const flux=i.earth_eclipse?0:1000*Math.max(0,-i.sun_body[0])*i.visible_fraction;
        if(Math.abs(flux-i.irradiance_w_m2)>1e-6) throw Error("Inconsistent irradiance at step "+k);
        ViewB.shadow({row,parts});
        wh+=i.pv_extracted_w/36000;
      }
      if(!i && JSON.stringify(row.state)!==JSON.stringify(run.summary.final_state))
        throw Error("Inconsistent terminal record");
    }
    run.wh=wh;
  }
  async function load(read,has){
    pause();runs=[];$("main").hidden=true;$("empty").hidden=true;
    $("folder").disabled=picker.disabled=true;
    status("Checking records…");
    try{
      const json=async p=>JSON.parse(await read(p));
      const pair=await json("cases.json"), comp=await json("comparison.json");
      if(comp.execution_status!=="COMPLETED"||!comp.comparable) throw Error("Incomplete comparison");
      const next=[];
      for(const [side,path] of ["left/","right/"].entries()){
        const meta=await json(path+"manifest.json"), result=await json(path+"summary.json");
        const id=side?"right":"left";
        if(result.execution_status!=="COMPLETED"||comp.runs[id].run_id!==meta.run_id||
           meta.case_id!==pair[side].case_id||meta.case_id!==comp.case_ids[side]||
           meta.profile_id!==comp.profile_id||meta.time.step_ns!==1e8||
           (side && meta.settings.N!==next[0].meta.settings.N)) throw Error("Inconsistent "+id+" run");
        const parts=pair[side].components;
        const mass=geometry(parts,has(path+"mass.json")?await json(path+"mass.json"):null);
        const lines=(await read(path+"frames.jsonl")).trimEnd().split("\n");
        const run={lines,parts,mass,meta,summary:result};
        check(run);
        next.push(run);
        cards[side].querySelector("h2").textContent="Case "+meta.case_id+"  ·  "+result.viability;
      }
      runs=next;
      seek.max=runs[0].lines.length-1;seek.value=0;
      $("end").textContent=(seek.max/10).toFixed(1)+" s";
      $("speed").value=comp.profile_id==="T6"?"50":"1";
      $("main").hidden=false;
      status(comp.profile_id+" · Synthetic reference");
      summary();Trend.build(runs);
      select(comp.profile_id==="T4-E"?"eps":"light");
    }catch(e){fail(e);}
    finally{$("folder").disabled=picker.disabled=false;}
  }
  $("folder").onchange=async event=>{
    const input=event.target;
    const files=new Map([...input.files].map(f=>[f.webkitRelativePath.split("/").slice(1).join("/"),f]));
    if(picker.options.length) picker.value="";
    await load(p=>{
      if(!files.has(p)) throw Error("Missing "+p);
      return files.get(p).text();
    },p=>files.has(p));
    input.value="";
  };
  const embedded=window.SVC_DATA;
  if(embedded){
    for(const key of Object.keys(embedded)) picker.add(new Option(key,key));
    picker.hidden=false;
    picker.onchange=()=>{
      const data=embedded[picker.value];
      return load(async p=>{
        const bytes=Uint8Array.from(atob(data[p]),c=>c.charCodeAt(0));
        return new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"))).text();
      },p=>Object.hasOwn(data,p));
    };
    picker.onchange();
  }
})();
