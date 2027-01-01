"use strict";
const assert=require("node:assert/strict");
const elements={metric:{replaceChildren(...options){this.options=options;}},av:{},bv:{},
  trend:{clientWidth:0,getBoundingClientRect:()=>({left:0,width:285})}};
global.document={getElementById:id=>elements[id]};
global.Option=function(name,key){this.value=key;};
require("../src/view/trend.js");
function run(id,flux) {
  const meta={case_id:id,profile_id:"T4-I",run_id:id,time:{step_ns:100000000},settings:{}};
  const lines=[0,1,2].map(k=>JSON.stringify({
    k,case_id:id,profile_id:"T4-I",run_id:id,time_ns:k*1e8,quality:"VALID",
    state:{temperature_k:293.15+k,soc:null},interval:k===2?null:{irradiance_w_m2:flux}
  }));
  return {meta,lines};
}
const pair=[run("A",0),run("B",1000)];
Trend.build(pair);
Trend.render("light",0);
assert.equal(elements.av.textContent,"L A  0 W/m²");
assert.equal(elements.bv.textContent,"R B  1000 W/m²");
Trend.render("light",2);
assert.ok(elements.av.textContent.endsWith("—"));
Trend.render("thermal",2);
assert.ok(elements.av.textContent.endsWith("295.15 K"));
elements.metric.value="soc";
Trend.render("thermal",0);
assert.ok(elements.av.textContent.endsWith("—"));
assert.equal(Trend.seekAt({clientX:175}),1);
assert.equal(Trend.seekAt({clientX:-50}),0);
assert.equal(Trend.seekAt({clientX:400}),2);
pair[1].lines.reverse();
assert.throws(()=>Trend.build(pair),/mismatch/);
