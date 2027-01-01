"use strict";
const assert = require("node:assert/strict");
require("../src/view/scene.js");
const state = {r_eci_m:[0,7e6,0], v_eci_m_s:[-7546,0,0],
               q_eci_from_body_xyzw:[0,0,Math.SQRT1_2,Math.SQRT1_2]};
function check(actual, expected) {
  assert(actual.every((v,i)=>Math.abs(v-expected[i])<1e-12));
}
check(Scene.frame(state,"eci")([1,0,0]),[0,1,0]);
check(Scene.frame(state,"free")([0,1,0]),[-1,0,0]);
check(Scene.frame(state,"body")([1,0,0]),[1,0,0]);
check(Scene.frame(state,"lvlh")([1,0,0]),[0,0,-1]);
check(Scene.frame(state,"lvlh")([0,1,0]),[1,0,0]);
check(Scene.frame(state,"lvlh")([0,0,1]),[0,-1,0]);
state.q_eci_from_body_xyzw=state.q_eci_from_body_xyzw.map(x=>-x);
check(Scene.frame(state,"eci")([1,0,0]),[0,1,0]);
