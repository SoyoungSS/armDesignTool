import {createConfigurationDraft,fillConceptParameters,buildConfigurationModel} from '../../../shared/model/configuration.mjs';
import {forward,mv,rpy,add} from '../../../shared/kinematics/serial.mjs';
export function optimizationInput(template_id='cartesian3'){
 const draft=fillConceptParameters(createConfigurationDraft({template_id,id:'test-optimization-decision',confirmed_at:'2026-12-01T00:00:00.000Z'})),model=buildConfigurationModel(draft,{estimateMass:true});
 const active=model.joints.filter(j=>j.type!=='fixed'),q=template_id==='srs7'?[0,-.6,0,1.2,0,-.6,0]:active.map(j=>j.type==='prismatic'?.1:0),end=q.map((v,i)=>i===1?v+.03:v),a=forward(model,q).position_m,b=forward(model,end).position_m;
 return {draft,model,concept_assumptions:true,ranges:template_id==='cartesian3'?{x_stroke_mm:[300,650],y_stroke_mm:[300,500]}:{upper_arm_mm:[200,350],forearm_mm:[200,350]},task:{waypoints_world_m:[a,b,a],initial_q:q,minimum_sigma:.01,minimum_clearance_m:.001,uncertainty_fraction:.2},settings:{budget:12,seed:42,step_mm:5}};
}
// A genuinely separated generated assembly for optimizer/API acceptance tests.
// The former Cartesian fixture deliberately remains available to detect its rail interference.
export function safeOptimizationInput(template_id){
 if(template_id==='srs7')return optimizationInput(template_id);
 const draft=fillConceptParameters(createConfigurationDraft({template_id:'custom_serial',sequence:'R',id:'safe-optimization-decision',confirmed_at:'2026-12-01T00:00:00.000Z'})),model=buildConfigurationModel(draft,{estimateMass:true});
 const a=forward(model,[.2]).position_m,b=forward(model,[.23]).position_m;
 return {draft,model,concept_assumptions:true,ranges:{spacing_mm:[250,350]},task:{waypoints_world_m:[a,b,a],initial_q:[.2],minimum_sigma:0,minimum_clearance_m:.001,uncertainty_fraction:.2},settings:{budget:12,seed:42,step_mm:5},safety:{range_samples:8}};
}
