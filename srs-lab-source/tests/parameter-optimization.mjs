import test from 'node:test';
import assert from 'node:assert/strict';
import {optimizationInput,safeOptimizationInput} from './fixtures/optimization-input.mjs';
import {normalizeRequest,candidateModel,sourceHash} from '../../arm-parameter-optimization/scripts/lib/request.mjs';
import {evaluate,evaluateSingle,evaluateTrajectories} from '../../arm-parameter-optimization/scripts/lib/evaluate.mjs';
import {sobol,dominates,fronts,optimize} from '../../arm-parameter-optimization/scripts/lib/search.mjs';
import {makeDH,dhForward} from '../../arm-parameter-optimization/scripts/lib/dh.mjs';
import {createConfigurationDraft,fillConceptParameters,buildConfigurationModel} from '../../shared/model/configuration.mjs';
import {forward,rpy,mv,add} from '../../shared/kinematics/serial.mjs';

test('native Sobol and feasibility-first non-dominated sorting are reproducible',()=>{
 assert.deepEqual(sobol(4,6),[[0,0,0,0,0,0],[.5,.5,.5,.5,.5,.5],[.75,.25,.25,.25,.75,.75],[.25,.75,.75,.75,.25,.25]]);
 assert.deepEqual(sobol(16,6,42),sobol(16,6,42));assert.notDeepEqual(sobol(16,6,42),sobol(16,6,43));
 const good={screen_feasible:true,objectives:[5,5,5]},bad={screen_feasible:false,objectives:[0,0,0],violation:1};assert.equal(dominates(good,bad),true);assert.deepEqual(fronts([bad,good]),[[1],[0]]);
});
test('request rejects missing consent, unknown dimensions, partial capabilities and modified geometry',()=>{
 const raw=optimizationInput();assert.throws(()=>normalizeRequest({...raw,concept_assumptions:false}),/概念/);
 assert.throws(()=>normalizeRequest({...raw,ranges:{arbitrary:[1,2]}}),/不属于/);
 assert.throws(()=>normalizeRequest({...raw,capacities:{J1:{peak:10,continuous:5}}}),/对象/);
 const edited=structuredClone(raw);edited.model.joints[1].origin.xyz_m[0]+=.1;assert.throws(()=>normalizeRequest(edited),/高级/);
 const conflict=structuredClone(raw);conflict.model.configuration.decision_id='other';assert.throws(()=>normalizeRequest(conflict),/不一致/);
});
test('world installation transforms once and candidate travel limits match new dimensions',()=>{
 const raw=optimizationInput(),R=rpy([0,Math.PI/2,0]),p=[.3,.2,.5];raw.task.base_in_world={xyz_m:p,rpy_rad:[0,Math.PI/2,0]};raw.task.waypoints_world_m=raw.task.waypoints_world_m.map(v=>add(p,mv(R,v)));
 const input=normalizeRequest(raw),row=evaluateSingle(input,[600,450]);assert.equal(row.screen_feasible,true);assert.ok(row.max_position_error_m<.001);
 const a=candidateModel(input,[600,450]),b=candidateModel(input,[600,600]);assert.deepEqual(a.model.base_in_world,raw.task.base_in_world);assert.deepEqual(a.model.joints[1].limits,b.model.joints[1].limits);assert.notDeepEqual(a.model.joints[1].mechanical_limits,b.model.joints[1].mechanical_limits);assert.notEqual(a.model.joints[1].components[0].mass_kg,b.model.joints[1].components[0].mass_kg);assert.equal(sourceHash(raw),input.source_sha256);
});
test('three kernels retain all prismatic joints and reject impossible tasks, collisions and low capability',()=>{
 const raw=optimizationInput(),row=evaluateSingle(normalizeRequest(raw),[600,450],{evidence:true});assert.equal(row.screen_feasible,true);assert.equal(row.coverage,1);assert.equal(row.joint_dynamics.length,3);assert.ok(row.joint_dynamics.every(j=>j.unit==='N'));assert.equal(row.evidence.motion.summary.duration_s,8);assert.equal(row.demand_kind,'relative_requirement');
 const impossible=structuredClone(raw);impossible.task.waypoints_world_m[1]=[50,50,50];assert.equal(evaluateSingle(normalizeRequest(impossible),[600,450]).screen_feasible,false);
 const capacity=structuredClone(raw);capacity.capacities=Object.fromEntries(['J1','J2','J3'].map(id=>[id,{peak:.001,continuous:.001}]));assert.ok(evaluateSingle(normalizeRequest(capacity),[600,450]).failures.includes('drive_capacity'));
 const collision=structuredClone(raw);collision.task.obstacles=[{center_m:[0,0,.1],radius_m:1}];assert.ok(evaluateSingle(normalizeRequest(collision),[600,450]).failures.includes('proxy_collision'));
});
test('search returns only reproducibly refined models or no recommendation without relaxing constraints',async()=>{
 const input=normalizeRequest(safeOptimizationInput()),a=await optimize(input),b=await optimize(input);assert.equal(a.status,'completed');assert.ok(a.verified.length);assert.equal(a.recommended_id,b.recommended_id);assert.deepEqual(a.verified,b.verified);assert.ok(a.verified.every(v=>v.verified&&a.models[v.id]));assert.ok(a.rechecks.every(v=>!v.passed||v.heavy.screen_feasible&&v.independent.screen_feasible));
 const bad=optimizationInput();bad.task.waypoints_world_m[1]=[50,50,50];const none=await optimize(normalizeRequest(bad));assert.equal(none.status,'no_feasible_solution');assert.equal(none.recommended_id,null);assert.deepEqual(none.models,{});
});
for(const template_id of ['serial6','srs7','scara4','cartesian3','custom_serial'])test(template_id+' DH with fixed transforms reproduces public FK',()=>{
 const model=buildConfigurationModel(fillConceptParameters(createConfigurationDraft({template_id,sequence:'RPFPR'})),{estimateMass:true}),dh=makeDH(model),active=model.joints.filter(j=>j.type!=='fixed');assert.equal(dh.verification.passed,true);assert.equal(dh.rows.length,active.length);
 const q=active.map(j=>j.limits[0]+.37*(j.limits[1]-j.limits[0])),a=forward(model,q),b=dhForward(dh,q);assert.ok(Math.hypot(...a.position_m.map((v,i)=>v-b.position_m[i]))<1e-7);
});

test('random suite is reproducible, varies its poses and seed, and stays fixed across candidate geometry',async()=>{
 const {prepareRandomSuite}=await import('../../arm-parameter-optimization/scripts/lib/random-suite.mjs');
 const raw=optimizationInput();raw.task={mode:'random',trajectory_count:4};const normalized=normalizeRequest(raw),a=prepareRandomSuite(normalized),b=prepareRandomSuite(normalized);
 assert.equal(a.task.trajectory_suite.length,4);assert.deepEqual(a.task.trajectory_suite,b.task.trajectory_suite);assert.notEqual(a.task.trajectory_suite[0].coarse[0].position_world_m.join(','),a.task.trajectory_suite[1].coarse[0].position_world_m.join(','));
 assert.equal(normalized.task.trajectory_suite,undefined);const digest=a.task.suite_metadata.suite_sha256;
 const good=evaluateTrajectories(a,[600,450]);assert.equal(good.screen_feasible,true);assert.equal(good.passed_trajectory_count,4);assert.equal(good.skipped_trajectory_count,0);assert.equal(good.trajectory_results.length,4);
 const different=evaluateTrajectories(a,[620,460]);assert.equal(different.trajectory_count,4);assert.equal(a.task.suite_metadata.suite_sha256,digest);
 const changed=structuredClone(raw);changed.task.random_seed=43;assert.notEqual(prepareRandomSuite(normalizeRequest(changed)).task.suite_metadata.suite_sha256,digest);
 const short=evaluateTrajectories(a,[10,10]);assert.equal(short.screen_feasible,false);assert.ok(short.skipped_trajectory_count>0);assert.equal(short.evaluated_trajectory_count+short.skipped_trajectory_count,4);
});

test('random optimization needs no manual task points and every verified candidate passes the complete suite',async()=>{
 const raw=safeOptimizationInput();raw.task={mode:'random',trajectory_count:3,minimum_sigma:0};const result=await optimize(normalizeRequest(raw));
 assert.equal(result.status,'completed');assert.equal(result.trajectory_suite.count,3);assert.ok(result.verified.length);
 for(const row of result.verified){assert.equal(row.trajectory_count,3);assert.equal(row.passed_trajectory_count,3);assert.equal(row.evaluated_trajectory_count,3);assert.equal(row.skipped_trajectory_count,0);assert.ok(row.trajectory_results.every(r=>r.screen_feasible));}
 const defaults=optimizationInput();defaults.task={mode:'random'};assert.equal(normalizeRequest(defaults).task.trajectory_count,100);
 const invalid=structuredClone(raw);invalid.task.trajectory_count=2.5;assert.throws(()=>normalizeRequest(invalid),/整数/);
});
