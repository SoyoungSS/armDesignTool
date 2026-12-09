import test from 'node:test';
import assert from 'node:assert/strict';
import {optimizationInput,safeOptimizationInput} from './fixtures/optimization-input.mjs';
import {createConfigurationDraft,fillConceptParameters,buildConfigurationModel} from '../../shared/model/configuration.mjs';
import {forward} from '../../shared/kinematics/serial.mjs';
import {normalizeRequest,candidateModel} from '../../arm-parameter-optimization/scripts/lib/request.mjs';
import {evaluate} from '../../arm-parameter-optimization/scripts/lib/evaluate.mjs';
import {generatorGeometry,checkGeneratorPoses,resetGeometryRun} from '../../arm-parameter-optimization/scripts/lib/geometry-guard.mjs';
import {prepareDexteritySuite} from '../../arm-parameter-optimization/scripts/lib/dexterity.mjs';
function folding(mode){const draft=fillConceptParameters(createConfigurationDraft({template_id:'custom_serial',sequence:'RR'})),model=buildConfigurationModel(draft,{estimateMass:true}),point=forward(model,[0,0]).position_m;return {draft,model,concept_assumptions:true,ranges:{spacing_mm:[250,400]},task:{waypoints_world_m:[point,point],initial_q:[0,0],minimum_sigma:0,minimum_clearance_m:.001},settings:{budget:12},safety:{limit_mode:mode,range_samples:8}};}

test('actual adjacent generated rails reject the former skeleton-only candidate',()=>{
 resetGeometryRun();const raw=optimizationInput(),snapshot=JSON.stringify(raw),row=evaluate(normalizeRequest(raw),[600,450]);
 assert.equal(row.screen_feasible,false);assert.ok(row.failures.includes('operating_geometry'));assert.ok(row.safety.worst_case.parts.every(p=>p.endsWith('/rail')));assert.equal(row.verified,false);assert.equal(JSON.stringify(raw),snapshot);
});
test('folding collisions cannot be silently ignored; explicit working-limit mode restores feasibility',()=>{
 resetGeometryRun();const base=folding('keep'),keep=normalizeRequest(base),bad=evaluate(keep,[300]);assert.equal(bad.screen_feasible,false);assert.equal(bad.safety.limit_attempts.length,1);
 assert.deepEqual(bad.working_limits.J2,keep.model.joints[1].limits);
 const raw=structuredClone(base);raw.safety.limit_mode='optimize';const input=normalizeRequest(raw),row=evaluate(input,[300],{fine:true});assert.equal(row.screen_feasible,true,JSON.stringify(row.safety));assert.equal(row.geometry_validation.status,'passed');assert.equal(row.geometry_validation.fine,true);assert.ok(row.safety.range_fraction<1);
 for(const joint of input.model.joints){const range=row.working_limits[joint.id];assert.ok(range[0]>=joint.limits[0]&&range[1]<=joint.limits[1]);assert.ok(range[1]-range[0]>=(joint.limits[1]-joint.limits[0])*.5-1e-10);assert.deepEqual(row.mechanical_limits[joint.id],joint.limits);}
 assert.equal(prepareDexteritySuite(keep).task.dexterity_suite.suite_sha256,prepareDexteritySuite(input).task.dexterity_suite.suite_sha256);
 assert.equal(row.objectives.length,4);assert.ok(row.safety.static_critical_poses.length===2);assert.ok(row.geometry_validation.path_pose_count>1);
});
test('prismatic software limits do not shorten the physical guide or reduce mass',()=>{
 const input=normalizeRequest(optimizationInput()),full=candidateModel(input,[600,450]).model;
 const narrowed=candidateModel({...input,_working_limits:{J1:[.1,.4],J2:[.1,.3],J3:[.05,.2]}},[600,450]).model;
 assert.deepEqual(full.joints.map(j=>j.components),narrowed.joints.map(j=>j.components));assert.deepEqual(full.joints.map(j=>j.mechanical_limits),narrowed.joints.map(j=>j.mechanical_limits));
 const shape=model=>generatorGeometry(model).bundle.parts.map(p=>({id:p.id,size:p.size,T:p.T}));assert.deepEqual(shape(full),shape(narrowed));
});
test('shared generator catches the same static-labelled folded pose; dimensions remain fixed',()=>{
 const input=normalizeRequest(folding('keep')),model=candidateModel(input,[300]).model;
 const bundle=generatorGeometry(model).bundle,checked=checkGeneratorPoses(model,[{q:[0,2.6],stage:'static_critical_regression'}],.001);
 assert.equal(checked.status,'failed');assert.equal(checked.worst_case.stage,'static_critical_regression');assert.ok(checked.worst_case.overlap_evidence_m>0);assert.deepEqual(generatorGeometry(model).bundle,bundle);
});
test('safe generated assembly passes geometry, and requested safety modes are validated',()=>{
 resetGeometryRun();const raw=safeOptimizationInput(),row=evaluate(normalizeRequest(raw),[300],{fine:true});assert.equal(row.screen_feasible,true);assert.equal(row.geometry_validation.status,'passed');assert.ok(row.geometry_validation.range_pose_count>0);
 assert.throws(()=>normalizeRequest({...raw,safety:{limit_mode:'disable'}}),/限位/);assert.throws(()=>normalizeRequest({...raw,safety:{minimum_range_fraction:.01}}),/范围/);
});
