import test from 'node:test';
import assert from 'node:assert/strict';
import {optimizationInput,safeOptimizationInput} from './fixtures/optimization-input.mjs';
import {normalizeRequest} from '../../arm-parameter-optimization/scripts/lib/request.mjs';
import {evaluate} from '../../arm-parameter-optimization/scripts/lib/evaluate.mjs';
import {prepareRandomSuite} from '../../arm-parameter-optimization/scripts/lib/random-suite.mjs';
import {prepareDexteritySuite,evaluateDexterity} from '../../arm-parameter-optimization/scripts/lib/dexterity.mjs';
import {dominates,balanced,crowding} from '../../arm-parameter-optimization/scripts/lib/search.mjs';

test('default suite really contains and evaluates 100 distinct trajectories',()=>{
 const raw=safeOptimizationInput();raw.task={mode:'random',minimum_sigma:0};const input=prepareDexteritySuite(prepareRandomSuite(normalizeRequest(raw)));
 assert.equal(input.task.trajectory_suite.length,100);assert.equal(new Set(input.task.trajectory_suite.map(t=>t.seed)).size,100);
 const row=evaluate(input,[300]);assert.equal(row.screen_feasible,true);assert.equal(row.passed_trajectory_count,100);assert.equal(row.skipped_trajectory_count,0);assert.equal(row.objectives.length,4);
 assert.equal(row.dexterity.orientation_count,8);assert.equal(row.objectives[3],1-row.dexterity.pose_success_rate);assert.equal(row.geometry_validation.status,'passed');
 const bad=structuredClone(raw);bad.task.trajectory_count=301;assert.throws(()=>normalizeRequest(bad),/300/);
});

test('all candidate geometries share fixed task voxels and orientations, and multiple orientations affect the objective',()=>{
 const input=prepareDexteritySuite(normalizeRequest(optimizationInput('srs7'))),suite=structuredClone(input.task.dexterity_suite);
 assert.equal(suite.points_world_m.length,27);assert.equal(suite.orientations_world_rpy_rad.length,8);
 const a=evaluateDexterity(input,input.dimension_keys.map(k=>Number(input.draft.parameters[k])),{evidence:true});
 assert.equal(a.summary.pose_query_count,216);assert.ok(a.summary.pose_success_rate<=a.summary.ik_pose_success_rate);
 assert.equal(a.analysis.scope.orientation_checked,true);assert.equal(a.analysis.mode,'pose_reachability');
 const b=evaluateDexterity(input,[200,200]);assert.equal(a.summary.suite_sha256,b.summary.suite_sha256);assert.ok(b.summary.pose_success_rate<=b.summary.ik_pose_success_rate);assert.deepEqual(input.task.dexterity_suite,suite);
 const fine=evaluateDexterity(input,[200,200],{fine:true});assert.equal(fine.summary.pose_query_count,216);assert.equal(fine.summary.suite_sha256,suite.suite_sha256);
});

test('the fourth objective participates in dominance, diversity and balanced recommendation',()=>{
 const a={screen_feasible:true,objectives:[1,.2,.2,.1]},b={screen_feasible:true,objectives:[1,.2,.2,.9]},middle={screen_feasible:true,objectives:[1,.2,.2,.5]};
 assert.equal(dominates(a,b),true);assert.ok(balanced(a,1)<balanced(b,1));const distance=crowding([a,middle,b],[0,1,2]);assert.equal(distance.get(0),Infinity);assert.equal(distance.get(2),Infinity);assert.ok(distance.get(1)>0);
});

test('SCARA evaluates multiple yaw poses instead of impossible arbitrary six-dimensional orientations',()=>{
 const input=prepareDexteritySuite(normalizeRequest(optimizationInput('scara4'))),suite=input.task.dexterity_suite;
 assert.equal(suite.orientation_domain,'scara_yaw');assert.equal(suite.orientations_world_rpy_rad.length,8);
 const row=evaluateDexterity(input,input.dimension_keys.map(k=>Number(input.draft.parameters[k])));assert.equal(row.summary.full_orientation_dexterity_evaluated,false);assert.ok(row.summary.pose_success_rate>=0&&row.summary.pose_success_rate<=1);
});

test('IK solutions in a proxy obstacle do not increase dexterity score',()=>{
 const raw=optimizationInput('srs7');raw.task.obstacles=[{center_m:raw.task.waypoints_world_m[0],radius_m:1}];
 const input=prepareDexteritySuite(normalizeRequest(raw)),row=evaluateDexterity(input,input.dimension_keys.map(k=>Number(input.draft.parameters[k])));
 assert.ok(row.summary.ik_pose_success_rate>0);assert.equal(row.summary.pose_success_rate,0);assert.ok(row.summary.collision_rejected_pose_count>0);assert.ok(row.eligibility.every(p=>p.eligible_orientation_count===0));
});
