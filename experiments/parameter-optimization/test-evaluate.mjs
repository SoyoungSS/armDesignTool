import test from 'node:test';
import assert from 'node:assert/strict';
import {TASK,evaluate,modelFor,pointSegment,segmentDistance,proxyClearance} from './evaluate.mjs';
import {forward} from '../../shared/kinematics/serial.mjs';

test('capsule distances detect crossing, parallel and degenerate segments',()=>{
 assert.equal(segmentDistance([0,0,0],[1,0,0],[.5,-1,0],[.5,1,0]),0);
 assert.equal(segmentDistance([0,0,0],[1,0,0],[0,1,0],[1,1,0]),1);
 assert.equal(segmentDistance([0,0,0],[0,0,0],[1,0,0],[1,0,0]),1);
 assert.equal(pointSegment([.5,1,0],[0,0,0],[1,0,0]),1);
});

test('every geometry change updates mass and inertia without moving the base',()=>{
 const a=modelFor([220,260]),b=modelFor([340,380]);
 assert.deepEqual(a.base_in_world,b.base_in_world);
 assert.notEqual(a.joints[1].components[0].mass_kg,b.joints[1].components[0].mass_kg);
 assert.notDeepEqual(a.joints[1].components[0].inertia_kg_m2,b.joints[1].components[0].inertia_kg_m2);
 assert.equal(a.configuration.joint_sequence,'RRRRRRR');
 const light=modelFor([220,260],{...TASK,density_kg_m3:1000});assert.equal(light.joints[1].components[0].mass_kg,a.joints[1].components[0].mass_kg/2);
 assert.throws(()=>modelFor([0,200]),/bounds/);
});

test('three existing kernels evaluate the same fixed task and do not add static gravity twice',()=>{
 const result=evaluate([300,300],{evidence:true});
 assert.equal(result.screen_feasible,true);assert.equal(result.cycle_s,7);assert.equal(result.sample_count,71);
 assert.equal(result.evidence.motion.input_snapshot.trajectory.kind,'samples');
 assert.equal(result.evidence.motion.input_snapshot.trajectory.derivatives,'estimate');
 assert.ok(result.max_ik_step_rad<.25);assert.ok(result.max_position_error_m<=TASK.ik.position_tolerance_m);
 const model=result.evidence.model,first=result.evidence.motion.samples[0];
 assert.ok(Math.hypot(...first.tcp_base.position_m.map((v,i)=>v-TASK.start[i]))<.0005);
 assert.ok(result.joint_dynamics.every(j=>Number.isFinite(j.peak)&&Number.isFinite(j.rms)));
 // Inspect zero-speed hold: dynamic effort equals the matching gravity statics, not twice that value.
 const t=result.evidence.motion.samples.findIndex(s=>Math.abs(s.time_s-3.4)<1e-8),s=result.evidence.motion.samples[t];
 const pose=result.evidence.statics.poses[t/2];
 assert.ok(pose);
 for(let j=0;j<7;j++)assert.ok(Math.abs(s.effort[j]-pose.holding_load[j])<.01);
 assert.deepEqual(model.base_in_world,TASK.base);
});

test('task failure, limited drive capability and obstacle collision cannot win on low mass',()=>{
 const short=evaluate([180,180]);assert.equal(short.screen_feasible,false);assert.ok(short.failures.includes('task_pose_unresolved'));
 const limited=evaluate([300,300],{task:{...TASK,peak_Nm:Array(7).fill(.001)}});assert.equal(limited.screen_feasible,false);assert.ok(limited.failures.includes('synthetic_drive_capacity'));
 const model=modelFor([300,300]);const q=[0,-1,0,2,0,-1,0],p=forward(model,q).nodes[3];
 assert.ok(proxyClearance(model,q,{...TASK,obstacle:{center_m:p,radius_m:.04}})<0);
 const fast=evaluate([300,300],{task:{...TASK,velocity_rad_s:.001}});assert.equal(fast.screen_feasible,false);assert.ok(fast.failures.includes('sampled_motion_limits'));
});
