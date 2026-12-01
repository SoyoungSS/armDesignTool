import test from 'node:test';
import assert from 'node:assert/strict';
import {assessSceneReadiness,readSceneReadiness} from '../server/scene-readiness.mjs';
const manifest=()=>({targets:{mujoco:{generated:true,status:'static_checked',static_checks:'passed',assembly_validation:'passed',collision_validation:'passed',runtime_validation:'passed'}}});
const validation=()=>({collision_review:{status:'passed'},module_packing:{status:'passed'}});
test('generated or compilable files are not a scene acceptance verdict',()=>{
 const m=manifest(),v=validation();assert.equal(assessSceneReadiness(m,v).simulation_ready,true);
 m.targets.mujoco.status='failed';m.targets.mujoco.collision_validation='failed';v.collision_review={status:'failed',worst_case:{status:'failed',pose:'sample_2',parts:['J2_support','beam'],overlap_evidence_m:.0201022428186}};
 const report=assessSceneReadiness(m,v);assert.equal(report.simulation_ready,false);assert.match(report.simulation_blockers.join('；'),/20.10 mm/);
 for(const status of ['needs_review','not_evaluated',undefined]){const review=validation();review.collision_review.status=status;assert.equal(assessSceneReadiness(manifest(),review).simulation_ready,false);}
 const runtime=manifest();runtime.targets.mujoco.runtime_validation='failed';assert.equal(assessSceneReadiness(runtime,validation()).simulation_ready,false);
});
test('missing reports block scenario use rather than inheriting a cached success label',async()=>{
 const state=await readSceneReadiness('/tmp/arm-no-such-check-report');assert.equal(state.simulation_ready,false);assert.match(state.simulation_blockers.join('；'),/报告缺失/);
 const m=manifest();delete m.targets.mujoco.assembly_validation;assert.equal(assessSceneReadiness(m,validation()).simulation_ready,false);
 const v=validation();v.module_packing.status='needs_review';assert.equal(assessSceneReadiness(manifest(),v).simulation_ready,false);
});

test('pending runtime and missing checked-export certificate cannot be accepted',()=>{
 const m=manifest();m.targets.mujoco.runtime_validation='pending';assert.equal(assessSceneReadiness(m,validation()).simulation_ready,false);
 m.targets.mujoco.runtime_validation='passed';m.checked_export={policy:'checked-export-v1'};assert.equal(assessSceneReadiness(m,validation()).simulation_ready,false);
 assert.equal(assessSceneReadiness(m,validation(),{outcome:'accepted',scene_ready:true,inventory_passed:true}).simulation_ready,true);
});
