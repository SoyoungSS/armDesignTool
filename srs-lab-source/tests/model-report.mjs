import test from 'node:test';
import assert from 'node:assert/strict';
import {modelReportHTML} from '../server/model-report.mjs';
test('human model report shows failures, exact pose, repair history and escapes model evidence',()=>{
 const html=modelReportHTML({id:'example',metadata:{name:'<script>alert(1)</script>',simulation_ready:false,simulation_blockers:['支座干涉 <unsafe>'],validation_summary:{inventory_validation:'failed'}},manifest:{targets:{mujoco:{generated:true,status:'failed',static_checks:'passed',collision_validation:'failed',runtime_validation:'pending'}}},validation:{collision_review:{status:'failed',coverage:{pose_count:32},findings:[{parts:['J1_link/J2_support','J2_link/beam'],status:'failed',pose:'sample_2',overlap_evidence_m:.0201,method:'box_sat_overlap',q:{J2:Math.PI/2}}],worst_case:{pose:'sample_2'}}},acceptance:{stop_reason:'repair_budget_exhausted',attempts:[{index:1,repair:{to_m:.004},collision_status:'failed',protected_data_unchanged:true,inventory_passed:true,worst_case:{overlap_evidence_m:.0201}}]},normalized:{model:{joints:[{name:'J2',type:'revolute'}]}}});
 assert.match(html,/未通过场景模型接入检查/);assert.match(html,/20.10/);assert.match(html,/90.00/);assert.match(html,/4.00 mm/);assert.match(html,/pose=sample_2#models3d/);assert.match(html,/达到自动修复次数上限/);assert.match(html,/&lt;script&gt;/);assert.doesNotMatch(html,/<script>/);assert.doesNotMatch(html,/<unsafe>/);
});
test('legacy report with missing acceptance does not pretend automatic repairs or runtime certification',()=>{
 const html=modelReportHTML({id:'legacy',metadata:{name:'old',simulation_ready:false},manifest:{targets:{}},validation:{}});
 assert.match(html,/历史模型/);assert.match(html,/未提供自动修复记录/);assert.match(html,/缺少记录不能推定通过/);
});
