import test from 'node:test';
import assert from 'node:assert/strict';
import {CONFIGURATION_TEMPLATES,createConfigurationDraft,fillConceptParameters,buildConfigurationModel,jointSequence} from '../../shared/model/configuration.mjs';
import {validateDesignModel} from '../../shared/model/design-model.mjs';
import {prepareRequests} from '../server/module-specs.mjs';
import {simulationInput} from '../server/simulation-export.mjs';
import {forward} from '../../shared/kinematics/serial.mjs';
import {analyze as statics} from '../../arm-statics-parametric/scripts/lib/statics.mjs';
import {analyze as workspace} from '../../arm-workspace-parametric/scripts/lib/workspace.mjs';
import {analyze as motion,hash} from '../../arm-kinematics-dynamics/scripts/lib/analyze.mjs';

test('unknown dimensions remain a draft until the user explicitly requests concept values',()=>{
 const draft=createConfigurationDraft({template_id:'scara4'});
 assert.ok(Object.values(draft.parameters).every(v=>v===''));assert.throws(()=>buildConfigurationModel(draft),/请填写/);
 const filled=fillConceptParameters(draft);assert.ok(Object.values(draft.parameters).every(v=>v===''));
 const model=buildConfigurationModel(filled,{estimateMass:true});assert.equal(jointSequence(model),'RRPR');assert.equal(model.configuration.parameter_mode,'concept');
 assert.ok(model.joints.every(j=>j.simulation_limits===undefined));
 const manual=buildConfigurationModel(filled);assert.ok(manual.joints.every(j=>j.components===undefined));
});
for(const template_id of Object.keys(CONFIGURATION_TEMPLATES).filter(id=>id!=='unsupported'))test(template_id+' model propagates exact joints and provenance through all three kernels and export',()=>{
 const draft=fillConceptParameters(createConfigurationDraft({template_id,sequence:'RPRF'}));
 const model=buildConfigurationModel(draft,{estimateMass:true});validateDesignModel(model,{require:'inertial_properties'});
 const count=model.joints.filter(j=>j.type!=='fixed').length,requests=prepareRequests(model);
 requests.statics.options.search.samples=8;requests.workspace.options.sampling.samples=8;requests.motion.trajectory.sample_dt_s=.1;
 const s=statics(requests.statics),w=workspace(requests.workspace),m=motion(requests.motion);
 assert.equal(s.summary.length,count);assert.equal(m.joint_ids.length,count);assert.equal(w.joint_names.length,count);
 assert.ok(m.samples.every(sample=>sample.q.length===count&&sample.effort.every(Number.isFinite)));
 for(const j of model.joints.filter(j=>j.type==='prismatic')){assert.equal(s.summary.find(row=>row.joint===j.name).unit,'N');assert.equal(m.summary.dynamic_joints.find(row=>row.joint_id===j.id).effort_unit,'N');}
 assert.equal(w.design_model_info.configuration.decision_id,draft.id);
 assert.equal(s.design_model_info.configuration.template_id,template_id);
 const limits=Object.fromEntries(model.joints.filter(j=>j.type!=='fixed').map(j=>[j.id,{effort:100,velocity:1}]));
 const exported=simulationInput({design_model:model,robot_name:'Test_'+template_id,targets:['mujoco'],limits});
 assert.equal(exported.model.joints.length,model.joints.length);assert.deepEqual(exported.metadata.configuration,model.configuration);
 assert.equal(exported.metadata.design_model_sha256,hash(model));
 for(const j of exported.model.joints)assert.equal(j.type,model.joints.find(x=>x.name===j.name).type);
});

test('SCARA and cartesian parameters generate the expected FK and reject incompatible axis edits',()=>{
 const d=fillConceptParameters(createConfigurationDraft({template_id:'scara4'}));Object.assign(d.parameters,{base_height_mm:400,upper_arm_mm:300,forearm_mm:200,tool_mm:50});
 const m=buildConfigurationModel(d,{estimateMass:true});const f=forward(m,[0,0,.1,0]);
 f.position_m.forEach((v,i)=>assert.ok(Math.abs(v-[.5,0,.25][i])<1e-10));
 const wrong=structuredClone(m);wrong.joints[1].axis=[0,1,0];assert.throws(()=>validateDesignModel(wrong),/SCARA/);
 const wrongCount=structuredClone(m);wrongCount.joints.push({...wrongCount.joints[0],id:'extra',name:'extra'});assert.throws(()=>validateDesignModel(wrongCount),/类型\/数量/);
 const c=buildConfigurationModel(fillConceptParameters(createConfigurationDraft({template_id:'cartesian3'})),{estimateMass:true});
 c.joints[1].origin.rpy_rad=[0,0,Math.PI/2];assert.throws(()=>validateDesignModel(c),/正交/);
});

test('unsupported and contradictory candidate choices never become a serial model',()=>{
 const selection={input:{},result:{candidates:[{id:'D',name:'Delta 并联机械臂',status:'conditional',configuration:{arm_dof:3,axis_layout:'Delta'}}]}};
 assert.throws(()=>createConfigurationDraft({template_id:'cartesian3',selection,candidate_id:'D'}),/未支持的拓扑/);
 const draft=createConfigurationDraft({template_id:'unsupported',selection,candidate_id:'D'});assert.equal(draft.status,'unsupported_topology');assert.throws(()=>buildConfigurationModel(draft),/暂|尚不能/);
 selection.result.candidates[0]={id:'S',name:'SCARA',status:'candidate',configuration:{arm_dof:4}};
 assert.throws(()=>createConfigurationDraft({template_id:'srs7',selection,candidate_id:'S'}),/自由度/);
 selection.result.candidates[0].status='excluded';assert.throws(()=>createConfigurationDraft({template_id:'scara4',selection,candidate_id:'S'}),/排除/);
});
