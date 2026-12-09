import test from 'node:test';
import assert from 'node:assert/strict';
import {taskRequirements,assertExecutionScope,completionSummary,sceneAgentTimeout} from '../server/scene-requirements.mjs';
test('five objects and 5kg survive planning, with explicit proxy opt-in only',()=>{
 const input={description:'分拣最大负载5kg，将桌面上5个杂乱物品按顺序摆到左上角'};
 assert.deepEqual(taskRequirements(input),{execution_scope:'task',kind:'object_transfer',tcp_site:'tool_frame',object_count:5,maximum_object_mass_kg:5,ordered:true});
 assert.equal(taskRequirements({description:'搬运五件散放方块'}).object_count,5);
 assert.equal(taskRequirements({description:'速度减半'},input).object_count,5);
 const revised={description:'速度减半',task_requirements:taskRequirements(input)};assert.equal(taskRequirements({description:'负载改为1kg'},revised).maximum_object_mass_kg,1);assert.equal(taskRequirements({description:'负载改为1kg'},revised).object_count,5);
 assert.equal(taskRequirements({description:input.description,execution_scope:'load_proxy'}).kind,'load_proxy');
 assert.throws(()=>assertExecutionScope('load_proxy',input),/不能自动降级/);
});
test('legacy proxy completion is not original task success, and motion-only task claims need object evidence',()=>{
 const input={description:'搬运5个物品'};
 assert.equal(completionSummary(input,{simulation_scope:'load_proxy',measured:{status:'passed'}}).request_fulfilled,false);
 assert.equal(completionSummary(input,{simulation_scope:'task',measured:{status:'passed'}}).task_verified,false);
 assert.equal(completionSummary(input,{simulation_scope:'task',measured:{status:'passed',task_acceptance:{status:'passed'}}}).task_verified,true);
});

test('complex object tasks receive a larger bounded construction budget with administrator override',()=>{
 const input={description:'分拣5个物品'};assert.equal(sceneAgentTimeout(input,'scene.plan',{}),300000);assert.equal(sceneAgentTimeout(input,'scene.prepare',{}),600000);assert.equal(sceneAgentTimeout(input,'scene.prepare',{ARM_SCENE_AGENT_TIMEOUT_MS:'120000'}),120000);
});
