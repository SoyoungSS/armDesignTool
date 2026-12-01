import {candidateModel,fail} from './request.mjs';
import {generateRandomTrajectories} from '../../../arm-kinematics-dynamics/scripts/lib/random-trajectory.mjs';
import {generate,validateLimits} from '../../../arm-kinematics-dynamics/scripts/lib/trajectory.mjs';
import {forward,rpy,mv,add} from '../../../shared/kinematics/serial.mjs';
import {hash} from '../../../arm-kinematics-dynamics/scripts/lib/analyze.mjs';
import {clearance,metric} from './geometry.mjs';
const rng=seed=>{let v=seed>>>0;return()=>((v=(Math.imul(v,1664525)+1013904223)>>>0)/4294967296);};
export function prepareRandomSuite(input,{progress=()=>{}}={}){
 if(input.task.mode!=='random'||input.task.trajectory_suite)return input;
 const result={...input,task:{...input.task}},task=result.task,values=input.dimension_keys.map(k=>Number(input.draft.parameters[k])),{model}=candidateModel(input,values),active=model.joints.filter(j=>j.type!=='fixed');
 const B=rpy(task.base_in_world.rpy_rad),world=q=>add(task.base_in_world.xyz_m,mv(B,forward(model,q).position_m));
 const L=Math.max(.1,...input.dimension_keys.map(k=>input.ranges[k][1]/1000));
 const random=rng(task.random_seed),limits=Object.fromEntries(active.map(j=>[j.id,{velocity_max:j.type==='revolute'?task.velocity_R:task.velocity_P,acceleration_max:j.type==='revolute'?task.acceleration_R:task.acceleration_P}]));
 const angleHint=input.draft.template_id==='srs7'?[0,-.6,0,1.2,0,-.6,0]:input.draft.template_id==='serial6'?[0,-.6,1.1,0,-.5,0]:input.draft.template_id==='scara4'?[.2,-.8,null,.2]:null;
 const center=active.map((j,i)=>Math.max(j.limits[0],Math.min(j.limits[1],angleHint?.[i]??(j.limits[0]+.4*(j.limits[1]-j.limits[0])))));
 const suite=[],attemptLimit=task.trajectory_count*30;let attempts=0;
 while(suite.length<task.trajectory_count&&attempts<attemptLimit){
  const attempt=attempts++,start=center.map((v,i)=>{const [lo,hi]=active[i].limits,span=hi-lo;return Math.max(lo+span*.12,Math.min(hi-span*.12,v+(random()-.5)*span*.25));});
  const template={schema_name:'arm-motion-request',schema_version:'1.0',design_model:model,motion_limits:limits,trajectory:{kind:'waypoints',start_q:start,segments:[{id:'placeholder',kind:'hold',duration_s:1}],sample_dt_s:.1,timing_policy:'strict'}};
  const settings={seed:(task.random_seed+Math.imul(attempt+1,104729))>>>0,trajectory_count:1,move_count:2,max_step_fraction:.025,min_speed_fraction:.15,max_speed_fraction:.3,min_hold_s:.15,max_hold_s:.35};
  const batch=generateRandomTrajectories({schema_name:'arm-random-motion-request',schema_version:'1.0',template,settings}),request=batch.trajectories[0].request,ordered=validateLimits(limits,active);
  const coarse=generate(request.trajectory,active,ordered),fine=generate({...request.trajectory,sample_dt_s:.05},active,ordered);
  if(fine.samples.length>500)continue;
  // Reject only on this declared baseline proxy and sampled task metric; retain attempt counts.
  const probe=fine.samples.filter((_,i)=>i%2===0);
  if(probe.some(s=>clearance(model,s.q,task)<task.minimum_clearance_m||metric(model,s.q,result,L)<task.minimum_sigma))continue;
  const convert=s=>({time_s:s.time_s,position_world_m:world(s.q),reference_q:s.q});
  suite.push({id:'random-'+(suite.length+1),seed:settings.seed,duration_s:batch.trajectories[0].duration_s,initial_q:start,reference_request:request,coarse:coarse.samples.map(convert),fine:fine.samples.map(convert)});
  progress({stage:'generating',message:'自动生成随机轨迹 '+suite.length+' / '+task.trajectory_count,completed:suite.length,total:task.trajectory_count});
 }
 if(suite.length!==task.trajectory_count)fail('task.random','在当前构型、限位和代理约束下只生成 '+suite.length+' / '+task.trajectory_count+' 条可用参考轨迹；未用重复或空轨迹补数，请检查模型或高级约束。');
 task.trajectory_suite=suite;task.random_characteristic_length_m=L;
 task.suite_metadata={mode:'random',count:suite.length,characteristic_length_m:L,seed:task.random_seed,generation_attempts:attempts,suite_sha256:hash(suite),reference_model_sha256:hash(model),scope:'同一基准模型的随机低速关节轨迹经 FK 转为固定世界系末端轨迹；所有候选执行相同轨迹与节拍。非真实任务覆盖或连续碰撞证明。'};
 return result;
}
