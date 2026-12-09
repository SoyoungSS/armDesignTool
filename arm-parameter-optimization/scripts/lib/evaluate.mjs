import {selectOperatingLimits,guardCandidate,checkGeneratorPoses,certifyGeneratorModel} from './geometry-guard.mjs';
import {evaluateDexterity,prepareDexteritySuite} from './dexterity.mjs';
import {candidateModel} from './request.mjs';
import {analyze as workspace,normalizeInput,solveIK} from '../../../arm-workspace-parametric/scripts/lib/workspace.mjs';
import {analyze as statics} from '../../../arm-statics-parametric/scripts/lib/statics.mjs';
import {analyze as motion,hash} from '../../../arm-kinematics-dynamics/scripts/lib/analyze.mjs';
import {forward,jacobian,rpy,transpose,mv,mm,sub,norm,add,scale,dot} from '../../../shared/kinematics/serial.mjs';
import {singularValues} from '../../../shared/kinematics/singularity.mjs';
export const rng=seed=>{let v=seed>>>0;return()=>((v=(1664525*v+1013904223)>>>0)/4294967296);};
export {pointSegment,segmentDistance} from './geometry.mjs';
import {clearance,metric} from './geometry.mjs';
const request=(model,options)=>({schema_name:'arm-analysis-request',schema_version:'1.0',design_model:model,options});
export function evaluateSingle(input,values,{fine=false,independent=false,heavy=false,evidence=false}={}){
 const {model,draft}=candidateModel(input,values,{heavy}),task=input.task,active=model.joints.filter(j=>j.type!=='fixed'),B=rpy(task.base_in_world.rpy_rad),BT=transpose(B),toBase=p=>mv(BT,sub(p,task.base_in_world.xyz_m));
 const targetRotation=task.orientation_world_rpy_rad?mm(BT,rpy(task.orientation_world_rpy_rad)):null;
 const points=task.waypoints_world_m.map(toBase),failures=[],seed=(input.settings.seed+(independent?7919:0))>>>0,random=rng(seed);
 const tolerance=task.cartesian_samples?(fine?.000002:.00001):(fine?.0001:.0005),n=normalizeInput(request(model,{mode:'pose_reachability',reachability:{points_m:[points[0]],ik:{attempts:fine?12:8,max_iterations:fine?250:160,damping:.05,position_tolerance_m:tolerance,orientation_tolerance_rad:fine?.002:.01},seed}}));
 let previous=task.initial_q?Object.fromEntries(active.map((j,i)=>[j.name,Math.max(j.limits[0],Math.min(j.limits[1],task.initial_q[i]+(independent?(random()-.5)*.02*(j.limits[1]-j.limits[0]):0)))])):null,maxJump=0,maxError=0,minClear=1e6,minSigma=Infinity;
 const samples=[],targetSamples=[],dt=fine?.05:.1;let time=0;
 const push=(position,t)=>{const sol=solveIK(n,position,targetRotation,random,previous);if(!sol.success)return false;const q=active.map(j=>sol.q[j.name]);if(previous&&samples.length)maxJump=Math.max(maxJump,...q.map((v,i)=>Math.abs(v-previous[active[i].name])));previous=sol.q;maxError=Math.max(maxError,sol.position_error_m);minClear=Math.min(minClear,clearance(model,q,task));samples.push({time_s:Number(t.toFixed(8)),q});targetSamples.push(position);return true;};
 let solved=true;
 if(task.cartesian_samples){for(const sample of task.cartesian_samples[fine?'fine':'coarse'])if(!push(toBase(sample.position_world_m),sample.time_s)){solved=false;break;}}
 else {solved=push(points[0],0);
 for(let leg=1;leg<points.length&&solved;leg++){
  const steps=Math.ceil(task.move_s/dt);for(let k=1;k<=steps;k++){const u=k/steps,s=10*u**3-15*u**4+6*u**5,p=points[leg-1].map((v,i)=>v+(points[leg][i]-v)*s);if(!push(p,time+task.move_s*u)){solved=false;break;}}
  if(!solved)break;time+=task.move_s;
  if(task.hold_s){const steps=Math.ceil(task.hold_s/dt);for(let k=1;k<=steps;k++)if(!push(points[leg],time+task.hold_s*k/steps)){solved=false;break;}time+=task.hold_s;}
 }
 }
 if(!solved)failures.push('task_ik_unresolved');if(maxJump>.35)failures.push('ik_branch_jump');if(minClear<task.minimum_clearance_m)failures.push('proxy_collision');
 const mass=model.joints.reduce((v,j)=>v+j.components.reduce((s,c)=>s+c.mass_kg,0),0),parameters=Object.fromEntries(input.dimension_keys.map((k,i)=>[k,values[i]]));
 const base={id:hash(values).slice(0,16),parameters,values,model_sha256:hash(model),mass_kg:mass,failures,screen_feasible:false,verified:false,objectives:null,violation:failures.length||1,scope:'固定基座刚体概念模型；离散检查不证明连续轨迹安全或全局最优。',max_position_error_m:maxError,max_ik_step_rad:maxJump,minimum_proxy_clearance_m:minClear===1e6?null:minClear,sample_count:samples.length};
 if(failures.length)return base;
 const roi=task.region_points_world_m.length?task.region_points_world_m.map(toBase):points;
 // The required path uses the same pose IK directly above. Region positions use the existing workspace Skill.
 const w=workspace(request(model,{mode:'pose_reachability',reachability:{points_m:roi,ik:{attempts:12,max_iterations:250,damping:.06,position_tolerance_m:.0005,orientation_tolerance_rad:.01},seed}}));
 let regionSolved=0;
 for(const point of roi){const nearest=samples.reduce((best,s,i)=>norm(sub(targetSamples[i],point))<norm(sub(targetSamples[best],point))?i:best,0);const init=Object.fromEntries(active.map((j,i)=>[j.name,samples[nearest].q[i]]));const sol=solveIK(n,point,targetRotation,random,init);if(sol.success)regionSolved++;}
 const coverage=regionSolved/roi.length;if(coverage+1e-12<task.minimum_coverage)failures.push('required_region_unresolved');
 const L=task.random_characteristic_length_m??Math.max(.1,Math.hypot(...sub(points.at(-1),points[0])),...input.dimension_keys.map(k=>input.ranges[k][1]/1000));
 for(const sample of samples)minSigma=Math.min(minSigma,metric(model,sample.q,input,L));
 if(minSigma<task.minimum_sigma)failures.push('minimum_sigma');
 const poses=samples.filter((_,i)=>i%2===0).map((s,i)=>({name:'task_'+i,q:Object.fromEntries(active.map((j,k)=>[j.name,s.q[k]]))}));
 const s=statics(request(model,{poses,design_factor:1.2})),radius=task.payload_radius_m,moment=.4*model.payload.mass_kg*radius**2;
 const mrequest={schema_name:'arm-motion-request',schema_version:'1.0',design_model:model,trajectory:{kind:'samples',joint_ids:active.map(j=>j.id),samples,derivatives:'estimate'},motion_limits:Object.fromEntries(active.map(j=>[j.id,{velocity_max:j.type==='revolute'?task.velocity_R:task.velocity_P,acceleration_max:j.type==='revolute'?task.acceleration_R:task.acceleration_P}])),singularity:{task:targetRotation&&active.length>=6?'pose':'position',characteristic_length_m:L},dynamics:{enabled:true,payload_inertia_kg_m2:[[moment,0,0],[0,moment,0],[0,0,moment]]}};
 const m=motion(mrequest),d=m.summary.dynamic_joints;
 const denominator=(j,kind)=>input.capacities?input.capacities[j.id][kind]:j.type==='revolute'?input.settings.reference_effort_R:input.settings.reference_effort_P;
 const staticDemand=Math.max(...s.summary.map((row,i)=>row.required_output/denominator(active[i],'continuous'))),peakDemand=Math.max(...d.map((row,i)=>row.effort_peak_abs*1.2/denominator(active[i],'peak'))),rmsDemand=Math.max(...d.map((row,i)=>row.effort_rms*1.2/denominator(active[i],'continuous'))),demand=Math.max(staticDemand,peakDemand,rmsDemand);
 if(m.summary.constraint_status==='violated')failures.push('motion_limits');if(input.capacities&&demand>1)failures.push('drive_capacity');
 const spacePenalty=.5*(1-coverage)+.5*(1-Math.min(1,minSigma/.3));
 const result={...base,failures,screen_feasible:!failures.length,violation:failures.length+Math.max(0,input.capacities?demand-1:0),objectives:[mass,demand,spacePenalty],demand_kind:input.capacities?'capacity_utilization':'relative_requirement',coverage,minimum_sigma:minSigma,static_demand:staticDemand,peak_demand:peakDemand,rms_demand:rmsDemand,duration_s:m.summary.duration_s,_geometry_samples:samples.map(s=>({q:s.q,stage:'task_trajectory'})),
 joint_statics:s.summary.map(row=>({joint:row.joint,unit:row.unit,required:row.required_output})),joint_dynamics:d.map(row=>({joint:row.joint_id,unit:row.effort_unit,peak:row.effort_peak_abs,rms:row.effort_rms})),settings:{characteristic_length_m:L,dt_s:dt,ik_seed:seed},warnings:['未提供真实模组能力时只输出需求；参考尺度不代表额定能力。','数值导数与峰值依赖时间采样；不证明点间约束。','碰撞仅检查声明的骨架胶囊和球障碍；共享端点相邻段未互检，不包含真实壳体。']};
 if(evidence)result.evidence={model,draft,workspace:w,statics:s,motion:m,targets_base_m:targetSamples};return result;
}

// A candidate can only pass when every trajectory in the fixed suite passes.
export function evaluateTrajectories(input,values,options={}){
 if(input.task.mode!=='random')return evaluateSingle(input,values,options);
 const suite=input.task.trajectory_suite;if(!suite?.length)throw Error('Random suite must be prepared once before evaluating candidates');
 const records=[];let failures=[];
 for(const trial of suite){
  const points=[trial.coarse[0].position_world_m,trial.coarse.at(-1).position_world_m];
  const one={...input,task:{...input.task,waypoints_world_m:points,initial_q:trial.initial_q,cartesian_samples:{coarse:trial.coarse,fine:trial.fine}}};
  const row=evaluateSingle(one,values,options);records.push({trajectory_id:trial.id,...row});
  if(!row.screen_feasible){failures=[...new Set([...failures,...row.failures])];break;}
 }
 const first=records[0],{evidence:unused,...base}=first,checked=records.length;
 const detail=records.map(({evidence,_geometry_samples,...row})=>row),progress={trajectory_count:suite.length,evaluated_trajectory_count:checked,passed_trajectory_count:records.filter(r=>r.screen_feasible).length,skipped_trajectory_count:suite.length-checked};
 if(failures.length)return {...base,...progress,failures,screen_feasible:false,verified:false,objectives:null,violation:failures.length+(suite.length-checked)/suite.length,trajectory_results:detail,...(options.evidence?{evidence:{model:records[0].evidence?.model??candidateModel(input,values,{heavy:options.heavy}).model,trajectory_suite:input.task.suite_metadata,trajectory_records:records.map(r=>({trajectory_id:r.trajectory_id,summary:{screen_feasible:r.screen_feasible,failures:r.failures},analysis:r.evidence??null}))}}:{})};
 const duration=records.reduce((sum,r)=>sum+r.duration_s,0),joints=first.joint_dynamics.map((j,i)=>({...j,peak:Math.max(...records.map(r=>r.joint_dynamics[i].peak)),rms:Math.sqrt(records.reduce((sum,r)=>sum+r.duration_s*r.joint_dynamics[i].rms**2,0)/duration)}));
 const statics=first.joint_statics.map((j,i)=>({...j,required:Math.max(...records.map(r=>r.joint_statics[i].required))}));
 const active=input.model.joints.filter(j=>j.type!=='fixed'),den=(i,kind)=>input.capacities?input.capacities[active[i].id][kind]:active[i].type==='revolute'?input.settings.reference_effort_R:input.settings.reference_effort_P;
 const staticDemand=Math.max(...statics.map((j,i)=>j.required/den(i,'continuous'))),peakDemand=Math.max(...joints.map((j,i)=>j.peak*1.2/den(i,'peak'))),rmsDemand=Math.max(...joints.map((j,i)=>j.rms*1.2/den(i,'continuous'))),coverage=Math.min(...records.map(r=>r.coverage)),sigma=Math.min(...records.map(r=>r.minimum_sigma));
 const result={...base,...progress,_geometry_samples:records.flatMap(r=>(r._geometry_samples??[]).map(p=>({...p,trajectory_id:r.trajectory_id}))),trajectory_results:detail,screen_feasible:true,failures:[],violation:0,objectives:[first.mass_kg,Math.max(staticDemand,peakDemand,rmsDemand),.5*(1-coverage)+.5*(1-Math.min(1,sigma/.3))],coverage,minimum_sigma:sigma,static_demand:staticDemand,peak_demand:peakDemand,rms_demand:rmsDemand,duration_s:duration,sample_count:records.reduce((s,r)=>s+r.sample_count,0),joint_statics:statics,joint_dynamics:joints,max_position_error_m:Math.max(...records.map(r=>r.max_position_error_m)),max_ik_step_rad:Math.max(...records.map(r=>r.max_ik_step_rad)),minimum_proxy_clearance_m:Math.min(...records.map(r=>r.minimum_proxy_clearance_m??1e6))};
 if(options.evidence)result.evidence={model:records[0].evidence.model,draft:records[0].evidence.draft,trajectory_suite:input.task.suite_metadata,trajectory_records:records.map(r=>({trajectory_id:r.trajectory_id,workspace:r.evidence.workspace,statics:r.evidence.statics,motion:r.evidence.motion,targets_base_m:r.evidence.targets_base_m}))};
 return result;
}

export function evaluate(input,values,options={}){
 const ready=prepareDexteritySuite(input);let selection;
 try{selection=selectOperatingLimits(ready,values);}catch(error){
  if(error.code!=='INVALID_INPUT')throw error;
  return {id:hash(values).slice(0,16),values,parameters:Object.fromEntries(ready.dimension_keys.map((k,i)=>[k,values[i]])),mass_kg:null,trajectory_count:ready.task.trajectory_suite?.length??1,evaluated_trajectory_count:0,passed_trajectory_count:0,skipped_trajectory_count:ready.task.trajectory_suite?.length??1,screen_feasible:false,verified:false,objectives:null,violation:1,failures:['invalid_candidate_model'],safety:{status:'failed',error:error.message}};
 }
 const one=selection.input;
 const model=candidateModel(one,values,{heavy:options.heavy}).model;
 const guard=options.fine||options.independent||options.heavy?guardCandidate(one,values,options):selection.guard;
 const {pose_bank,static_range,...guardSummary}=guard;
 const safety={...guardSummary,limit_mode:ready.safety.limit_mode,range_fraction:selection.range_fraction,
  limit_attempts:selection.attempts,static_critical_poses:static_range.summary.map(s=>({joint:s.joint,required_output:s.required_output,critical_pose:s.critical_pose})),
  finite_sampling_only:true,minimum_range_fraction:ready.safety.minimum_range_fraction};
 const shared={id:hash({values,limits:selection.limits}).slice(0,16),working_limits:selection.limits,
  mechanical_limits:Object.fromEntries(model.joints.filter(j=>j.type!=='fixed').map(j=>[j.id,j.mechanical_limits])),safety};
 const failed=(reasons,row={})=>({...row,...shared,trajectory_count:row.trajectory_count??ready.task.trajectory_suite?.length??1,evaluated_trajectory_count:row.evaluated_trajectory_count??(row.failures?1:0),passed_trajectory_count:row.passed_trajectory_count??0,skipped_trajectory_count:row.skipped_trajectory_count??(row.failures?0:ready.task.trajectory_suite?.length??1),parameters:Object.fromEntries(ready.dimension_keys.map((k,i)=>[k,values[i]])),values,
  safety:row.safety??shared.safety,mass_kg:model.joints.reduce((v,j)=>v+j.components.reduce((s,c)=>s+c.mass_kg,0),0),failures:reasons,screen_feasible:false,verified:false,objectives:null,violation:reasons.length,
  ...(options.evidence?{evidence:{...row.evidence,model,geometry_guard:safety,static_range}}:{})});
 if(guard.status!=='passed')return failed([guard.constraint??'operating_geometry']);
 const row=evaluateTrajectories(one,values,options);
 if(!row.screen_feasible)return failed(row.failures,row);
 const queries=row._geometry_samples??[];
 const path=checkGeneratorPoses(model,queries,ready.task.minimum_clearance_m,{obstacles:ready.task.obstacles});
 delete row._geometry_samples;
 if(path.status!=='passed'){
  const id=queries[path.worst_case?.pose_index??0]?.trajectory_id;
  const index=row.trajectory_results?.findIndex(trial=>trial.trajectory_id===id)??0;
  if(row.trajectory_results)row.trajectory_results=row.trajectory_results.map((trial,i)=>i<index?{...trial,geometry_status:'passed'}:{...trial,screen_feasible:false,geometry_status:i===index?'failed':'not_checked',failures:[i===index?'trajectory_geometry':'geometry_unchecked']});
  return failed(['trajectory_geometry'],{...row,passed_trajectory_count:Math.max(0,index),geometry_checked_trajectory_count:Math.max(1,index+1),geometry_unchecked_trajectory_count:(ready.task.trajectory_suite?.length??1)-Math.max(1,index+1),safety:{...safety,path}});
 }
 const dex=evaluateDexterity(one,values,options);
 const pathSafety={status:path.status,tested_poses:path.tested_poses,requested_poses:path.requested_poses,minimum_clearance_lower_bound_m:path.minimum_clearance_lower_bound_m,closest_pair:path.closest_pair};
 const result={...row,...shared,safety:{...safety,path:pathSafety},dexterity:dex.summary,objectives:[...row.objectives,1-dex.summary.pose_success_rate],
  geometry_validation:{status:'passed',fine:!!options.fine,geometry_sha256:guard.geometry_sha256,range_pose_count:guard.tested_poses,path_pose_count:path.tested_poses,
   scope:'生成器共享零件包络、装配配合与接触面内核；工作范围/临界姿态及离散轨迹通过，不代表整个关节空间或连续碰撞证明。'}};
 const active=model.joints.filter(j=>j.type!=='fixed'),den=(j,kind)=>ready.capacities?ready.capacities[j.id][kind]:j.type==='revolute'?ready.settings.reference_effort_R:ready.settings.reference_effort_P;
 result.static_demand=Math.max(row.static_demand,...static_range.summary.map((s,i)=>s.required_output/den(active[i],'continuous')));
 result.joint_statics=row.joint_statics.map((j,i)=>({...j,required:Math.max(j.required,static_range.summary[i].required_output),critical_pose:static_range.summary[i].critical_pose}));
 result.objectives[1]=Math.max(result.static_demand,row.peak_demand,row.rms_demand);
 if(ready.capacities&&result.objectives[1]>1)return failed(['drive_capacity'],result);
 if(selection.range_fraction<1){
  const full=evaluateDexterity({...ready,_working_limits:null},values,options).summary;
  result.safety={...result.safety,original_dexterity_rate:full.pose_success_rate,working_dexterity_rate:dex.summary.pose_success_rate,
   dexterity_loss:full.pose_success_rate-dex.summary.pose_success_rate};
  if(dex.summary.pose_success_rate+1e-12<full.pose_success_rate*ready.safety.minimum_dexterity_retention)return failed(['dexterity_retention'],result);
 }
 if(options.fine){
  const review=certifyGeneratorModel(model);
  result.geometry_validation.generator_review={status:review.status,pose_count:review.coverage.pose_count,findings:review.findings,worst_case:review.worst_case};
  if(review.status!=='passed')return failed(['generator_geometry_review'],{...result,safety:{...result.safety,generator_review:review}});
  if(options.evidence)result.evidence={...result.evidence,generator_collision_review:review};
 }
 if(options.evidence)result.evidence={...row.evidence,...result.evidence,geometry_guard:result.safety,static_range,trajectory_geometry:path,dexterity_analysis:dex.analysis,dexterity_eligibility:dex.eligibility,dexterity_geometry:dex.geometry,dexterity_suite:ready.task.dexterity_suite};
 return result;
}
