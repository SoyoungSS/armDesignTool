import {checkGeneratorPoses} from './geometry-guard.mjs';
// Fixed task-region voxel centres and orientation bank shared by every candidate.
import {candidateModel} from './request.mjs';
import {analyze as workspace} from '../../../arm-workspace-parametric/scripts/lib/workspace.mjs';
import {forward,rpy,mm,mv,transpose,sub,add} from '../../../shared/kinematics/serial.mjs';
import {clearance,metric} from './geometry.mjs';
import {hash} from '../../../arm-kinematics-dynamics/scripts/lib/analyze.mjs';
const prepared=new WeakMap(),cache=new WeakMap();
const rng=seed=>{let x=seed>>>0;return()=>((x=(Math.imul(x,1664525)+1013904223)>>>0)/4294967296);};
function angles(R){const pitch=Math.asin(Math.max(-1,Math.min(1,-R[2][0])));return Math.abs(Math.cos(pitch))>1e-8?[Math.atan2(R[2][1],R[2][2]),pitch,Math.atan2(R[1][0],R[0][0])]:[0,pitch,Math.atan2(-R[0][1],R[1][1])];}
function rotation(random){const u=random(),a=2*Math.PI*random(),b=2*Math.PI*random(),x=Math.sqrt(1-u)*Math.sin(a),y=Math.sqrt(1-u)*Math.cos(a),z=Math.sqrt(u)*Math.sin(b),w=Math.sqrt(u)*Math.cos(b);return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]];}
export function prepareDexteritySuite(input){
 if(input.task.dexterity_suite)return input;
 if(prepared.has(input))return prepared.get(input);
 const settings=input.task.dexterity,steps=settings.grid_steps;
 const reference=candidateModel(input,input.dimension_keys.map(k=>Number(input.draft.parameters[k]))).model;
 const active=reference.joints.filter(j=>j.type!=='fixed'),q=input.task.initial_q??input.task.trajectory_suite?.[0]?.initial_q??active.map(j=>(j.limits[0]+j.limits[1])/2),Rbase=rpy(input.task.base_in_world.rpy_rad),B=transpose(Rbase);
 const source=input.task.region_points_world_m.length?input.task.region_points_world_m:input.task.trajectory_suite?input.task.trajectory_suite.flatMap(t=>t.coarse.map(s=>s.position_world_m)):input.task.waypoints_world_m;
 if(!source.length)throw Error('Prepare the shared trajectory suite before dexterity evaluation');
 const lower=[0,1,2].map(i=>Math.min(...source.map(p=>p[i]))),upper=[0,1,2].map(i=>Math.max(...source.map(p=>p[i])));
 for(let i=0;i<3;i++)if(upper[i]-lower[i]<.02){const c=(upper[i]+lower[i])/2;lower[i]=c-.01;upper[i]=c+.01;}
 const cell=upper.map((v,i)=>(v-lower[i])/steps),points=[];
 for(let i=0;i<steps;i++)for(let j=0;j<steps;j++)for(let k=0;k<steps;k++)points.push([i,j,k].map((n,axis)=>lower[axis]+(n+.5)*cell[axis]));
 const referenceRotation=input.task.orientation_world_rpy_rad?mm(B,rpy(input.task.orientation_world_rpy_rad)):forward(reference,q).rotation,random=rng((input.task.random_seed^0xd3e71a)>>>0),rotary=active.filter(j=>j.type==='revolute');
 const domain=rotary.length===0?'fixed_tool':input.draft.template_id==='scara4'?'scara_yaw':rotary.length>=6?'sampled_SO3':'reference_joint_orientations';
 const rotations=[referenceRotation];
 if(domain==='scara_yaw')for(let i=1;i<settings.orientations;i++)rotations.push(mm(rpy([0,0,2*Math.PI*i/settings.orientations]),referenceRotation));
 else if(domain==='sampled_SO3')for(let i=1;i<settings.orientations;i++)rotations.push(rotation(random));
 else if(domain==='reference_joint_orientations')for(let i=1;i<settings.orientations;i++)rotations.push(forward(reference,active.map(j=>j.type==='revolute'?j.limits[0]+random()*(j.limits[1]-j.limits[0]):(j.limits[0]+j.limits[1])/2)).rotation);
 const unique=[];for(const R of rotations)if(!unique.some(U=>R.every((row,i)=>row.every((x,j)=>Math.abs(x-U[i][j])<1e-8))))unique.push(R);
 const suite={version:'task-region-voxel-orientations-v1',points_world_m:points,orientations_world_rpy_rad:unique.map(R=>angles(mm(Rbase,R))),orientation_domain:domain,reference_model_sha256:hash(reference),bounds_world_m:{min:lower,max:upper},cell_size_m:cell,cell_volume_m3:cell.reduce((a,b)=>a*b,1),seed:input.task.random_seed,scope:'同一固定任务区域的体素中心、多朝向 IK；不是整机全工作空间或连续姿态证明。'};
 suite.suite_sha256=hash(suite);
 const result={...input,task:{...input.task,dexterity_suite:suite}};prepared.set(input,result);return result;
}
export function evaluateDexterity(input,values,{fine=false,independent=false,evidence=false}={}){
 const ready=prepareDexteritySuite(input),suite=ready.task.dexterity_suite;
 let records=cache.get(suite);if(!records){records=new Map();cache.set(suite,records);}
 const key=JSON.stringify([values,fine,independent,ready._working_limits??null]);if(records.has(key))return records.get(key);
 const model=candidateModel(ready,values).model,B=transpose(rpy(model.base_in_world.rpy_rad));
 const request={schema_name:'arm-analysis-request',schema_version:'1.0',design_model:model,options:{mode:'pose_reachability',reachability:{points_m:suite.points_world_m.map(p=>mv(B,sub(p,model.base_in_world.xyz_m))),orientations_rpy_rad:suite.orientations_world_rpy_rad.map(a=>angles(mm(B,rpy(a)))),orientation_frame:'base',seed:(suite.seed+(independent?7919:0))>>>0,ik:{attempts:fine?6:3,max_iterations:fine?200:120,position_tolerance_m:.001,orientation_tolerance_rad:.03,damping:.05}}}};
 const analysis=workspace(request),count=analysis.points.length,orientations=suite.orientations_world_rpy_rad.length;
 const active=model.joints.filter(j=>j.type!=='fixed'),L=input.task.random_characteristic_length_m??Math.max(.1,...input.dimension_keys.map(k=>input.ranges[k][1]/1000));
 const metricInput=orientations>1?{...input,task:{...input.task,orientation_world_rpy_rad:[0,0,0]}}:input;
 const poseQueries=analysis.points.flatMap(point=>point.solutions.map(solution=>({q:active.map(j=>solution.q[j.name]),stage:'dexterity_ik'})));
 const geometry=checkGeneratorPoses(model,poseQueries,input.task.minimum_clearance_m,{stopFirst:false,obstacles:input.task.obstacles});let geometryIndex=0;
 let rawSuccesses=0,successes=0,fully=0,positionSolved=0,collisionRejected=0,singularRejected=0;
 const eligibility=analysis.points.map(point=>{
  rawSuccesses+=point.orientation_successes;
  const poses=point.solutions.map(solution=>{
   const q=active.map(j=>solution.q[j.name]),gap=clearance(model,q,input.task),sigma=metric(model,q,metricInput,L);
   const collision=!geometry.eligible[geometryIndex++]||gap<input.task.minimum_clearance_m,singular=sigma<input.task.minimum_sigma;
   if(collision)collisionRejected++;if(singular)singularRejected++;
   return {orientation_index:solution.orientation_index,eligible:!collision&&!singular,minimum_proxy_clearance_m:gap,minimum_sigma:sigma};
  });
  const solved=poses.filter(p=>p.eligible).length;successes+=solved;if(solved===orientations)fully++;if(solved)positionSolved++;
  return {point_id:point.id,eligible_orientation_count:solved,poses};
 });
 const summary={pose_success_rate:successes/(count*orientations),ik_pose_success_rate:rawSuccesses/(count*orientations),position_success_rate:positionSolved/count,ik_position_success_rate:analysis.summary.spatial_reachable_point_count/count,fully_sampled_dexterous_fraction:orientations>1?fully/count:null,sampled_dexterous_volume_m3:orientations>1?fully*suite.cell_volume_m3:null,point_count:count,orientation_count:orientations,pose_query_count:count*orientations,pose_success_count:successes,collision_rejected_pose_count:collisionRejected,singularity_rejected_pose_count:singularRejected,orientation_domain:suite.orientation_domain,full_orientation_dexterity_evaluated:orientations>1&&suite.orientation_domain==='sampled_SO3',suite_sha256:suite.suite_sha256,scope:suite.scope};
 const result={summary,analysis,eligibility,geometry};records.set(key,result);return result;
}
