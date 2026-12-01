// Prototype evaluator: synthetic seven-axis task, existing three Skill kernels, no web/project mutation.
import {createInterface} from 'node:readline';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {writeFile,mkdir} from 'node:fs/promises';
import path from 'node:path';
import {createConfigurationDraft,buildConfigurationModel} from '../../shared/model/configuration.mjs';
import {analyze as workspace,normalizeInput,solveIK} from '../../arm-workspace-parametric/scripts/lib/workspace.mjs';
import {analyze as statics} from '../../arm-statics-parametric/scripts/lib/statics.mjs';
import {analyze as motion,hash} from '../../arm-kinematics-dynamics/scripts/lib/analyze.mjs';
import {forward,rpy,norm,sub,add,scale,dot} from '../../shared/kinematics/serial.mjs';

export const TASK={id:'synthetic-srs7-v1',base:{xyz_m:[0,0,0],rpy_rad:[0,0,0]},start:[.44,0,.24],end:[.55,0,.30],orientation:[0,0,0],payload_kg:1.2,cycle_s:7,move_s:3,hold_s:1,
 upper_range_mm:[180,420],fore_range_mm:[180,420],radius_m:.03,density_kg_m3:2000,proxy_radius_m:.02,clearance_m:.005,
 obstacle:{center_m:[.30,.24,.30],radius_m:.035},
 // Synthetic capacities are common comparison conditions, not a product/module specification.
 peak_Nm:[30,45,30,35,12,12,8],continuous_Nm:[15,25,15,20,8,8,5],velocity_rad_s:1.5,acceleration_rad_s2:4,
 objective_scales:[6,1,1],ik:{attempts:4,max_iterations:120,position_tolerance_m:.0005,orientation_tolerance_rad:.005,damping:.015}};
export const rng=seed=>{let v=seed>>>0;return()=>((v=(1664525*v+1013904223)>>>0)/4294967296);};
const clamp=x=>Math.min(1,Math.max(0,x));
export function pointSegment(p,a,b){const d=sub(b,a),l=dot(d,d),t=l?clamp(dot(sub(p,a),d)/l):0;return norm(sub(p,add(a,scale(d,t))));}
export function segmentDistance(a,b,c,d){
 const u=sub(b,a),v=sub(d,c),w=sub(a,c),A=dot(u,u),B=dot(u,v),C=dot(v,v),D=dot(u,w),E=dot(v,w),den=A*C-B*B;
 let out=Math.min(pointSegment(a,c,d),pointSegment(b,c,d),pointSegment(c,a,b),pointSegment(d,a,b));
 if(den>1e-18){const s=(B*E-C*D)/den,t=(A*E-B*D)/den;if(s>=0&&s<=1&&t>=0&&t<=1)out=Math.min(out,norm(sub(add(a,scale(u,s)),add(c,scale(v,t)))));}
 return out;
}
export function proxyClearance(model,q,task=TASK){
 const nodes=forward(model,q).nodes,segments=[];
 for(let i=1;i<nodes.length;i++)if(norm(sub(nodes[i],nodes[i-1]))>1e-8)segments.push([nodes[i-1],nodes[i]]);
 let clearance=Infinity;
 for(let i=0;i<segments.length;i++){
 const [a,b]=segments[i];clearance=Math.min(clearance,pointSegment(task.obstacle.center_m,a,b)-task.obstacle.radius_m-task.proxy_radius_m);
 for(let j=i+2;j<segments.length;j++)clearance=Math.min(clearance,segmentDistance(a,b,...segments[j])-2*task.proxy_radius_m);
 }
 return clearance;
}
export function modelFor(parameters,task=TASK){
 if(!Array.isArray(parameters)||parameters.length!==2||parameters.some((x,i)=>!Number.isFinite(x)||x<[task.upper_range_mm,task.fore_range_mm][i][0]||x>[task.upper_range_mm,task.fore_range_mm][i][1]))throw Error('Two lengths within declared bounds required');
 const draft=createConfigurationDraft({template_id:'srs7',id:'optimization-prototype',confirmed_at:'2026-12-01T00:00:00.000Z'});
 Object.assign(draft.parameters,{base_height_mm:240,upper_arm_mm:parameters[0],forearm_mm:parameters[1],wrist_mm:60,tool_mm:60});
 const model=buildConfigurationModel(draft,{estimateMass:true});model.base_in_world=structuredClone(task.base);
 for(const joint of model.joints)for(const c of joint.components){const ratio=task.density_kg_m3/2000;c.mass_kg*=ratio;c.inertia_kg_m2=c.inertia_kg_m2.map(row=>row.map(x=>x*ratio));if(ratio!==1)c.provenance.assumptions.push('验证密度扰动系数 '+ratio);}
 model.payload={mass_kg:task.payload_kg,com_in_tip_m:[0,0,0],provenance:{source:'验证专用合成任务',assumptions:['负载是验证设定，非当前用户工程载荷。']}};
 return model;
}
const request=(model,options)=>({schema_name:'arm-analysis-request',schema_version:'1.0',design_model:model,options});
function targetAt(t,task){let a=task.start,b=task.end,u;if(t<=task.move_s)u=t/task.move_s;else if(t<=task.move_s+task.hold_s)return [...task.end];else{a=task.end;b=task.start;u=(t-task.move_s-task.hold_s)/task.move_s;}const s=10*u**3-15*u**4+6*u**5;return a.map((v,i)=>v+(b[i]-v)*s);}
export function evaluate(parameters,{fine=false,evidence=false,task=TASK}={}){
 const model=modelFor(parameters,task),dt=fine?.05:.1,random=rng(42),names=model.joints.map(j=>j.name),failures=[];
 const options={mode:'pose_reachability',reachability:{points_m:[task.start,task.end],orientations_rpy_rad:[task.orientation],ik:task.ik,seed:42}};
 if(fine)options.reachability.ik={...task.ik,attempts:8,max_iterations:200,position_tolerance_m:.00005,orientation_tolerance_rad:.0005};
 const n=normalizeInput(request(model,options));
 // Planar bent-elbow seed for this synthetic SRS task; the shared IK still verifies every pose.
 const [a,b]=parameters.map(x=>x/1000),reach=task.start[0]-.12,cos=(reach*reach-a*a-b*b)/(2*a*b);
 let previous=null;if(task.start[1]===0&&task.start[2]===.24&&Math.abs(cos)<=1){const elbow=Math.acos(cos),shoulder=-Math.atan2(b*Math.sin(elbow),a+b*Math.cos(elbow));previous=Object.fromEntries(names.map((name,i)=>[name,[0,shoulder,0,elbow,0,-shoulder-elbow,0][i]]));}
 let maxJump=0,maxError=0,minClearance=Infinity;
 const samples=[],targets=[];
 for(let k=0;k<=Math.round(task.cycle_s/dt);k++){
  const t=Number((k*dt).toFixed(8)),target=targetAt(t,task),sol=solveIK(n,target,rpy(task.orientation),random,previous);
  if(!sol.success){failures.push('task_pose_unresolved');break;}
  const q=names.map(name=>sol.q[name]);
  if(previous)maxJump=Math.max(maxJump,...q.map((x,i)=>Math.abs(x-previous[names[i]])));
  previous=sol.q;maxError=Math.max(maxError,sol.position_error_m);minClearance=Math.min(minClearance,proxyClearance(model,q,task));
  samples.push({time_s:t,q});targets.push(target);
 }
 if(maxJump>.25)failures.push('ik_branch_jump');
 if(minClearance<task.clearance_m)failures.push('sampled_proxy_clearance');
 const mass=model.joints.reduce((sum,j)=>sum+j.components.reduce((v,c)=>v+c.mass_kg,0),0);
 const base={parameters_mm:parameters,model_sha256:hash(model),mass_kg:mass,sample_count:samples.length,dt_s:dt,max_ik_step_rad:maxJump,max_position_error_m:maxError,minimum_proxy_clearance_m:Number.isFinite(minClearance)?minClearance:null,failures};
 if(failures.length)return {...base,screen_feasible:false,objectives:null,violation:1+failures.length+(task.cycle_s/dt+1-samples.length)/(task.cycle_s/dt+1)};
 const roi=[];for(const x of [.44,.50,.55])for(const y of [-.05,0,.05])roi.push([x,y,.28]);
 const w=workspace(request(model,{mode:'pose_reachability',reachability:{points_m:roi,orientations_rpy_rad:[[0,0,0],[0,0,.3]],ik:{...task.ik,attempts:12,max_iterations:300,damping:.06,...(task.roi_ik??{})},seed:task.roi_seed??42}}));
 const poses=samples.filter((_,i)=>i%(fine?4:2)===0).map((s,i)=>({name:'task_'+i,q:Object.fromEntries(names.map((name,j)=>[name,s.q[j]]))}));
 const s=statics(request(model,{poses,design_factor:1.2}));
 const mrequest={schema_name:'arm-motion-request',schema_version:'1.0',design_model:model,
 trajectory:{kind:'samples',joint_ids:model.joints.map(j=>j.id),samples,derivatives:'estimate'},
 motion_limits:Object.fromEntries(model.joints.map(j=>[j.id,{velocity_max:task.velocity_rad_s,acceleration_max:task.acceleration_rad_s2}])),
 singularity:{task:'pose',characteristic_length_m:.6},dynamics:{enabled:true,payload_inertia_kg_m2:[[.0012,0,0],[0,.0012,0],[0,0,.0012]]}};
 const m=motion(mrequest),dyn=m.summary.dynamic_joints;
 const staticU=Math.max(...s.summary.map((j,i)=>j.required_output/task.continuous_Nm[i]));
 const peakU=Math.max(...dyn.map((j,i)=>j.effort_peak_abs*1.2/task.peak_Nm[i]));
 const rmsU=Math.max(...dyn.map((j,i)=>j.effort_rms*1.2/task.continuous_Nm[i]));
 const utilization=Math.max(staticU,peakU,rmsU);
 if(m.summary.constraint_status==='violated')failures.push('sampled_motion_limits');
 if(utilization>1)failures.push('synthetic_drive_capacity');
 const coverage=w.summary.sampled_orientation_success_rate;
 const sigma=m.summary.minimum_sigma;
 // Dimensionless space penalty: same ROI/orientations and fixed 0.35 singular scale for all candidates.
 const spacePenalty=.5*(1-coverage)+.5*(1-Math.min(1,sigma/.35));
 const result={...base,failures,screen_feasible:!failures.length,violation:failures.length?failures.length+Math.max(0,utilization-1):0,
 objectives:[mass,utilization,spacePenalty],roi_orientation_coverage:coverage,minimum_scaled_sigma:sigma,static_utilization:staticU,peak_utilization:peakU,rms_utilization:rmsU,cycle_s:m.summary.duration_s,
 joint_statics:s.summary.map(j=>({joint:j.joint,unit:j.unit,required_output:j.required_output})),joint_dynamics:dyn.map(j=>({joint:j.joint_id,unit:j.effort_unit,peak:j.effort_peak_abs,rms:j.effort_rms})),
 scope:{collision:'sampled skeleton capsules + one synthetic sphere; not exported CAD geometry',derivatives:'existing three-point estimate, requires refinement',static:'sampled task poses only; not global holding worst case',motion_constraints:m.summary.constraint_status,global_optimum_proven:false}};
 if(evidence)result.evidence={model,workspace:w,statics:s,motion:m,targets};
 return result;
}
if(process.argv[1]&&import.meta.url===pathToFileURL(process.argv[1]).href){
 const lines=createInterface({input:process.stdin});
 for await(const line of lines){try{const input=JSON.parse(line),result=evaluate(input.parameters,input);if(input.evidence_dir&&result.evidence){await mkdir(input.evidence_dir,{recursive:true});for(const [key,value]of Object.entries(result.evidence))await writeFile(path.join(input.evidence_dir,key+'.json'),JSON.stringify(value,null,2));delete result.evidence;}process.stdout.write(JSON.stringify({ok:true,result})+'\n');}catch(e){process.stdout.write(JSON.stringify({ok:false,error:e.stack})+'\n');}}
}
