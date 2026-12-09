// Generator geometry is authoritative: no separate thin optimization-only collision shell.
import {spawnSync} from 'node:child_process';
import {existsSync} from 'node:fs';
import {fileURLToPath} from 'node:url';
import {candidateModel} from './request.mjs';
import {simulationInput} from '../../../shared/model/simulation-input.mjs';
import {analyze as statics} from '../../../arm-statics-parametric/scripts/lib/statics.mjs';
import {hash} from '../../../arm-kinematics-dynamics/scripts/lib/analyze.mjs';
const script=fileURLToPath(new URL('../geometry_guard.py',import.meta.url));
const local=fileURLToPath(new URL('../../../.runtime/scene-python/bin/python',import.meta.url));
const certificates=new Map(),geometries=new Map(),choices=new Map(),counterexamples=new Map();
function bridge(body){
 const python=process.env.ARM_OPTIMIZATION_PYTHON||process.env.ARM_SCENE_PYTHON||process.env.ARM_SIM_PYTHON||(existsSync(local)?local:'python3');
 const processResult=spawnSync(python,[script],{input:JSON.stringify(body),encoding:'utf8',env:{...process.env,PYTHONDONTWRITEBYTECODE:'1'},timeout:120000,maxBuffer:32*1024*1024});
 let out;try{out=JSON.parse(processResult.stdout);}catch{throw Error('优化几何检查环境不可用：'+(processResult.error?.message||processResult.stderr||'无有效输出').slice(-1500));}
 if(processResult.status!==0||out.error)throw Object.assign(Error('优化几何检查失败：'+(out.error||processResult.stderr).slice(-1500)),{code:out.code});return out;
}
export function generatorGeometry(model){
 const key=hash({joints:model.joints,tip:model.tip,base:model.base_in_world,dimensions:model.simulation_dimensions});
 if(!geometries.has(key)){
  const limits=Object.fromEntries(model.joints.filter(j=>j.type!=='fixed').map(j=>[j.id,{effort:1,velocity:1}]));
  // These adapter-required fields are not used to assert or change any actuator capacity.
  const input=simulationInput({design_model:model,robot_name:'optimization_geometry',targets:['urdf'],limits});
  geometries.set(key,bridge({input,prepare_only:true}).geometry);
 }
 return {key:hash(geometries.get(key)),bundle:geometries.get(key)};
}
export function checkGeneratorPoses(model,poses,clearance,{stopFirst=true,obstacles=[]}={}){
 const {key,bundle}=generatorGeometry(model);
 if(!poses.length)return {status:'passed',requested_poses:0,tested_poses:0,eligible:[],findings:[],geometry_sha256:key};
 return {...bridge({geometry:bundle,poses,clearance_m:clearance,stop_first:stopFirst,obstacles}),geometry_sha256:key,scope:bundle.scope};
}
const random=seed=>{let x=seed>>>0;return()=>((x=Math.imul(x,1664525)+1013904223>>>0)/2**32);};
export function operatingPoses(input,model,{fine=false,independent=false}={}){
 const joints=model.joints.filter(j=>j.type!=='fixed'),lo=joints.map(j=>j.limits[0]),hi=joints.map(j=>j.limits[1]),mid=lo.map((v,i)=>(v+hi[i])/2),poses=[];
 const push=(q,stage)=>poses.push({q:[...q],stage});push(mid,'range_midpoint');push(lo,'range_lower_corner');push(hi,'range_upper_corner');
 const home=joints.map((j,i)=>input.task.initial_q?.[i]??Math.max(lo[i],Math.min(hi[i],0)));push(home,'required_initial');
 for(let i=0;i<joints.length;i++)for(const v of [lo[i],hi[i]]){const q=[...mid];q[i]=v;push(q,'joint_limit_'+joints[i].id);}
 for(let i=0;i<joints.length;i++)for(let k=i+1;k<joints.length;k++)for(const a of [lo[i],hi[i]])for(const b of [lo[k],hi[k]]){const q=[...mid];q[i]=a;q[k]=b;push(q,'paired_limits_'+joints[i].id+'_'+joints[k].id);}
 const seed=(input.settings.seed+(independent?7919:0)+(fine?4171:0))>>>0,rng=random(seed);
 for(let n=0;n<(fine?input.safety.range_samples*2:input.safety.range_samples);n++)push(lo.map((v,i)=>v+rng()*(hi[i]-v)),'joint_space_sample');
 const critical=statics({schema_name:'arm-analysis-request',schema_version:'1.0',design_model:model,options:{poses:[],design_factor:1.2,search:{samples:fine?96:32,seed,elite_count:1,refine_sweeps:fine?4:2}}});
 for(const row of critical.summary){const q=joints.map(j=>row.critical_pose.q[j.name]);push(q,'static_critical_'+row.joint);
  for(let i=0;i<joints.length;i++)for(const sign of [-1,1]){const near=[...q];near[i]=Math.max(lo[i],Math.min(hi[i],q[i]+sign*(joints[i].type==='revolute'?Math.PI/180:.002)));push(near,'static_critical_neighborhood_'+row.joint);}}
 const memory=counterexamples.get(input.source_sha256)||[];
 const known=memory.filter(p=>p.q.length===joints.length&&p.q.every((q,i)=>q>=lo[i]&&q<=hi[i]));
 return {poses:[...known,...poses],statics:critical,counts:{boundary:3+1+2*joints.length+2*joints.length*(joints.length-1),counterexamples:known.length,total:known.length+poses.length},seed};
}
export function guardCandidate(input,values,options={}){
 const model=candidateModel(input,values,{heavy:options.heavy}).model,bank=operatingPoses(input,model,options);
 let result;try{result=checkGeneratorPoses(model,bank.poses,input.task.minimum_clearance_m,{obstacles:input.task.obstacles});}catch(error){if(error.code!=='INVALID_GEOMETRY')throw error;result={status:'failed',error:error.message,requested_poses:bank.poses.length,tested_poses:0,findings:[],worst_case:null};}
 if(result.worst_case){const old=counterexamples.get(input.source_sha256)||[];if(!old.some(p=>JSON.stringify(p.q)===JSON.stringify(result.worst_case.q)))counterexamples.set(input.source_sha256,[...old,{q:result.worst_case.q,stage:'reused_counterexample'}].slice(-24));}
 return {...result,bank:bank.counts,seed:bank.seed,static_range:bank.statics,pose_bank:bank.poses};
}
export function workingInput(input,limits){return {...input,_working_limits:limits};}
export function selectOperatingLimits(input,values){
 const key=hash({source:input.input_sha256,values,safety:input.safety});if(choices.has(key))return choices.get(key);
 const base=candidateModel(input,values).model,joints=base.joints.filter(j=>j.type!=='fixed');
 const fractions=input.safety.limit_mode==='optimize'?[1,.85,.7,input.safety.minimum_range_fraction].filter((v,i,a)=>v>=input.safety.minimum_range_fraction&&a.indexOf(v)===i):[1];
 const attempts=[];let selected;
 for(const fraction of fractions){
  const limits=Object.fromEntries(joints.map((j,i)=>{const [lo,hi]=j.limits,center=input.task.initial_q?.[i]??input.task.trajectory_suite?.[0]?.initial_q?.[i]??(lo+hi)/2,width=(hi-lo)*fraction;
   const lower=Math.max(lo,Math.min(hi-width,center-width/2));return [j.id,[lower,lower+width]];}));
  const one=workingInput(input,limits),guard=guardCandidate(one,values);
  const originals=input.model.joints.filter(j=>j.type!=='fixed');
  const retained=Math.min(...originals.map(j=>(limits[j.id][1]-limits[j.id][0])/(j.limits[1]-j.limits[0])));
  const changed=originals.some(j=>j.limits.some((v,k)=>Math.abs(v-limits[j.id][k])>1e-10));
  if(input.safety.limit_mode==='keep'&&changed){guard.status='failed';guard.error='保持原限位模式下，该尺寸不能容纳原工作行程';guard.constraint='working_limit_changed';}
  if(retained<input.safety.minimum_range_fraction-1e-10){guard.status='failed';guard.error='工作范围小于用户声明的最小保留比例';guard.constraint='working_range_retention';}
  attempts.push({fraction,retained_fraction:retained,status:guard.status,worst_case:guard.worst_case,error:guard.error});
  selected={input:one,guard,limits,range_fraction:retained,window_fraction:fraction,attempts};if(guard.status==='passed')break;
 }
 choices.set(key,selected);return selected;
}
export function modelForCandidate(input,row){const entry=candidateModel(workingInput(input,row.working_limits),row.values);entry.geometry_validation=structuredClone(row.geometry_validation);entry.model.provenance.assumptions.push('综合优化生成器几何有限采样复核：'+JSON.stringify(row.geometry_validation)+'；工作限位 '+JSON.stringify(row.working_limits)+'；机械边界保留。');return entry;}

export function resetGeometryRun(){choices.clear();counterexamples.clear();}

export function certifyGeneratorModel(model){
 const key=generatorGeometry(model).key;
 if(!certificates.has(key)){
  const limits=Object.fromEntries(model.joints.filter(j=>j.type!=='fixed').map(j=>[j.id,{effort:1,velocity:1}]));
  const input=simulationInput({design_model:model,robot_name:'optimization_geometry',targets:['urdf'],limits});
  certificates.set(key,bridge({input,certify:true}).native_review);
 }
 return certificates.get(key);
}
