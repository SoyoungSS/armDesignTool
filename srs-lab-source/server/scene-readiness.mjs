import {readFile,readdir} from 'node:fs/promises';
import {createHash} from 'node:crypto';
import path from 'node:path';
// File creation/compilation and acceptance are separate. Evaluate the reports, not cached success labels.
export function assessSceneReadiness(manifest,validation,acceptance){
 const target=manifest?.targets?.mujoco??{},collision=validation?.collision_review,packing=validation?.module_packing,reasons=[];
 if(!target.generated)reasons.push('未生成 MuJoCo 入口');
 if(!['static_checked','runtime_validated'].includes(target.status))reasons.push('MuJoCo 目标状态为 '+(target.status??'未知'));
 if(target.static_checks!=='passed')reasons.push('MuJoCo 格式/静态检查未通过');
 if(!['passed','not_applicable'].includes(target.assembly_validation))reasons.push('装配检查未通过或未完成');
 if(target.collision_validation!=='passed'||collision?.status!=='passed')reasons.push('零件级碰撞复核未通过或未完成');
 if(!['passed','not_applicable'].includes(packing?.status))reasons.push('模组包络检查未通过或未完成');
 if(target.runtime_validation!=='passed')reasons.push('MuJoCo 运行检查未通过或未完成');
 if(manifest?.checked_export&&(acceptance?.outcome!=='accepted'||acceptance?.scene_ready!==true||acceptance?.inventory_passed!==true))reasons.push('导出验收证书缺失或未通过');
 const worst=collision?.worst_case;
 if(worst&&worst.status==='failed')reasons.push(String(worst.pose)+'：'+(worst.parts??[]).join(' / ')+(typeof worst.overlap_evidence_m==='number'?'，重叠证据 '+(worst.overlap_evidence_m*1000).toFixed(2)+' mm':''));
 return {simulation_ready:!reasons.length,simulation_blockers:reasons,validation_summary:{mujoco_status:target.status??'unknown',static_checks:target.static_checks??'unknown',assembly_validation:target.assembly_validation??'unknown',collision_validation:target.collision_validation??'unknown',collision_review:collision?.status??'unknown',module_packing:packing?.status??'unknown',runtime_validation:target.runtime_validation??'pending'},mujoco_status:target.status??'unknown'};
}
async function verifyInventory(directory,manifest){
 const expected=manifest.files;
 if(!expected||!Object.keys(expected).length||!Object.hasOwn(expected,manifest.targets?.mujoco?.entry??''))return false;
 const actual={},ignored=new Set(['manifest.json','validation.json','report.md']);
 async function walk(relative=''){
  for(const item of await readdir(path.join(directory,relative),{withFileTypes:true})){
   const name=relative?relative+'/'+item.name:item.name;
   if(item.isSymbolicLink())throw Error('symbolic model resource');
   if(item.isDirectory())await walk(name);
   else if(item.isFile()&&!ignored.has(item.name))actual[name]=createHash('sha256').update(await readFile(path.join(directory,name))).digest('hex');
  }
 }
 await walk();return Object.keys(actual).length===Object.keys(expected).length&&Object.entries(actual).every(([name,digest])=>expected[name]===digest);
}
export async function readSceneReadiness(directory){
 try{
  const [manifest,validation]=await Promise.all(['manifest','validation'].map(name=>readFile(path.join(directory,'report',name+'.json'),'utf8').then(JSON.parse)));
  let acceptance;try{acceptance=JSON.parse(await readFile(path.join(directory,'report/export_acceptance.json'),'utf8'));}catch{}
  const verdict=assessSceneReadiness(manifest,validation,acceptance);
  if(manifest.checked_export){
   let intact=false;try{intact=await verifyInventory(directory,manifest);}catch{}
   verdict.validation_summary.inventory_validation=intact?'passed':'failed';
   if(!intact){verdict.simulation_ready=false;verdict.simulation_blockers.push('模型资源与验收清单不一致，文件可能被修改或缺失，请重新生成验收');}
  }
  return verdict;
 }
 catch{return {simulation_ready:false,simulation_blockers:['模型检查报告缺失或无法读取，请重新生成并查看检查报告'],validation_summary:{},mujoco_status:'unknown'};}
}
export function assertSceneReady(model){
 if(!model?.metadata?.simulation_ready){const detail=(model?.metadata?.simulation_blockers??['检查尚未通过']).join('；');throw Object.assign(Error('模型检查未通过，不能进入场景仿真：'+detail+'。请查看模型检查报告，修复并重新导出；当前生成包仅供诊断/3D查看。'),{code:'INVALID_INPUT'});}
}
