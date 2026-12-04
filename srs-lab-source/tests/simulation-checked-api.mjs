import test from 'node:test';
import assert from 'node:assert/strict';
import {spawn,spawnSync} from 'node:child_process';
import {mkdtemp,readFile,writeFile,rm} from 'node:fs/promises';
import {tmpdir} from 'node:os';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {prepareRequests} from '../server/module-specs.mjs';
import {scenePython} from '../server/scene-simulation.mjs';

test('real export API requires MuJoCo runtime even when disabled in env, exposes acceptance, and rejects subsequently failed reports',{timeout:60000},async t=>{
 const python=scenePython();if(spawnSync(python,['-c','import mujoco,numpy,PIL'],{encoding:'utf8'}).status!==0){t.skip('MuJoCo Python unavailable');return;}
 const root=await mkdtemp(path.join(tmpdir(),'arm-checked-http-'));
 const script=`import {createServer} from 'node:net';const s=createServer();s.listen(0,'127.0.0.1',()=>{process.env.PORT=String(s.address().port);s.close(async()=>{await import('./server/index.mjs');console.log('URL=http://127.0.0.1:'+process.env.PORT);});});`;
 const server=spawn(process.execPath,['--input-type=module','-e',script],{cwd:new URL('../',import.meta.url),env:{...process.env,ARM_SIM_PYTHON:python,ARM_SIM_RUNTIME_CHECKS:'false',ARM_EXECUTION_MODE:'local',ARM_SCENE_STORAGE:root,ARM_SCENE_AGENT_COMMAND:'/does-not-exist'},stdio:['ignore','pipe','pipe']});
 try{
  const url=await new Promise((resolve,reject)=>{let output='';const timer=setTimeout(()=>reject(Error('startup timeout')),10000);server.stdout.on('data',chunk=>{output+=chunk;const m=output.match(/URL=(http:\/\/\S+)/);if(m){clearTimeout(timer);resolve(m[1]);}});server.on('error',reject);server.on('exit',code=>{clearTimeout(timer);reject(Error('exit '+code));});});
  const raw=JSON.parse(await readFile(new URL('../../examples/models/seven-axis.json',import.meta.url))),model=prepareRequests(raw).motion.design_model;
  model.name='Checked synthetic single axis';delete model.payload;
  model.base_in_world={xyz_m:[0,0,0],rpy_rad:[0,0,0]};
  model.joints=[{...model.joints[0],name:'J1',axis:[0,0,1],origin:{xyz_m:[0,0,.1],rpy_rad:[0,0,0]},limits:[-1,1],components:[{name:'link',provenance:{source:'synthetic regression fixture',assumptions:['Illustrative single axis; not a production design.']},mass_kg:1,com_m:[0,0,.05],inertia_kg_m2:[[.01,0,0],[0,.01,0],[0,0,.01]]}],simulation_limits:{effort:10,velocity:1}}];
  model.tip={xyz_m:[0,0,.15],rpy_rad:[0,0,0]};
  const response=await fetch(url+'/api/simulation-export',{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify({design_model:model,robot_name:'CheckedSingle',targets:['mujoco'],density_kg_m3:2000})});
  assert.equal(response.status,200,response.status===200?'':await response.text());
  assert.equal(response.headers.get('x-model-package-status'),'generated');assert.equal(response.headers.get('x-scene-model-ready'),'true');assert.equal(Buffer.from(await response.arrayBuffer()).subarray(0,2).toString(),'PK');
  const id=response.headers.get('x-scene-model-id'),cert=await (await fetch(url+`/api/generated-models/${id}/acceptance`)).json();assert.equal(cert.outcome,'accepted');assert.equal(cert.scene_ready,true);assert.equal(cert.inventory_passed,true);
  const manifestUrl=url+`/api/generated-models/${id}/manifest`,manifest=await (await fetch(manifestUrl)).json();assert.equal(manifest.targets.mujoco.runtime_validation,'passed');
  const repairModel=structuredClone(model);repairModel.simulation_dimensions={joints:{[model.joints[0].id]:{diameter_m:.18,axial_width_m:.10}}};
  const repairedResponse=await fetch(url+'/api/simulation-export',{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify({design_model:repairModel,robot_name:'RepairSingle',targets:['mujoco'],density_kg_m3:2000})});
  assert.equal(repairedResponse.status,200,repairedResponse.status===200?'':await repairedResponse.text());assert.equal(repairedResponse.headers.get('x-scene-model-ready'),'true');assert.ok(Number(repairedResponse.headers.get('x-model-repair-attempts'))>0);await repairedResponse.arrayBuffer();
  const repairedId=repairedResponse.headers.get('x-scene-model-id'),repairedCert=await (await fetch(url+`/api/generated-models/${repairedId}/acceptance`)).json();assert.equal(repairedCert.outcome,'accepted');assert.equal(repairedCert.attempts[0].collision_status,'failed');assert.ok(repairedCert.attempts.every(a=>a.resolved_physics_unchanged));
  const repairedHTML=await (await fetch(url+`/api/generated-models/${repairedId}/report`)).text();assert.match(repairedHTML,/尺寸调整/);assert.match(repairedHTML,/diameter_m/);assert.match(repairedHTML,/已采用/);
  const reportResponse=await fetch(url+`/api/generated-models/${id}/report`);assert.match(reportResponse.headers.get('content-type'),/text\/html/);assert.match(await reportResponse.text(),/通过场景模型接入检查/);
  const modelRoot=path.join(root,'models',id,'model'),entry=path.join(modelRoot,manifest.targets.mujoco.entry),originalEntry=await readFile(entry,'utf8');
  await writeFile(entry,originalEntry+'\n<!-- edited after acceptance -->');
  const changed=await fetch(url+'/api/scene-simulation/plan',{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify({description:'保持当前姿态',model_id:id})});assert.equal(changed.status,422);assert.match(JSON.stringify(await changed.json()),/资源与验收清单不一致/);
  await writeFile(entry,originalEntry);
  const file=path.join(root,'models',id,'model/report/manifest.json');manifest.targets.mujoco.runtime_validation='pending';await writeFile(file,JSON.stringify(manifest));
  const attempt=await fetch(url+'/api/scene-simulation/plan',{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify({description:'保持当前姿态',model_id:id})});assert.equal(attempt.status,422);assert.match(JSON.stringify(await attempt.json()),/运行检查未通过/);
 }finally{server.kill('SIGTERM');await new Promise(resolve=>{if(server.exitCode!==null)resolve();else server.once('exit',resolve);});await rm(root,{recursive:true,force:true});}
});
