import test from 'node:test';
import assert from 'node:assert/strict';
import {mkdtemp,readFile,writeFile,rm} from 'node:fs/promises';
import {tmpdir} from 'node:os';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {spawnSync} from 'node:child_process';
import {createConfigurationDraft,fillConceptParameters,buildConfigurationModel} from '../../shared/model/configuration.mjs';
import {simulationInput} from '../server/simulation-export.mjs';
import {scenePython} from '../server/scene-simulation.mjs';
import {registerSceneModel} from '../server/scene-storage.mjs';

test('SCARA and Cartesian exports compile with their actual prismatic DOFs and keep the confirmed model fingerprint',{timeout:90000},async t=>{
 const python=scenePython();if(spawnSync(python,['-c','import mujoco,numpy,PIL'],{encoding:'utf8'}).status!==0){t.skip('model Python unavailable');return;}
 const root=await mkdtemp(path.join(tmpdir(),'configuration-export-'));
 try{for(const [id,expected] of [['scara4',[3,1]],['cartesian3',[0,3]]]){
  const model=buildConfigurationModel(fillConceptParameters(createConfigurationDraft({template_id:id})),{estimateMass:true});
  const limits=Object.fromEntries(model.joints.map(j=>[j.id,{effort:100,velocity:1}]));
  const request=simulationInput({design_model:model,robot_name:'arm_'+id,targets:['mujoco'],limits});
  const input=path.join(root,id+'.json'),output=path.join(root,id);await writeFile(input,JSON.stringify(request));
  const command=spawnSync(python,[fileURLToPath(new URL('../../arm-sim-model-generator/scripts/generate.py',import.meta.url)),'generate','--input',input,'--output',output,'--targets','mujoco'],{encoding:'utf8',timeout:60000});
  const attempt=JSON.parse(await readFile(path.join(output,'latest_attempt.json')));
  assert.ok(attempt.targets?.mujoco?.generated,command.stdout+command.stderr);assert.equal(attempt.targets.mujoco.static_checks,'passed');
  const script='import json,mujoco as m,sys\nr=m.MjModel.from_xml_path(sys.argv[1]);print(json.dumps([int((r.jnt_type==3).sum()),int((r.jnt_type==2).sum()),r.nv,r.nu]))';
  const loaded=spawnSync(python,['-c',script,path.join(attempt.run_directory,'mujoco/robot.xml')],{encoding:'utf8'});assert.equal(loaded.status,0,loaded.stderr);assert.deepEqual(JSON.parse(loaded.stdout),[...expected,model.joints.length,model.joints.length]);
  const saved=await registerSceneModel(attempt.run_directory,{name:id},{ARM_SCENE_STORAGE:path.join(root,'registry')});
  assert.equal(saved.configuration.decision_id,model.configuration.decision_id);assert.equal(saved.configuration.template_id,id);assert.equal(saved.design_model_sha256,request.metadata.design_model_sha256);
  // Compilation is not collision/whole-range acceptance; the original report status is retained.
  assert.equal(saved.mujoco_status,attempt.targets.mujoco.status);
 }}finally{await rm(root,{recursive:true,force:true});}
});
