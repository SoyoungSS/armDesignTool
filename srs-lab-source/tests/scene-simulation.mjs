import test from 'node:test';
import assert from 'node:assert/strict';
import {mkdtemp,readFile,writeFile,rm,mkdir,symlink,stat} from 'node:fs/promises';
import {tmpdir} from 'node:os';
import path from 'node:path';
import {spawnSync} from 'node:child_process';
import {fileURLToPath} from 'node:url';
import {validateSceneInput,validateScenePlan,createScenePlan,getSceneJob,runSceneJob,sceneJobSnapshot,cancelSceneJob,sceneArtifact,scenePython,refreshSceneExports,sceneArchive} from '../server/scene-simulation.mjs';
import {generatedModelList,generatedModelViewer} from '../server/generated-models.mjs';
import {registerSceneModel,listSceneModels,containedFile} from '../server/scene-storage.mjs';
const fixture=fileURLToPath(new URL('./fixtures/scene-agent.mjs',import.meta.url));
const external={ARM_SCENE_AGENT_COMMAND:process.execPath,ARM_SCENE_AGENT_ARGS:JSON.stringify([fixture])};
const waitJob=async(id,env)=>{await (await getSceneJob(id,env)).promise;return sceneJobSnapshot(id,env);};
test('scene inputs preserve unknowns and reject changed cycles',()=>{
 const input=validateSceneInput({description:'保持姿态'});assert.equal(input.cycles,null);assert.equal(input.max_time_s,null);assert.equal(input.model_id,null);assert.throws(()=>validateSceneInput({description:'x',cycles:1.2}));
 const plan={schema_name:'arm-scene-plan',schema_version:'1.0',summary:'test',strategy:'test',ready_to_run:true,phases:[],success_criteria:[],physics:[],assumptions:[],missing_inputs:[],limitations:[],sources_read:[],cycles:null,max_time_s:null};
 validateScenePlan(plan,{...input,assumption_policy:'strict'},null);assert.equal(plan.ready_to_run,false);assert.ok(plan.missing_inputs.length>=3);assert.throws(()=>validateScenePlan({...plan,cycles:3},{...input,cycles:1},{}),/轮数/);
});
test('Agent planning requires missing information and supports cancellation',async()=>{
 const root=await mkdtemp(path.join(tmpdir(),'arm-scene-plan-')),env={...external,ARM_SCENE_STORAGE:root};
 try{const first=await createScenePlan({description:'只知道需要搬运'},env);const result=await waitJob(first.id,env);assert.equal(result.status,'needs_input');assert.ok(result.plan.missing_inputs.some(x=>x.includes('模型')));
 const slow=await createScenePlan({description:'slow'},env);await cancelSceneJob(slow.id,env);assert.equal((await waitJob(slow.id,env)).status,'cancelled');}finally{await rm(root,{recursive:true,force:true});}
});
test('artifacts reject traversal and symlink escape',async()=>{
 const root=await mkdtemp(path.join(tmpdir(),'arm-scene-paths-'));try{await mkdir(path.join(root,'project'));await writeFile(path.join(root,'secret'),'private');await symlink(path.join(root,'secret'),path.join(root,'project','link'));await assert.rejects(containedFile(path.join(root,'project'),'../secret'));await assert.rejects(containedFile(path.join(root,'project'),'link'));}finally{await rm(root,{recursive:true,force:true});}
});
test('approved scene runs the real Skill, loads and replay',{timeout:120000},async t=>{
 const python=scenePython();if(spawnSync(python,['-c','import mujoco,matplotlib,numpy'],{encoding:'utf8'}).status!==0){t.skip('MuJoCo task Python missing');return;}
 const root=await mkdtemp(path.join(tmpdir(),'arm-scene-physics-')),env={...external,ARM_SCENE_STORAGE:path.join(root,'store'),ARM_SCENE_PYTHON:python};
 try{
 const raw={schema_version:'1.0',model:{name:'ScenePhysicsTest',joints:[{name:'J1',type:'revolute',origin:{xyz_m:[0,0,.1],rpy_rad:[0,0,0]},axis:[0,0,1],limits:[-1,1],components:[{name:'link',mass_kg:1,com_m:[0,0,.05],inertia_frame:'link',inertia_kg_m2:[[.01,0,0],[0,.01,0],[0,0,.01]]}]}],tip:{xyz_m:[0,0,.15],rpy_rad:[0,0,0]}},physics:{fixed_base_massless:true},drives:{J1:{effort:10,velocity:1}},export:{mode:'strict',targets:['mujoco']}};
 const input=path.join(root,'model.json'),output=path.join(root,'generated');await writeFile(input,JSON.stringify(raw));
 const generator=fileURLToPath(new URL('../../arm-sim-model-generator/scripts/generate.py',import.meta.url));const generated=spawnSync(python,[generator,'generate','--input',input,'--output',output,'--runtime'],{encoding:'utf8',timeout:30000});assert.equal(generated.status,0,generated.stderr+generated.stdout);
 const attempt=JSON.parse(await readFile(path.join(output,'latest_attempt.json'))),model=await registerSceneModel(attempt.run_directory,{name:'one joint test'},env);assert.ok(model.id);assert.equal((await listSceneModels(env)).length,1);
 const context={decision_id:'test-decision',revision:1,model_sha256:'c'.repeat(64)};
 await assert.rejects(createScenePlan({description:'不可混用旧模型',model_id:model.id,configuration_context:context},env),/尚无匹配/);
 const viewerMetadata=await generatedModelList(env);assert.equal(viewerMetadata[0].id,model.id);
 const metadataPath=path.join(env.ARM_SCENE_STORAGE,'models',model.id,'metadata.json');
 const manifestPath=path.join(env.ARM_SCENE_STORAGE,'models',model.id,'model/report/manifest.json'),originalManifest=await readFile(manifestPath,'utf8'),failedManifest=JSON.parse(originalManifest);failedManifest.targets.mujoco.status='failed';failedManifest.targets.mujoco.collision_validation='failed';await writeFile(manifestPath,JSON.stringify(failedManifest));
 const view=await generatedModelViewer(model.id,env);assert.equal(view.frames.length,2);assert.equal(view.joints.length,1);assert.ok(view.geoms.length>0);assert.equal(view.export_status,'failed');assert.deepEqual(await generatedModelViewer(model.id,env),view);
 const validationPath=path.join(env.ARM_SCENE_STORAGE,'models',model.id,'model/report/validation.json'),originalValidation=await readFile(validationPath,'utf8'),diagnostic=JSON.parse(originalValidation);
 diagnostic.collision_review.worst_case={pose:'diagnostic_test',status:'failed',q:{J1:.3}};await writeFile(validationPath,JSON.stringify(diagnostic));
 const posed=await generatedModelViewer(model.id,env);assert.equal(posed.frames.length,3);assert.equal(posed.frames[2].pose_name,'diagnostic_test');assert.equal(posed.frames[2].q.J1,.3);assert.notDeepEqual(posed.frames[2].bodies,posed.frames[0].bodies);
 await writeFile(validationPath,originalValidation);assert.equal((await generatedModelViewer(model.id,env)).frames.length,2);
 assert.equal((await listSceneModels(env))[0].simulation_ready,false);
 await assert.rejects(createScenePlan({description:'失败模型不能调用 Agent',model_id:model.id}, {...env,ARM_SCENE_AGENT_COMMAND:'/definitely-not-an-agent'}),/模型检查未通过/);
 await assert.rejects(createScenePlan({description:'失败模型不能自动选取'},env),/模型检查未通过/);
 await writeFile(manifestPath,originalManifest);assert.equal((await listSceneModels(env))[0].simulation_ready,true);
 const job=await createScenePlan({description:'保持初始姿态，无工具物体，单次试验',model_id:model.id,cycles:1,max_time_s:.4},env),plan=await waitJob(job.id,env);assert.equal(plan.status,'ready');await assert.rejects(runSceneJob(job.id,{plan_sha256:'wrong'},env),/审阅/);
 await runSceneJob(job.id,{plan_sha256:plan.plan_sha256},env);const finished=await waitJob(job.id,env);assert.equal(finished.status,'completed',JSON.stringify(finished));assert.equal(finished.result.measured.status,'passed');assert.ok(finished.result.preparation_notes.includes('准备阶段尚未执行仿真'));assert.ok(!finished.result.limitations.some(note=>note.includes('尚未执行仿真')));assert.equal(finished.result.measured.evaluation.cycles_completed,1);assert.ok(finished.result.measured.samples>1);assert.equal(finished.result.load_spectrum.status,'exported');assert.equal(finished.result.replay_available,true,finished.result.replay_error);
 const automatic=await createScenePlan({description:'repair-once',auto_run:true}, {...env,ARM_SCENE_MAX_SIM_SECONDS:'.4'});
 const automaticResult=await waitJob(automatic.id,env);assert.equal(automaticResult.status,'completed',JSON.stringify(automaticResult));assert.equal(automaticResult.input.model_id,model.id);assert.equal(automaticResult.plan.cycles,1);assert.equal(automaticResult.plan.max_time_s,.4);assert.equal(automaticResult.result.assumption_policy,'concept');assert.ok(automaticResult.events.some(event=>event.message.includes('自动修复一次')));
 const executedContractPath=await sceneArtifact(automatic.id,automaticResult.result.run_path+'/input/task_contract.json',env);const executedContract=JSON.parse(await readFile(executedContractPath));assert.equal(executedContract.assumption_authorization.kind,'delegated_concept_defaults');assert.equal(executedContract.confirmation.evidence.authorization_type,'delegated_concept_defaults');
 const budgetJob=await createScenePlan({description:'budget-adjust',model_id:model.id,auto_run:true},env);
 const budgetResult=await waitJob(budgetJob.id,env);assert.equal(budgetResult.status,'completed',JSON.stringify(budgetResult));assert.equal(budgetResult.plan.max_time_s,2);
 const budgetContract=JSON.parse(await readFile(await sceneArtifact(budgetJob.id,budgetResult.result.run_path+'/input/task_contract.json',env)));
 assert.ok(Math.abs(budgetContract.confirmation.evidence.timing_adjustment.required_s-.702)<1e-10);assert.equal(budgetContract.max_time_s,2);
 const explicitJob=await createScenePlan({description:'budget-adjust',model_id:model.id,max_time_s:.4,auto_run:true},env);
 const explicitResult=await waitJob(explicitJob.id,env);assert.equal(explicitResult.status,'failed');assert.equal(explicitResult.plan.max_time_s,.4);assert.match(explicitResult.error,/至少需要/);
 const revision=await createScenePlan({description:'速度减半',previous_job_id:automatic.id},env);await waitJob(revision.id,env);const revisionJob=await getSceneJob(revision.id,env);assert.equal(revisionJob.previous.id,automatic.id);assert.equal(revisionJob.previous.input.description,'repair-once');
 const replay=JSON.parse(await readFile(await sceneArtifact(job.id,'viewer.json',env)));assert.ok(replay.frames.length>1);assert.ok(replay.frames.every(frame=>frame.phase==='hold'));
 const csv=finished.result.artifacts.find(a=>a.path===finished.result.run_path+'/data/joints.csv');assert.ok(csv);assert.match(await readFile(await sceneArtifact(job.id,csv.path,env),'utf8'),/J1/);
 assert.equal(finished.result.joint_exports.status,'exported');assert.equal(finished.result.joint_exports.modules.length,1);
 const entry=finished.result.joint_exports.modules[0];assert.equal(entry.joint,'J1');assert.equal(entry.state_samples,finished.result.measured.samples);
 const html=await readFile(await sceneArtifact(job.id,finished.result.run_path+'/'+finished.result.joint_exports.html,env),'utf8');assert.match(html,/data:image\/svg\+xml;base64,/);assert.match(html,/data-joint="J1"/);
 const perJoint=await readFile(await sceneArtifact(job.id,finished.result.run_path+'/'+entry.state_csv,env),'utf8');assert.match(perJoint,/position_deg/);assert.match(perJoint,/force_x_N/);
 const archives=await Promise.all([sceneArchive(job.id,env),sceneArchive(job.id,env)]);assert.equal(archives[0],archives[1]);
 const archiveTime=(await stat(archives[0])).mtimeMs;await sceneArchive(job.id,env);assert.equal((await stat(archives[0])).mtimeMs,archiveTime);
 const zipCheck=spawnSync(scenePython(env),['-c','import sys,zipfile;z=zipfile.ZipFile(sys.argv[1]);assert z.testzip() is None;assert "index.html" in z.namelist();assert "data/joints.csv" in z.namelist();assert not any(n.startswith("source/") for n in z.namelist())',archives[0]],{encoding:'utf8'});assert.equal(zipCheck.status,0,zipCheck.stderr);
 const refreshed=await refreshSceneExports(job.id,env);assert.deepEqual(refreshed.result.measured,finished.result.measured);assert.equal(refreshed.status,'completed');assert.equal(refreshed.result.joint_exports.status,'exported');
 const matchingMetadata=JSON.parse(await readFile(metadataPath));Object.assign(matchingMetadata,{configuration:{decision_id:context.decision_id,revision:1},design_model_sha256:context.model_sha256});await writeFile(metadataPath,JSON.stringify(matchingMetadata));
 const matching=await createScenePlan({description:'同构型模型',cycles:1,max_time_s:.4,configuration_context:context},env);const matchingPlan=await waitJob(matching.id,env);assert.equal(matchingPlan.input.model_id,model.id);assert.equal(matchingPlan.status,'ready');
 await assert.rejects(createScenePlan({description:'错误参数版本',model_id:model.id,configuration_context:{...context,revision:2}},env),/尚无匹配/);
 const other=await registerSceneModel(attempt.run_directory,{name:'different export'},env);
 const next=await createScenePlan({description:'不同模型不继承旧控制器',model_id:other.id,previous_job_id:job.id,cycles:1,max_time_s:.4},env);await waitJob(next.id,env);assert.equal((await getSceneJob(next.id,env)).previous,null);assert.equal((await getSceneJob(next.id,env)).input.previous_context_ignored,'different_model_version');
 }finally{await rm(root,{recursive:true,force:true});}
});

test('Agent construction timeout reports failure explicitly rather than proxy success',async()=>{
 const root=await mkdtemp(path.join(tmpdir(),'arm-scene-timeout-')),env={...external,ARM_SCENE_STORAGE:root,ARM_SCENE_AGENT_TIMEOUT_MS:'50'};
 try{const job=await createScenePlan({description:'slow'},env);const result=await waitJob(job.id,env);assert.equal(result.status,'failed');assert.match(result.error,/构建超时/);assert.match(result.error,/不会切换为载荷代理/);assert.equal(result.result.completion.request_fulfilled,false);}finally{await rm(root,{recursive:true,force:true});}
});
