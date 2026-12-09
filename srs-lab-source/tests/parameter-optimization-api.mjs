import test from 'node:test';
import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import {mkdtemp,rm} from 'node:fs/promises';
import {tmpdir} from 'node:os';
import path from 'node:path';
import {safeOptimizationInput as optimizationInput} from './fixtures/optimization-input.mjs';

test('optimization HTTP jobs compute asynchronously, persist evidence, enforce candidate downloads and cancel safely',{timeout:180000},async()=>{
 const root=await mkdtemp(path.join(tmpdir(),'arm-opt-http-'));
 const script=`import {createServer} from 'node:net';const socket=createServer();socket.listen(0,'127.0.0.1',()=>{process.env.PORT=String(socket.address().port);socket.close(async()=>{await import('./server/index.mjs');console.log('URL=http://127.0.0.1:'+process.env.PORT);});});`;
 const start=()=>spawn(process.execPath,['--input-type=module','-e',script],{cwd:new URL('../',import.meta.url),env:{...process.env,ARM_OPTIMIZATION_STORAGE:root},stdio:['ignore','pipe','pipe']});
 const ready=server=>new Promise((resolve,reject)=>{let output='',err='';const timer=setTimeout(()=>reject(Error('startup timeout '+err)),10000);server.stderr.on('data',c=>err+=c);server.stdout.on('data',c=>{output+=c;const m=output.match(/URL=(http:\/\/\S+)/);if(m){clearTimeout(timer);resolve(m[1]);}});server.on('exit',c=>{clearTimeout(timer);reject(Error('server exit '+c+' '+err));});server.on('error',reject);});
 let server=start();
 try{
  let url=await ready(server);const post=(route,body)=>fetch(url+route,{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify(body)});
  assert.equal((await fetch(url+'/parameter-optimization-page.mjs')).status,200);
  assert.match(await (await fetch(url+'/')).text(),/data-tab="optimization"/);
  const invalid=optimizationInput();invalid.ranges={wrong:[1,2]};assert.equal((await post('/api/parameter-optimization/jobs',invalid)).status,422);
  const response=await post('/api/parameter-optimization/jobs',optimizationInput());assert.equal(response.status,202);const {job}=await response.json();
  const route='/api/parameter-optimization/jobs/'+job.id;
  assert.equal((await post('/api/parameter-optimization/jobs',optimizationInput())).status,409);
  let snapshot;
  for(let i=0;i<2400;i++){snapshot=(await (await fetch(url+route)).json()).job;if(!['running','refining'].includes(snapshot.status))break;await new Promise(r=>setTimeout(r,25));}
  assert.equal(snapshot.status,'completed',snapshot.error);assert.ok(snapshot.result.verified.length);assert.ok(snapshot.result.verified.every(r=>r.objectives.length===4&&r.dexterity));assert.ok(snapshot.result.dexterity_suite.suite_sha256);const id=snapshot.result.recommended_id;
  assert.equal((await fetch(url+route+'/adopt?candidate=0000000000000000')).status,422);
  const entry=await (await fetch(url+route+'/adopt?candidate='+id)).json();assert.equal(entry.dh.verification.passed,true);assert.equal(entry.model.configuration.template_id,'custom_serial');assert.equal(entry.source_sha256,job.source_sha256);
  assert.match(await (await fetch(url+route+'/csv')).text(),/dexterity_pose_success_rate/);assert.match(await (await fetch(url+route+'/report')).text(),/灵巧可达率/);
  const result=await (await fetch(url+route+'/result')).json();assert.ok(result.models[id]);assert.ok(result.rechecks.every(c=>!c.passed||c.fine.screen_feasible&&c.independent.screen_feasible&&c.heavy.screen_feasible));
  await new Promise(resolve=>{server.once('exit',resolve);server.kill('SIGTERM');});server=start();url=await ready(server);
  assert.equal((await (await fetch(url+route)).json()).job.status,'completed');assert.equal((await (await fetch(url+route+'/adopt?candidate='+id)).json()).dh.verification.passed,true);
  const random=optimizationInput();random.task={mode:'random',trajectory_count:3,minimum_sigma:0};
  const batch=(await (await post('/api/parameter-optimization/jobs',random)).json()).job;const batchRoute='/api/parameter-optimization/jobs/'+batch.id;
  for(let i=0;i<2400;i++){snapshot=(await (await fetch(url+batchRoute)).json()).job;if(!['running','refining'].includes(snapshot.status))break;await new Promise(r=>setTimeout(r,25));}
  assert.equal(snapshot.status,'completed',snapshot.error);assert.equal(snapshot.result.trajectory_suite.count,3);
  const trajectories=await (await fetch(url+batchRoute+'/trajectories')).json();assert.equal(trajectories.trajectories.length,3);assert.equal(trajectories.metadata.suite_sha256,snapshot.result.trajectory_suite.suite_sha256);
  assert.ok(snapshot.result.verified.every(r=>r.passed_trajectory_count===3&&r.skipped_trajectory_count===0));
  const slow=optimizationInput('srs7');slow.settings.budget=192;
  const started=await post('/api/parameter-optimization/jobs',slow);assert.equal(started.status,202);const cancelledRoute='/api/parameter-optimization/jobs/'+(await started.json()).job.id;
  assert.equal((await (await post(cancelledRoute+'/cancel',{})).json()).job.status,'cancelled');await new Promise(r=>setTimeout(r,100));assert.equal((await (await fetch(url+cancelledRoute)).json()).job.status,'cancelled');assert.equal((await fetch(url+cancelledRoute+'/result')).status,422);
  assert.equal((await fetch(url+'/api/parameter-optimization/jobs/../../etc/passwd')).status,404);
 }finally{if(server.exitCode===null)await new Promise(resolve=>{server.once('exit',resolve);server.kill('SIGTERM');});await rm(root,{recursive:true,force:true});}
});
