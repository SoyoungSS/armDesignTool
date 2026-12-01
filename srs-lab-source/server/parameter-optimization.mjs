import {spawn} from 'node:child_process';
import {readFile,writeFile,mkdir,rename} from 'node:fs/promises';
import {randomUUID} from 'node:crypto';
import {fileURLToPath} from 'node:url';
import path from 'node:path';
import {normalizeRequest} from '../../arm-parameter-optimization/scripts/lib/request.mjs';
const cli=fileURLToPath(new URL('../../arm-parameter-optimization/scripts/run.mjs',import.meta.url));
const root=env=>path.resolve(env.ARM_OPTIMIZATION_STORAGE||fileURLToPath(new URL('../../.runtime/parameter-optimizations',import.meta.url)));
const jobs=new Map(),live=new Set(),active=new Set(['running','refining']);
const error=(message,code='INVALID_INPUT')=>Object.assign(Error(message),{code});
const publicJob=job=>({id:job.id,status:job.status,stage:job.stage,progress:job.progress,created_at:job.created_at,updated_at:job.updated_at,source_sha256:job.source_sha256,input_sha256:job.input_sha256,error:job.error??null,result:job.result?{trajectory_suite:job.result.trajectory_suite,status:job.result.status,recommended_id:job.result.recommended_id,alternatives:job.result.alternatives,verified:job.result.verified,candidates:job.result.candidates,failure_counts:job.result.failure_counts,scope:job.result.scope,baseline:job.result.baseline,rechecks:job.result.rechecks.map(c=>({id:c.id,passed:c.passed,relative_changes:c.relative_changes,failures:[...new Set([...c.fine.failures,...c.independent.failures,...c.heavy.failures])]}))}:null});
async function save(job){job.updated_at=new Date().toISOString();const data=JSON.stringify(publicJob(job));job.queue=(job.queue??Promise.resolve()).then(async()=>{await writeFile(path.join(job.directory,'job.json.partial'),data);await rename(path.join(job.directory,'job.json.partial'),path.join(job.directory,'job.json'));});await job.queue;}
async function get(id,env){if(!/^[a-f0-9-]{36}$/.test(id))throw error('任务编号无效');const key=root(env)+'/'+id;if(jobs.has(key))return jobs.get(key);const directory=path.join(root(env),id);let record;try{record=JSON.parse(await readFile(path.join(directory,'job.json'),'utf8'));}catch{throw error('优化任务不存在','NOT_FOUND');}const job={...record,directory};if(active.has(job.status)){job.status='interrupted';job.error='服务器重启，优化任务已中断，请重新提交';await save(job);}else if(['completed','no_feasible_solution'].includes(job.status)){job.result=JSON.parse(await readFile(path.join(directory,'result.json'),'utf8'));}jobs.set(key,job);return job;}
export async function startOptimization(raw,env=process.env){
 if(live.size)throw error('已有综合优化任务运行中，请等待或取消后重试','BUSY');
 const input=normalizeRequest(raw),timeout=Number(env.ARM_OPTIMIZATION_TIMEOUT_MS??900000);if(!Number.isFinite(timeout)||timeout<1000||timeout>3600000)throw error('ARM_OPTIMIZATION_TIMEOUT_MS 应为 1000–3600000','SERVER_CONFIG_ERROR');
 const id=randomUUID(),directory=path.join(root(env),id),job={id,directory,status:'running',stage:'准备优化任务',progress:{completed:0,total:input.settings.budget},source_sha256:input.source_sha256,input_sha256:input.input_sha256,created_at:new Date().toISOString()};
 // Reserve the slot before the first filesystem await: concurrent HTTP requests cannot both spawn.
 live.add(id);jobs.set(root(env)+'/'+id,job);
 try{await mkdir(directory,{recursive:true});await writeFile(path.join(directory,'request.json'),JSON.stringify(raw,null,2));await save(job);
  const child=spawn(process.execPath,[cli,'--input',path.join(directory,'request.json'),'--output',path.join(directory,'result.json'),'--report-dir',path.join(directory,'reports')],{stdio:['ignore','pipe','pipe'],env:{...env}});job.child=child;let buffer='',stderr='',ending=false;
  const timer=setTimeout(()=>{job.timeout=true;child.kill('SIGTERM');},timeout);timer.unref();
  child.stdout.on('data',chunk=>{if(!active.has(job.status))return;buffer+=chunk;const lines=buffer.split('\n');buffer=lines.pop();if(buffer.length>65536)buffer='';for(const line of lines){try{const event=JSON.parse(line);job.stage=event.message;job.progress=event;if(event.stage==='refining')job.status='refining';void save(job).catch(()=>{});}catch{}}});
  child.stderr.on('data',chunk=>{stderr=(stderr+chunk).slice(-6000);});
  const finish=async(code,failure)=>{if(ending)return;ending=true;clearTimeout(timer);live.delete(id);job.child=null;if(job.status==='cancelled'){await save(job);return;}if(code===0&&!failure){try{job.result=JSON.parse(await readFile(path.join(directory,'result.json'),'utf8'));job.status=job.result.status;job.stage=job.result.recommended_id?'优化完成，可查看并采纳精查方案':'没有通过全部约束与复核的方案';}catch(e){job.status='failed';job.error=e.message;}}else{job.status='failed';job.error=job.timeout?'计算超时，请减少预算或调整服务器超时':String(failure?.message??stderr??'计算进程失败').slice(-2000);}await save(job);};
  child.once('error',e=>{void finish(null,e).catch(()=>{});});child.once('close',code=>{void finish(code).catch(()=>{});});return publicJob(job);
 }catch(e){live.delete(id);job.status='failed';job.error=e.message;await save(job).catch(()=>{});throw e;}
}
export async function optimizationJob(id,env=process.env){return publicJob(await get(id,env));}
export async function cancelOptimization(id,env=process.env){const job=await get(id,env);if(active.has(job.status)){job.status='cancelled';job.stage='已取消；未完成结果不可采纳';job.child?.kill('SIGTERM');await save(job);}return publicJob(job);}
export async function optimizationInput(id,env=process.env){const job=await get(id,env);return JSON.parse(await readFile(path.join(job.directory,'request.json'),'utf8'));}
const esc=x=>String(x??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
export async function optimizationDownload(id,kind,candidate,env=process.env){
 const job=await get(id,env);if(!['completed','no_feasible_solution'].includes(job.status))throw error('任务未完成，不能下载或采纳结果');const result=job.result;
 if(kind==='result')return {data:JSON.stringify(result,null,2),type:'application/json',name:'optimization-result.json'};
 if(kind==='trajectories'){try{return {data:await readFile(path.join(job.directory,'reports/trajectories.json')),type:'application/json',name:'optimization-trajectories.json'};}catch{throw error('此任务没有自动生成的轨迹文件');}}
 if(kind==='csv')return {data:await readFile(path.join(job.directory,'reports/candidates.csv')),type:'text/csv; charset=utf-8',name:'optimization-candidates.csv'};
 if(kind==='report'){const html=`<!doctype html><meta charset="utf-8"><title>机械臂综合参数优化</title><style>body{font:15px/1.8 sans-serif;max-width:1100px;margin:36px auto}table{border-collapse:collapse;width:100%}td,th{padding:8px;border:1px solid #ddd}pre{white-space:pre-wrap}h1{color:#84384c}</style><h1>机械臂综合参数优化报告</h1><p>任务 ${esc(id)} · 输入 ${esc(result.input_sha256)}</p><p>推荐 ${esc(result.recommended_id??'无可采纳方案')}；当前模型的匹配指纹 ${esc(result.source_sha256)}</p><h2>测试工况</h2><pre>${esc(JSON.stringify(result.trajectory_suite??{mode:"manual",count:1},null,2))}</pre><h2>精查候选</h2><table><tr><th>候选</th><th>尺寸 / mm</th><th>质量 kg</th><th>载荷指标</th><th>区域覆盖</th><th>最小奇异值</th></tr>${result.verified.map(row=>`<tr><td>${esc(row.id)}</td><td>${esc(JSON.stringify(row.parameters))}</td><td>${esc(row.mass_kg)}</td><td>${esc(row.objectives[1])}</td><td>${esc(row.coverage)}</td><td>${esc(row.minimum_sigma)}</td></tr>`).join('')}</table><h2>范围</h2><pre>${esc(JSON.stringify(result.scope,null,2))}</pre><h2>假设</h2><pre>${esc(result.assumptions.join('\n'))}</pre><h2>完整结果</h2><pre>${esc(JSON.stringify(result,null,2))}</pre>`;return {data:html,type:'text/html; charset=utf-8',name:'optimization-report.html'};}
 if(['model','draft','dh','adopt'].includes(kind)){if(!/^[a-f0-9]{16}$/.test(candidate??'')||!result.verified.some(row=>row.id===candidate&&row.verified))throw error('只能选择通过精查的候选');const entry=result.models[candidate];if(!entry)throw error('候选模型不存在');return {data:JSON.stringify(kind==='adopt'?{...entry,source_sha256:result.source_sha256}:entry[kind],null,2),type:'application/json',name:'optimized-'+kind+'.json'};}
 throw error('下载类型不存在','NOT_FOUND');
}
