import http from 'node:http';
import {createReadStream} from 'node:fs';
import {stat} from 'node:fs/promises';
import { mkdtemp, writeFile, readFile, rm } from 'node:fs/promises';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { tmpdir } from 'node:os';
import path from 'node:path';
import { randomUUID, createHash } from 'node:crypto';
import { exportSimulation, simulationEnvironments } from './simulation-export.mjs';
import { executeSkill, executionConfiguration, AGENT_PROTOCOL } from './execution-adapter.mjs';
import {sceneStatus,listSceneModels,createScenePlan,sceneJobSnapshot,runSceneJob,cancelSceneJob,sceneArtifact,sceneArchive,refreshSceneExports} from './scene-simulation.mjs';
import {generatedModelList,generatedModelViewer,generatedModelReport,generatedModelReportPage} from './generated-models.mjs';
import {selectionStatus,selectConfiguration} from './configuration-selection.mjs';
import {startOptimization,optimizationJob,cancelOptimization,optimizationDownload,optimizationInput} from './parameter-optimization.mjs';
import { prepareRequests } from './module-specs.mjs';
import { combineResults } from '../dist/module-specifications.mjs';
import { hash } from '../../arm-kinematics-dynamics/scripts/lib/analyze.mjs';
import { parseRequestText as parseStaticsText } from '../../arm-statics-parametric/scripts/lib/input-text.mjs';

const MODEL_EXAMPLES = new Map([
  ['/model-examples/fr3.json', 'franka-fr3.json'],
  ['/model-examples/worksheet.json', 'seven-axis.json'],
  ['/model-examples/design-right-arm.json', 'design-right-arm.json'],
  ['/model-examples/seven-axis-sim.json', 'seven-axis-sim.json'],
  ['/model-examples/franka-fr3.json', 'franka-fr3-flange-preset.json'],
]);
const PORT = Number(process.env.PORT || 8787);
const WEB_DIR = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../dist');
const SKILL_DIR = process.env.STATICS_SKILL_DIR;
const BUNDLED_STATICS_DIR=path.resolve(WEB_DIR,'../../arm-statics-parametric');
const WORKSPACE_DIR = process.env.WORKSPACE_SKILL_DIR || path.resolve(WEB_DIR,'../../arm-workspace-parametric');
const MOTION_DIR=process.env.MOTION_SKILL_DIR||path.resolve(WEB_DIR,'../../arm-kinematics-dynamics');
let motionActive=0;
let workspaceActive=0;
let moduleSpecsActive=false;
let simulationActive=false;
let selectionActive=false;
const MAX_INPUT_BYTES = 2 * 1024 * 1024;
const TIMEOUT_MS = Number(process.env.STATICS_TIMEOUT_MS || 120000);
const CORS_ORIGIN = process.env.WEB_ORIGIN || ''; // empty: same origin only

function respond(res, status, value, requestId) {
  res.writeHead(status, {
    'content-type': 'application/json; charset=utf-8',
    'cache-control': 'no-store', 'x-request-id': requestId,
    ...(CORS_ORIGIN ? {'access-control-allow-origin': CORS_ORIGIN, 'vary': 'Origin'} : {})
  });
  res.end(JSON.stringify(value));
}
function readBody(req) {
  return new Promise((resolve, reject) => {
    let text = '', bytes = 0;
    req.on('data', b => { bytes += b.length; if (bytes > MAX_INPUT_BYTES) { reject(new Error('INPUT_TOO_LARGE')); req.destroy(); } else text += b; });
    req.on('end', () => resolve(text)); req.on('error', reject);
  });
}
function execute(skillDir, input, output, reportDir, timeoutMs=TIMEOUT_MS, signal) {
  const args=['scripts/run.mjs','--input',input,'--output',output];
  if(reportDir)args.push('--report-dir',reportDir);
  return executeSkill({operation:'analysis',skill:path.basename(skillDir),command:process.execPath,
    args,cwd:skillDir,inputPath:input,outputPath:output,timeoutMs,signal});
}
// Fail at startup for an invalid adapter configuration rather than during a user task.
executionConfiguration();
const server = http.createServer(async (req, res) => {
  const requestId = randomUUID(), url = new URL(req.url, `http://${req.headers.host || 'localhost'}`);
  if (req.method === 'GET' && !url.pathname.startsWith('/api/')) {
    const demo = /^\/demo-assets\/(worksheet|fr3)\/(model\.json|sorting\.json|validation\.json|preview\.png|result\.json|live\.json)$/.exec(url.pathname);
    if(demo){
      const results = process.env.ARM_DEMO_RESULTS || path.resolve(WEB_DIR,'../../../armDesignTool-runs/dual-defaults');
      try {
        const data = await readFile(path.join(results,'viewer',demo[1],demo[2]));
        res.writeHead(200,{'content-type':demo[2].endsWith('.png')?'image/png':'application/json; charset=utf-8','cache-control':'no-store','x-content-type-options':'nosniff'});
        res.end(data);
      } catch {respond(res,404,{ok:false,error:'DEMO_RESULT_UNAVAILABLE'},requestId);}
      return;
    }
    // Fixed allowlist; load the same bundled geometry version as the selected workspace Skill.
    const configurationAssets=new Set(['/shared/model/configuration.mjs','/shared/model/design-model.mjs','/shared/contracts/schemas.mjs','/shared/contracts/validate.mjs']);
    if(configurationAssets.has(url.pathname)){
      try{const data=await readFile(path.resolve(WEB_DIR,'../..','.'+url.pathname));res.writeHead(200,{'content-type':'text/javascript; charset=utf-8','cache-control':'no-store','x-content-type-options':'nosniff'});res.end(data);}catch{respond(res,503,{ok:false,error:'CONFIGURATION_TEMPLATES_UNAVAILABLE'},requestId);}return;
    }
    if(url.pathname==='/shared/kinematics/serial.mjs'){
      try{const data=await readFile(path.resolve(WORKSPACE_DIR,'../shared/kinematics/serial.mjs'));res.writeHead(200,{'content-type':'text/javascript; charset=utf-8','cache-control':'no-store','x-content-type-options':'nosniff'});res.end(data);}catch{respond(res,503,{ok:false,error:'SHARED_GEOMETRY_UNAVAILABLE'},requestId);}return;
    }
    if (MODEL_EXAMPLES.has(url.pathname)) {
      try {
        const data = await readFile(path.resolve(WEB_DIR, '../../examples/models', MODEL_EXAMPLES.get(url.pathname)));
        res.writeHead(200, {'content-type':'application/json; charset=utf-8','cache-control':'no-store'});
        res.end(data);
      } catch {
        respond(res,404,{ok:false,error:'MODEL_EXAMPLE_UNAVAILABLE'},requestId);
      }
      return;
    }
    const motionAssets=new Map([['/motion-worksheet.json','assets/examples/worksheet-motion.json'],['/motion-fr3.json','assets/examples/franka-fr3-motion.json'],['/motion-worksheet-dynamics.json','assets/examples/worksheet-dynamics.json'],['/motion-export.mjs','scripts/lib/export.mjs']]);
    if(motionAssets.has(url.pathname)){
      try{const data=await readFile(path.join(MOTION_DIR,motionAssets.get(url.pathname)));res.writeHead(200,{'content-type':url.pathname.endsWith('.mjs')?'text/javascript; charset=utf-8':'application/json; charset=utf-8','cache-control':'no-store'});res.end(data);}catch{respond(res,503,{ok:false,error:'MOTION_ASSET_UNAVAILABLE'},requestId);}return;
    }
    const workspaceAssets=new Map([['/workspace-kinematics.mjs','scripts/lib/kinematics.mjs'],['/workspace-exports.mjs','scripts/lib/exports.mjs'],['/workspace-input-text.mjs','scripts/lib/input-text.mjs'],['/workspace-example.jsonc','assets/examples/worksheet-workspace.jsonc'],['/workspace-reachability.jsonc','assets/examples/worksheet-reachability.jsonc'],['/workspace-classification.jsonc','assets/examples/worksheet-classification.jsonc'],['/workspace-fr3.json','assets/examples/franka-fr3.workspace.json']]);
    workspaceAssets.set('/workspace-voxel-grid.mjs','scripts/lib/voxel-grid.mjs');
    if(workspaceAssets.has(url.pathname)){
      try{const data=await readFile(path.join(WORKSPACE_DIR,workspaceAssets.get(url.pathname)));res.writeHead(200,{'content-type':url.pathname.endsWith('.mjs')?'text/javascript; charset=utf-8':'application/json; charset=utf-8','cache-control':'no-store','x-content-type-options':'nosniff'});res.end(data);}catch{respond(res,503,{ok:false,error:'WORKSPACE_ASSET_UNAVAILABLE'},requestId);}return;
    }
    if(url.pathname === '/skill-input-text.mjs') {
      try {
        const source = await readFile(path.resolve(SKILL_DIR || path.resolve(WEB_DIR,'../../arm-statics-parametric'),'scripts/lib/input-text.mjs'));
        res.writeHead(200,{'content-type':'text/javascript; charset=utf-8','cache-control':'no-store','x-content-type-options':'nosniff'});res.end(source);
      } catch { respond(res,503,{ok:false,error:'SKILL_PARSER_UNAVAILABLE'},requestId); }
      return;
    }
    const whitelist = new Map([['/','index.html'],['/index.html','index.html'],['/app.js','app.js'],['/engine.js','engine.js'],['/scene3d.js','scene3d.js'],['/worksheet-critical-poses.js','worksheet-critical-poses.js'],['/statics-client.mjs','statics-client.mjs'],['/workspace-client.mjs','workspace-client.mjs'],['/workspace-scene.js','workspace-scene.js'],['/motion-page.mjs','motion-page.mjs'],['/motion-client.mjs','motion-client.mjs'],['/style.css','style.css'],['/worksheet-minimal.jsonc','worksheet-minimal.jsonc'],['/worksheet-minimal.json','worksheet-minimal.json']]);
    for(const file of ['result-viewer.mjs','vendor/three/three.module.min.js','vendor/three/OrbitControls.js']){
      whitelist.set('/'+file,file);
    }
    whitelist.set('/module-design-page.mjs','module-design-page.mjs');
    whitelist.set('/configuration-selection-page.mjs','configuration-selection-page.mjs');
    whitelist.set('/configuration-models.mjs','configuration-models.mjs');
    whitelist.set('/parameter-optimization-page.mjs','parameter-optimization-page.mjs');
    whitelist.set('/scene-simulation-page.mjs','scene-simulation-page.mjs');
    whitelist.set('/generated-model-view.mjs','generated-model-view.mjs');
    whitelist.set('/module-specifications.mjs','module-specifications.mjs');
    const filename = whitelist.get(url.pathname);
    if (!filename) { respond(res,404,{ok:false,error:'NOT_FOUND'},requestId); return; }
    try {
      const data = await readFile(path.join(WEB_DIR,filename));
      const type=filename.endsWith('.html')?'text/html; charset=utf-8':filename.endsWith('.css')?'text/css; charset=utf-8':filename.endsWith('.json')?'application/json':filename.endsWith('.jsonc')?'application/jsonc':'text/javascript; charset=utf-8';
      res.writeHead(200,{'content-type':type,'cache-control':'no-store','x-content-type-options':'nosniff'});res.end(data);
    } catch { respond(res,500,{ok:false,error:'WEB_ASSET_ERROR'},requestId); }return;
  }
  if (req.method === 'OPTIONS' && CORS_ORIGIN && ['/api/statics','/api/workspace','/api/motion','/api/module-specs','/api/configuration-selection','/api/scene-simulation/plan'].includes(url.pathname)) {
    res.writeHead(204, {'access-control-allow-origin': CORS_ORIGIN, 'access-control-allow-methods': 'POST, OPTIONS', 'access-control-allow-headers': 'content-type', 'vary': 'Origin'}); res.end(); return;
  }
  if(req.method==='GET'&&url.pathname==='/api/execution'){
    respond(res,200,{mode:executionConfiguration().mode,protocol:AGENT_PROTOCOL,operations:['analysis','simulation.generate','configuration.select','scene.plan','scene.prepare']},requestId);return;
  }
  if(req.method==='GET'&&(url.pathname==='/api/generated-models'||url.pathname.startsWith('/api/generated-models/'))){
    try{
      if(url.pathname==='/api/generated-models'){respond(res,200,{models:await generatedModelList()},requestId);return;}
      const route=/^\/api\/generated-models\/([a-f0-9-]{36})\/(viewer|validation|manifest|acceptance|report)$/.exec(url.pathname);
      if(!route){respond(res,404,{ok:false,error:'MODEL_NOT_FOUND'},requestId);return;}
      if(route[2]==='report'){const html=await generatedModelReportPage(route[1]);res.writeHead(200,{'content-type':'text/html; charset=utf-8','cache-control':'no-store','x-content-type-options':'nosniff','content-security-policy':"default-src 'none'; style-src 'unsafe-inline'; base-uri 'none'; frame-ancestors 'none'"});res.end(html);return;}
      const result=route[2]==='viewer'?await generatedModelViewer(route[1]):await generatedModelReport(route[1],route[2]);
      respond(res,200,result,requestId);
    }catch(error){respond(res,error.code==='ENOENT'?404:500,{ok:false,error:'MODEL_VIEW_FAILED',detail:error.message},requestId);}
    return;
  }
  if(url.pathname.startsWith('/api/parameter-optimization/')){
    try{
      if(req.method==='POST'&&url.pathname==='/api/parameter-optimization/jobs'){
        if((req.headers['content-type']||'').split(';')[0].trim()!=='application/json'){respond(res,415,{ok:false,error:'UNSUPPORTED_MEDIA_TYPE'},requestId);return;}
        let input;try{input=JSON.parse(await readBody(req));}catch{respond(res,400,{ok:false,error:'请输入有效 JSON'},requestId);return;}
        respond(res,202,{ok:true,job:await startOptimization(input)},requestId);return;
      }
      const route=/^\/api\/parameter-optimization\/jobs\/([a-f0-9-]{36})(?:\/(cancel|input|result|csv|report|trajectories|model|draft|dh|adopt))?$/.exec(url.pathname);
      if(!route){respond(res,404,{ok:false,error:'NOT_FOUND'},requestId);return;}
      if(req.method==='POST'&&route[2]==='cancel'){respond(res,200,{ok:true,job:await cancelOptimization(route[1])},requestId);return;}
      if(req.method!=='GET'){respond(res,405,{ok:false,error:'METHOD_NOT_ALLOWED'},requestId);return;}
      if(!route[2]){respond(res,200,{ok:true,job:await optimizationJob(route[1])},requestId);return;}
      if(route[2]==='input'){respond(res,200,{ok:true,input:await optimizationInput(route[1])},requestId);return;}
      const file=await optimizationDownload(route[1],route[2],url.searchParams.get('candidate'));res.writeHead(200,{'content-type':file.type,'content-disposition':`attachment; filename="${file.name}"`,'cache-control':'no-store','x-content-type-options':'nosniff'});res.end(file.data);return;
    }catch(error){respond(res,error.code==='BUSY'?409:error.code==='NOT_FOUND'?404:error.code==='INVALID_INPUT'?422:500,{ok:false,error:error.code??'OPTIMIZATION_FAILED',detail:error.message},requestId);return;}
  }
  if(url.pathname.startsWith('/api/scene-simulation/')){
    try{
      if(req.method==='GET'&&url.pathname==='/api/scene-simulation/health'){respond(res,200,await sceneStatus(),requestId);return;}
      if(req.method==='GET'&&url.pathname==='/api/scene-simulation/models'){respond(res,200,{models:await listSceneModels()},requestId);return;}
      const route=/^\/api\/scene-simulation\/jobs\/([a-f0-9-]{36})(?:\/(run|cancel|artifact|archive|exports))?$/.exec(url.pathname);
      if(req.method==='GET'&&route){
        if(!route[2]){respond(res,200,{ok:true,job:await sceneJobSnapshot(route[1])},requestId);return;}
        if(['artifact','archive'].includes(route[2])){
          const file=route[2]==='archive'?await sceneArchive(route[1]):await sceneArtifact(route[1],url.searchParams.get('path'));
          const info=await stat(file);if(!info.isFile())throw Error('Not a file');
          const extension=path.extname(file),inline=route[2]==='artifact'&&['.json','.png'].includes(extension);
          res.writeHead(200,{'content-type':inline?(extension==='.png'?'image/png':'application/json; charset=utf-8'):route[2]==='archive'?'application/zip':'application/octet-stream',
            'content-length':info.size,'cache-control':'no-store','x-content-type-options':'nosniff','content-security-policy':"default-src 'none'; sandbox",
            ...(!inline?{'content-disposition':`attachment; filename="${path.basename(file).replace(/[^a-zA-Z0-9_.-]/g,'_')}"`}:{})});
          const stream=createReadStream(file);stream.on('error',()=>res.destroy());res.on('close',()=>stream.destroy());stream.pipe(res);return;
        }
      }
      if(req.method==='POST'&&(url.pathname==='/api/scene-simulation/plan'||route&&['run','cancel','exports'].includes(route[2]))){
        if((req.headers['content-type']||'').split(';')[0].trim()!=='application/json'){respond(res,415,{ok:false,error:'UNSUPPORTED_MEDIA_TYPE'},requestId);return;}
        let input;try{input=JSON.parse(await readBody(req));}catch{respond(res,400,{ok:false,error:'INVALID_JSON'},requestId);return;}
        const job=url.pathname==='/api/scene-simulation/plan'?await createScenePlan(input):route[2]==='run'?await runSceneJob(route[1],input):route[2]==='exports'?await refreshSceneExports(route[1]):await cancelSceneJob(route[1]);
        respond(res,route?.[2]==='exports'?200:202,{ok:true,job},requestId);return;
      }
      respond(res,404,{ok:false,error:'SCENE_ROUTE_NOT_FOUND'},requestId);
    }catch(error){if(!res.headersSent)respond(res,error.code==='NOT_FOUND'?404:error.code==='BUSY'||error.code==='AGENT_NOT_CONFIGURED'?503:error.code==='INVALID_INPUT'?422:500,{ok:false,error:error.code??'SCENE_REQUEST_FAILED',detail:error.message},requestId);else res.destroy();}
    return;
  }
  if(req.method==='GET'&&url.pathname==='/api/configuration-selection/health'){
    respond(res,200,await selectionStatus(),requestId);return;
  }
  if(req.method==='POST'&&url.pathname==='/api/configuration-selection'){
    if((req.headers['content-type']||'').split(';')[0].trim()!=='application/json'){
      respond(res,415,{ok:false,error:'UNSUPPORTED_MEDIA_TYPE'},requestId);return;
    }
    if(selectionActive){respond(res,503,{ok:false,error:'SELECTION_BUSY',detail:'已有构型选择任务正在执行，请稍后重试。'},requestId);return;}
    selectionActive=true;
    const controller=new AbortController();
    res.once('close',()=>{if(!res.writableEnded)controller.abort();});
    try{
      let input;
      try{input=JSON.parse(await readBody(req));}catch{respond(res,400,{ok:false,error:'INVALID_JSON',detail:'请输入有效 JSON'},requestId);return;}
      const data=await selectConfiguration(input,{signal:controller.signal});
      if(!res.destroyed)respond(res,200,data,requestId);
    }catch(error){
      const status=error.code==='INVALID_INPUT'||error.inputDetail?422:error.code==='AGENT_NOT_CONFIGURED'?503:error.message==='SKILL_TIMEOUT'?504:502;
      if(!res.destroyed)respond(res,status,{ok:false,error:error.code??'SELECTION_FAILED',detail:error.inputDetail??error.message},requestId);
    }finally{selectionActive=false;}
    return;
  }
  if(req.method==='GET'&&url.pathname==='/api/simulation-environments'){
    const environments=await simulationEnvironments();
    respond(res,200,{environments},requestId);
    return;
  }
  if(req.method==='POST'&&url.pathname==='/api/simulation-export'){
    if((req.headers['content-type']||'').split(';')[0].trim()!=='application/json'){
      respond(res,415,{ok:false,error:'UNSUPPORTED_MEDIA_TYPE'},requestId);return;
    }
    if(simulationActive){
      respond(res,503,{ok:false,error:'已有仿真模型生成任务在运行'},requestId);return;
    }
    simulationActive=true;
    try{
      let input;
      try{input=JSON.parse(await readBody(req));}catch{respond(res,400,{ok:false,error:'请输入有效 JSON'},requestId);return;}
      if(!input||typeof input!=='object'||Array.isArray(input)){
        respond(res,400,{ok:false,error:'请输入有效的生成请求'},requestId);return;
      }
      const controller=new AbortController();
      res.once('close',()=>{if(!res.writableEnded)controller.abort();});
      const result=await exportSimulation(input,{signal:controller.signal});
      if(res.destroyed)return;
      res.writeHead(200,{
        'content-type':'application/zip',
        'content-disposition':`attachment; filename="${result.filename}"`,
        'content-length':result.archive.length,
        'cache-control':'no-store',
        'x-simulation-targets':JSON.stringify(result.targets),
        'x-model-package-status':result.packageStatus,
        'x-model-repair-attempts':String(Math.max(0,(result.acceptance?.attempts?.length??1)-1)),
        'x-model-acceptance-stop':result.acceptance?.stop_reason??'unknown',
        'x-scene-model-ready':String(result.sceneModel?.simulation_ready??false),
        ...(result.sceneModel?{'x-model-validation-url':'/api/generated-models/'+result.sceneModel.id+'/validation'}:{}),
        ...(result.sceneModel?{'x-scene-model-id':result.sceneModel.id}:{}),
      });
      res.end(result.archive);
    }catch(error){
      if(!res.destroyed)respond(res,error.code==='INVALID_INPUT'?422:500,{ok:false,error:'SIMULATION_EXPORT_FAILED',detail:error.inputDetail??error.message},requestId);
    }finally{simulationActive=false;}
    return;
  }
  if(req.method==='POST'&&url.pathname==='/api/module-specs'){
    if((req.headers['content-type']||'').split(';')[0].trim()!=='application/json'){
      respond(res,415,{ok:false,error:'UNSUPPORTED_MEDIA_TYPE'},requestId);return;
    }
    if(moduleSpecsActive){respond(res,503,{ok:false,error:'已有规格表任务在运行'},requestId);return;}
    moduleSpecsActive=true;
    const controller=new AbortController();
    res.once('close',()=>{if(!res.writableEnded)controller.abort();});
    let workDir,stage='model';
    try{
      let input;
      try{input=JSON.parse(await readBody(req));}catch{respond(res,400,{ok:false,error:'请输入有效 JSON'},requestId);return;}
      const requests=prepareRequests(input?.design_model);
      if(input.motion_request){
        const motion=input.motion_request;
        // Keep the canonical shared model; only carry over the active motion conditions.
        for(const key of ['trajectory','motion_limits','singularity']){
          if(Object.hasOwn(motion,key))requests.motion[key]=motion[key];
        }
        requests.motion.dynamics={...requests.motion.dynamics,...motion.dynamics,enabled:true};
      }
      const modelHash=hash(requests.motion.design_model);
      if(input.prepare_only===true){respond(res,200,{ok:true,requests,modelHash},requestId);return;}
      workDir=await mkdtemp(path.join(tmpdir(),'arm-module-specs-'));
      const results={},execution={};
      const directories={statics:SKILL_DIR||BUNDLED_STATICS_DIR,workspace:WORKSPACE_DIR,motion:MOTION_DIR};
      for(const [skill,directory] of Object.entries(directories)){
        stage=skill;
        const inputFile=path.join(workDir,skill+'-request.json');
        const outputFile=path.join(workDir,skill+'-result.json');
        await writeFile(inputFile,JSON.stringify(requests[skill]));
        const started=Date.now();
        await execute(directory,inputFile,outputFile,undefined,TIMEOUT_MS,controller.signal);
        results[skill]=JSON.parse(await readFile(outputFile,'utf8'));
        execution[skill]={request_id:requestId,executed_at:new Date().toISOString(),elapsed_ms:Date.now()-started,
          execution_mode:'skill_cli',input_sha256:results[skill].input_sha256,engine_version:results[skill].engine_version};
      }
      stage='specifications';
      const specifications=combineResults(requests.motion.design_model,modelHash,results);
      respond(res,200,{ok:true,requests,modelHash,results,execution,specifications},requestId);
    }catch(error){
      if(!controller.signal.aborted)respond(res,error.code==='INVALID_INPUT'||error.inputDetail?422:502,
        {ok:false,error:'MODULE_SPECS_FAILED',stage,detail:error.inputDetail??error.message},requestId);
    }finally{
      moduleSpecsActive=false;
      if(workDir)await rm(workDir,{recursive:true,force:true}).catch(()=>{});
    }
    return;
  }
  if(req.method==='GET'&&url.pathname==='/api/motion/health'){
    let configured=false;try{await readFile(path.join(MOTION_DIR,'scripts/run.mjs'));configured=true;}catch{}
    respond(res,configured?200:503,{ok:configured,activeJobs:motionActive,maxConcurrentJobs:2},requestId);return;
  }
  if(req.method==='POST'&&url.pathname==='/api/motion'){
    if((req.headers['content-type']||'').split(';')[0].trim()!=='application/json'){respond(res,415,{ok:false,error:'UNSUPPORTED_MEDIA_TYPE'},requestId);return;}
    if(motionActive>=2){respond(res,503,{ok:false,error:'MOTION_BUSY'},requestId);return;}
    motionActive++;let workDir;const controller=new AbortController();res.once('close',()=>{if(!res.writableEnded)controller.abort();});
    try{
      const raw=await readBody(req);if(!raw.trim())throw Error('EMPTY_INPUT');
      workDir=await mkdtemp(path.join(tmpdir(),'arm-motion-'));const input=path.join(workDir,'request.json'),output=path.join(workDir,'result.json');await writeFile(input,raw);const start=Date.now();
      await execute(MOTION_DIR,input,output,undefined,120000,controller.signal);
      const result=JSON.parse(await readFile(output,'utf8'));
      const valid=result.schema_name==='arm-motion-result'&&Array.isArray(result.samples)
        ||result.schema_name==='arm-random-motion-result'&&Array.isArray(result.trajectories);
      if(!valid||!result.summary)throw Error('INVALID_MOTION_OUTPUT');
      respond(res,200,{ok:true,result,execution:{execution_mode:'skill_cli',skill_name:'arm-kinematics-dynamics',engine_version:result.engine_version,request_id:requestId,elapsed_ms:Date.now()-start,input_sha256:result.input_sha256}},requestId);
    }catch(e){if(!controller.signal.aborted)respond(res,e.inputDetail?422:e.message==='EMPTY_INPUT'?400:502,{ok:false,error:e.inputDetail?'INVALID_INPUT':'MOTION_EXECUTION_FAILED',detail:e.inputDetail??e.message,request_id:requestId},requestId);}
    finally{motionActive--;if(workDir)await rm(workDir,{recursive:true,force:true}).catch(()=>{});}return;
  }
  if(req.method==='GET'&&url.pathname==='/api/workspace/health'){
    let configured=false;try{await readFile(path.join(WORKSPACE_DIR,'scripts/run.mjs'));configured=true;}catch{}
    respond(res,configured?200:503,{ok:configured,skillConfigured:configured,activeJobs:workspaceActive,maxConcurrentJobs:2},requestId);return;
  }
  if(req.method==='POST'&&url.pathname==='/api/workspace'){
    const type=(req.headers['content-type']||'').split(';')[0].trim();
    if(!['application/json','application/jsonc'].includes(type)){respond(res,415,{ok:false,error:'UNSUPPORTED_MEDIA_TYPE'},requestId);return;}
    if(workspaceActive>=2){respond(res,503,{ok:false,error:'WORKSPACE_BUSY',detail:'已有两个工作空间任务在运行。请等待完成，或在运行任务的页面点击「取消计算」。',request_id:requestId},requestId);return;}
    const controller=new AbortController(),signal=controller.signal;
    res.once('close',()=>{if(!res.writableEnded)controller.abort();});
    workspaceActive++;let workDir;
    try{
      const raw=await readBody(req);if(!raw.trim())throw Error('EMPTY_INPUT');
      let mode;
      try{
        const parserURL=pathToFileURL(path.join(WORKSPACE_DIR,'scripts/lib/input-text.mjs'));
        const {parseRequestText}=await import(parserURL.href);
        const parsed=parseRequestText(raw);
        mode=parsed?.schema_name==='arm-analysis-request'?parsed.options?.mode:parsed?.mode;
      }catch{/* Let the CLI report input or configuration errors. */}
      workDir=await mkdtemp(path.join(tmpdir(),'arm-workspace-'));
      const input=path.join(workDir,'request.jsonc'),output=path.join(workDir,'workspace_result.json');
      await writeFile(input,raw,'utf8');const start=Date.now();
      const timeout=mode==='dexterity_voxels'?null:Number(process.env.WORKSPACE_TIMEOUT_MS||295000);
      await execute(WORKSPACE_DIR,input,output,workDir,timeout,signal);
      const result=JSON.parse(await readFile(output,'utf8'));
      if(!Array.isArray(result.points)||!Array.isArray(result.joint_names)||!result.summary||!result.normalized_input?.model)throw Error('INVALID_SKILL_OUTPUT');
      const execution={request_id:requestId,executed_at:new Date().toISOString(),elapsed_ms:Date.now()-start,execution_mode:'skill_cli',skill_name:'arm-workspace-parametric',skill_entrypoint:'scripts/run.mjs',engine_version:result.engine_version,input_sha256:result.input_sha256,raw_input_sha256:createHash('sha256').update(raw).digest('hex')};
      respond(res,200,{ok:true,result,execution},requestId);
    }catch(e){if(!signal.aborted){const isInput=['EMPTY_INPUT','INPUT_TOO_LARGE'].includes(e.message);respond(res,isInput?400:e.message==='SKILL_TIMEOUT'?504:502,{ok:false,error:isInput?e.message:e.message==='SKILL_TIMEOUT'?'WORKSPACE_TIMEOUT':'WORKSPACE_EXECUTION_FAILED',detail:e.inputDetail,request_id:requestId},requestId);console.error(JSON.stringify({event:'workspace_error',request_id:requestId,message:String(e.message).slice(0,500)}));}}
    finally{workspaceActive--;if(workDir)await rm(workDir,{recursive:true,force:true}).catch(()=>{});}
    return;
  }
  if (req.method === 'GET' && url.pathname === '/api/statics/health') {
    respond(res, SKILL_DIR ? 200 : 503, {ok: Boolean(SKILL_DIR), skillConfigured: Boolean(SKILL_DIR)}, requestId); return;
  }
  if (req.method !== 'POST' || url.pathname !== '/api/statics') { respond(res,404,{ok:false,error:'NOT_FOUND'},requestId); return; }
  const type = (req.headers['content-type'] || '').split(';')[0].trim();
  if (!['application/json','application/jsonc'].includes(type)) { respond(res,415,{ok:false,error:'UNSUPPORTED_MEDIA_TYPE'},requestId); return; }
  let workDir;
  try {
    const raw = await readBody(req);
    if (!raw.trim()) throw new Error('EMPTY_INPUT');
    let directory=SKILL_DIR;
    if(!directory){
      try{if(parseStaticsText(raw)?.schema_name==='arm-analysis-request')directory=BUNDLED_STATICS_DIR;}catch{}
    }
    if(!directory){respond(res,503,{ok:false,error:'SKILL_NOT_CONFIGURED'},requestId);return;}
    workDir = await mkdtemp(path.join(tmpdir(), 'arm-statics-'));
    const input = path.join(workDir, type === 'application/jsonc' ? 'request.jsonc' : 'request.json');
    const output = path.join(workDir, 'statics_result.json');
    await writeFile(input, raw, 'utf8');
    const start = Date.now();
    await execute(directory, input, output, workDir);
    const result = JSON.parse(await readFile(output, 'utf8'));
    if (!Array.isArray(result.summary) || !Array.isArray(result.joint_names)) throw new Error('INVALID_SKILL_OUTPUT');
    const meta = {
      request_id: requestId, executed_at: new Date().toISOString(), elapsed_ms: Date.now()-start,
      execution_mode: 'skill_cli', skill_entrypoint: 'scripts/run.mjs',
      raw_input_sha256: createHash('sha256').update(raw).digest('hex'),
      engine_version: result.engine_version ?? null, input_sha256: result.input_sha256 ?? null
    };
    console.info(JSON.stringify({event:'skill_finished',...meta}));
    respond(res,200,{ok:true,result,execution:meta},requestId);
  } catch(e) {
    console.error(JSON.stringify({event:'skill_error',request_id:requestId,message:String(e.message).slice(0,500)}));
    const isInputError = ['EMPTY_INPUT','INPUT_TOO_LARGE'].includes(e.message);
    respond(res,isInputError ? 400 : 502,{ok:false,error:isInputError ? e.message : 'SKILL_EXECUTION_FAILED',request_id:requestId},requestId);
  } finally { if (workDir) await rm(workDir,{recursive:true,force:true}).catch(()=>{}); }
});
server.listen(PORT, process.env.ARM_WEB_HOST || undefined, () => console.log(`Skill bridge listening on ${PORT}; configured=${Boolean(SKILL_DIR)}`));
