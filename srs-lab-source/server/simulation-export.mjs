import {execFile} from 'node:child_process';
import {mkdtemp,readFile,readdir,rm,writeFile} from 'node:fs/promises';
import {homedir,tmpdir} from 'node:os';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {promisify} from 'node:util';
import {invalid} from '../../shared/contracts/validate.mjs';
import {hash} from '../../arm-kinematics-dynamics/scripts/lib/analyze.mjs';

import {registerSceneModel} from './scene-storage.mjs';
import {executeSkill} from './execution-adapter.mjs';

const execute=promisify(execFile);
const skillDir=fileURLToPath(new URL('../../arm-sim-model-generator/',import.meta.url));
export {simulationInput} from '../../shared/model/simulation-input.mjs';
import {simulationInput} from '../../shared/model/simulation-input.mjs';

function pythonCandidates(){
  const windows=process.platform==='win32';
  const executable=windows?'python.exe':'python3';
  const local=path.resolve(skillDir,'..','.venv-arm-sim',windows?'Scripts':'bin',executable);
  const bundled=path.join(process.env.XDG_CACHE_HOME||path.join(homedir(),'.cache'),
    'codex-runtimes','codex-primary-runtime','dependencies','python',windows?'':'bin',executable);
  return [
    ['configured','服务器指定的 Python',process.env.ARM_SIM_PYTHON],
    ['scene','项目仿真环境 (.runtime/scene-python)',path.resolve(skillDir,'..','.runtime','scene-python',windows?'Scripts':'bin',executable)],
    ['project','项目虚拟环境 (.venv-arm-sim)',local],
    ['system','系统 Python',executable],
    ['bundled','Codex 自带 Python',bundled],
  ].filter(([, , command])=>command);
}

const dependencyProbe=`
import json, sys
result = dict(python=sys.version.split()[0], numpy=None, usd=False, mujoco=False, ready=False)
try:
    import numpy
    from numpy.lib import NumpyVersion
    result['numpy'] = numpy.__version__
    result['ready'] = sys.version_info >= (3, 10) and NumpyVersion("1.24.0") <= NumpyVersion(numpy.__version__) < "3.0.0"
except Exception:
    pass
if result['ready']:
    try:
        from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, Gf, Sdf
        result['usd'] = True
    except Exception:
        pass
    try:
        import mujoco
        result['mujoco'] = True
    except Exception:
        pass
print(json.dumps(result))
`;

async function probePython(command){
  try{
    const {stdout}=await execute(command,['-c',dependencyProbe],{cwd:skillDir,timeout:10000,maxBuffer:64*1024});
    return JSON.parse(stdout);
  }catch{
    return {python:null,numpy:null,usd:false,mujoco:false,ready:false};
  }
}

let pendingEnvironmentCheck;
export async function simulationEnvironments(){
  if(!pendingEnvironmentCheck){
    pendingEnvironmentCheck=Promise.all(pythonCandidates().map(async ([id,label,command])=>({
      id,label,...await probePython(command),
    }))).finally(()=>{pendingEnvironmentCheck=undefined;});
  }
  return pendingEnvironmentCheck;
}

async function simulationPython(selection,targets,runtime){
  const candidates=new Map(pythonCandidates().map(([id,,command])=>[id,command]));
  if(selection!=='auto'&&!candidates.has(selection)){
    invalid('python_environment','请选择服务器提供的 Python 环境。');
  }
  const environments=(await simulationEnvironments()).filter(environment=>environment.ready);
  const needsUsd=targets.includes('isaac');
  const needsMujoco=targets.includes('mujoco')&&runtime;
  const selected=selection==='auto'
    ?environments.find(environment=>(!needsUsd||environment.usd)&&(!needsMujoco||environment.mujoco))
      ??(needsMujoco?environments.find(environment=>environment.mujoco):undefined)
      ??(needsUsd?environments.find(environment=>environment.usd):undefined)??environments[0]
    :environments.find(environment=>environment.id===selection);
  if(!selected){
    invalid('python_environment','所选环境缺少 Python ≥3.10 或兼容的 NumPy。请由服务器管理员配置 ARM_SIM_PYTHON 并安装依赖。');
  }
  if(needsUsd&&!selected.usd&&targets.length===1){
    invalid('python_environment','所选环境无法加载 pxr。请安装 usd-core 或选择支持 USD 的 Python 环境。');
  }
  if(needsMujoco&&!selected.mujoco)invalid('python_environment','MuJoCo 模型必须执行运行检查；请在服务器配置的 Python 中安装 mujoco，不能跳过检查导出。');
  return candidates.get(selected.id);
}

export async function exportSimulation(request,{signal}={}){
  const input=simulationInput(request);
  const runtime=input.export.targets.includes('mujoco')||process.env.ARM_SIM_RUNTIME_CHECKS==='true';
  const python=await simulationPython(process.env.ARM_SIM_PYTHON?'configured':'auto',input.export.targets,runtime);
  const work=await mkdtemp(path.join(tmpdir(),'arm-sim-web-'));
  try{
    const source=path.join(work,'input.json'),output=path.join(work,'output');
    await writeFile(source,JSON.stringify(input));
    const repairLimit=Number(process.env.ARM_SIM_MAX_REPAIRS??6);
    if(!Number.isInteger(repairLimit)||repairLimit<0||repairLimit>8)invalid('server','ARM_SIM_MAX_REPAIRS 必须为 0–8');
    const args=['scripts/generate.py','generate-checked','--input',source,'--output',output,'--max-repairs',String(repairLimit)];
    if(runtime)args.push('--runtime');
    try{
      await executeSkill({operation:'simulation.generate',skill:'arm-sim-model-generator',command:python,args,
        cwd:skillDir,inputPath:source,outputPath:output,timeoutMs:600000,signal});
    }catch(error){
      if(signal?.aborted)throw signal.reason;
      if(String(error.message).startsWith('AGENT_'))throw error;
      if(error.code==='ENOENT'||String(error.stderr).includes("No module named 'numpy'")){
        throw Error('仿真服务需要 Python 和 NumPy。请配置 ARM_SIM_PYTHON，并安装 Skill 的 requirements.txt。');
      }
      if(error.killed||error.message==='SKILL_TIMEOUT')throw Error('生成超时，请由服务器管理员调整计算配置。');
      // A failed target can coexist with a successful export in the same run.
      if(!error.stdout)throw Error('仿真生成进程未返回结果。');
    }
    const attempt=JSON.parse(await readFile(path.join(output,'latest_attempt.json'),'utf8'));
    const targets=attempt.targets??{};
    if(!Object.values(targets).some(item=>item.generated)){
      invalid('export',attempt.error??Object.entries(targets).map(([key,item])=>key+' '+(item.error??item.reason??item.status)).join('；'));
    }
    const run=attempt.run_directory;
    let acceptance;
    try{acceptance=JSON.parse(await readFile(path.join(run,'report/export_acceptance.json'),'utf8'));}catch{acceptance={outcome:'rejected',scene_ready:false,accepted_targets:[],stop_reason:'acceptance_report_missing'};}
    const archive=path.join(work,'model.zip');
    const entries=await readdir(run);
    await execute(python,['-m','zipfile','-c',archive,...entries],{cwd:run,timeout:60000});
    const sceneModel=targets.mujoco?.generated?await registerSceneModel(run,{name:request.design_model.name}):null;
    const accepted=acceptance.outcome==='accepted'&&acceptance.inventory_passed===true&&acceptance.accepted_targets?.length>0&&(!input.export.targets.includes('mujoco')||acceptance.scene_ready===true&&sceneModel?.simulation_ready===true);
    const packageStatus=!accepted?'diagnostic':acceptance.all_requested_targets_passed?'generated':'partial';
    return {
      sceneModel,archive:await readFile(archive),
      packageStatus,acceptance,
      filename:input.model.name.toLowerCase()+(packageStatus==='diagnostic'?'-diagnostic.zip':'-simulation.zip'),
      targets:Object.fromEntries(Object.entries(targets).map(([key,item])=>[key,item.status])),
    };
  }finally{
    await rm(work,{recursive:true,force:true});
  }
}
