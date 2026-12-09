import {combineResults} from './module-specifications.mjs';
import {CONFIGURATION_TEMPLATES,createConfigurationDraft,fillConceptParameters,buildConfigurationModel,draftNeedsGeneration,validateDesignModel,validateConfigurationDraft} from './configuration-models.mjs';
const $=id=>document.getElementById(id);
const esc=value=>String(value).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const card=(title,body)=>`<section class="card"><div class="card-head"><h2>${title}</h2></div><div class="card-body">${body}</div></section>`;
const fixed2=value=>Number(value).toFixed(2);
const zero=[0,0,0];
const state={model:null,edits:{},busy:false,message:'请先确认构型，或主动选择示例/导入模型。',spec:null,applied:null,analysisActive:false,draft:null,history:[],storageWarning:''};
const toDeg=value=>value*180/Math.PI;
const toRad=value=>value*Math.PI/180;
const mm=values=>values.map(value=>value*1000);
const meters=values=>values.map(value=>value/1000);
const skillLabels={statics:'静力学校核',workspace:'可达空间',motion:'运动学与动力学'};
const examples=[
  ['worksheet','选型表七轴单臂'],
  ['fr3','Franka FR3'],
  ['design-right-arm','双臂设计方案 CAD 右臂'],
  ['seven-axis-sim','七轴仿真输入'],
  ['franka-fr3','Franka FR3 法兰质量预设'],
];
const simulationFormats={urdf:'URDF',ros1:'ROS1 / RViz',mujoco:'MuJoCo MJCF',isaac:'Isaac Sim USD'};
const simulationStatus={generated:'已生成',static_checked:'静态检查通过',runtime_validated:'运行时检查通过',pending:'待补齐或验证',failed:'失败'};
const simulation={busy:false,message:'',robotName:'robot_arm',targets:Object.keys(simulationFormats),limits:new Map(),density:2000,reportUrl:'',diagnostic:null};
let hooks;
let initialized=false,boundOnce=false;
const projectKey='arm-design-project-v1';
const exportModelName=model=>model?.configuration?'arm_'+model.configuration.template_id+'_v'+model.configuration.revision:'robot_arm';
function checkProject(saved){
 if(!saved||typeof saved!=='object')throw Error('项目草稿格式无效');
 if(saved.model)validateDesignModel(saved.model);
 if(saved.draft)validateConfigurationDraft(saved.draft);
 if(saved.model&&saved.draft&&(saved.model.configuration?.decision_id!==saved.draft.id||saved.model.configuration?.template_id!==saved.draft.template_id||saved.model.configuration?.joint_sequence!==saved.draft.joint_sequence))throw Error('项目模型与构型草稿不匹配，不能混用。');
 if(saved.edits&&(typeof saved.edits!=='object'||Array.isArray(saved.edits)||Object.entries(saved.edits).some(([key,v])=>typeof v!=='string'&&!(key.endsWith('-removed')&&v===true))))throw Error('草稿编辑值格式无效');
 if(saved.baseRows&&(!Array.isArray(saved.baseRows)||saved.baseRows.some(c=>!c||typeof c!=='object'||Array.isArray(c))))throw Error('基座草稿格式无效');
 if(saved.history!==undefined){if(!Array.isArray(saved.history))throw Error('历史草稿格式无效');for(const h of saved.history){if(!h||typeof h.id!=='string'||typeof h.at!=='string'||typeof h.label!=='string')throw Error('历史版本格式无效');checkProject({model:h.model,draft:h.draft,edits:h.edits,baseRows:h.baseRows});}}
}
function initialize(){
 if(initialized)return;initialized=true;
 try{const saved=JSON.parse(globalThis.localStorage?.getItem(projectKey)??'null');if(!saved||saved.version!==1)return;
  checkProject(saved);
  Object.assign(state,{model:saved.model??null,draft:saved.draft??null,edits:saved.edits??{},baseRows:saved.baseRows??saved.model?.base_components??[],history:Array.isArray(saved.history)?saved.history.slice(0,8):[]});
  simulation.robotName=exportModelName(state.model);
  state.message='已恢复上次模型/草稿；旧分析未自动恢复，请重新应用当前模型。';
 }catch{state.storageWarning='本地保存的模型无法恢复，可导入已下载的模型或草稿。';}
}
function projectRecord(){return {version:1,model:state.model,draft:state.draft,edits:state.edits,baseRows:state.baseRows??[],history:state.history};}
function persist(){try{globalThis.localStorage?.setItem(projectKey,JSON.stringify(projectRecord()));state.storageWarning='';}catch{state.storageWarning='浏览器无法持久保存本次草稿，请下载项目草稿留存。';}}
function archive(reason){
 if(!state.model&&!state.draft)return;
 state.history.unshift({id:Date.now().toString(36)+'-'+Math.random().toString(36).slice(2),at:new Date().toISOString(),reason,label:state.model?.name??state.draft?.candidate_name??'参数草稿',
  model:structuredClone(state.model),draft:structuredClone(state.draft),edits:structuredClone(state.edits),baseRows:structuredClone(state.baseRows??[])});
 state.history=state.history.slice(0,8);
}
function acceptConfiguration(draft){
 initialize();if(state.busy||simulation.busy)throw Error('请等待当前模型计算或导出结束后切换构型。');
 validateConfigurationDraft(draft);
 archive('切换构型');hooks?.clear();state.model=null;state.edits={};state.baseRows=[];state.spec=null;state.applied=null;state.analysisActive=false;state.example='';
 state.draft=structuredClone(draft);simulation.limits.clear();simulation.robotName='arm_'+draft.template_id;
 state.message=draft.template_id==='unsupported'?'已保存机构草稿；当前串联计算暂不支持此拓扑。':'构型已确认，请填写对应尺寸，或主动生成概念初值。';persist();
}
function optimizationSource(){
 initialize();if(!state.draft)throw Error('请先确认一个具体构型，再进行综合参数优化。');
 if(state.draft.template_id==='unsupported')throw Error('当前机构拓扑尚不支持串联参数优化。');
 const model=state.model?buildModel():null,draft=structuredClone(state.draft);
 return {draft,model:structuredClone(model),signature:JSON.stringify({draft,model})};
}
async function adoptOptimization(entry,signature,context={}){
 if(entry.geometry_validation?.status!=='passed'||entry.geometry_validation.fine!==true||entry.geometry_validation.generator_review?.status!=='passed')throw Error('此优化方案缺少生成器几何与临界位姿精查证据，请重新优化后采纳。');
 if(state.busy||simulation.busy)throw Error('请等待当前计算或导出结束后采纳参数。');
 const source=optimizationSource();if(source.signature!==signature)throw Error('当前构型或参数已变化，此优化结果已过期，请重新优化。');
 validateDesignModel(entry.model,{require:'inertial_properties'});validateConfigurationDraft(entry.draft);
 if(entry.draft.id!==source.draft.id||entry.model.configuration?.decision_id!==source.draft.id||entry.model.configuration?.joint_sequence!==source.draft.joint_sequence)throw Error('优化结果与当前构型不匹配。');
 const model=structuredClone(entry.model),draft=structuredClone(entry.draft);
 model.configuration.revision=Math.max(source.model?.configuration?.revision??0,source.draft.revision,model.configuration.revision)+1;
 const origin='综合优化采纳：任务 '+String(context.job_id??'已验证优化结果').slice(0,128)+'；候选 '+String(context.candidate_id??'所选候选').slice(0,128)+'；时间 '+new Date().toISOString();
 model.provenance.assumptions.push(origin);
 state.busy=true;
 try{
  // Prepare and validate every downstream input before replacing the current project.
  const response=await fetch('/api/module-specs',{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify({design_model:model,prepare_only:true})});
  const data=await response.json();if(!response.ok||!data.ok)throw Error('同步失败：'+(data.detail??data.error??'公共模型准备失败'));
  const normalized=data.requests?.motion?.design_model;validateDesignModel(normalized,{require:'inertial_properties'});
  if(!/^[a-f0-9]{64}$/.test(data.modelHash??'')||['statics','workspace'].some(key=>JSON.stringify(data.requests?.[key]?.design_model)!==JSON.stringify(normalized)))throw Error('同步失败：三个 Skill 的公共模型不一致。');
  if(normalized.configuration?.decision_id!==model.configuration.decision_id||normalized.configuration?.revision!==model.configuration.revision)throw Error('同步失败：构型或参数版本不一致。');
  if(optimizationSource().signature!==signature)throw Error('当前参数在同步期间发生变化，未覆盖当前模型，请重新优化。');
  draft.revision=normalized.configuration.revision;draft.generated_parameters=JSON.stringify(draft.parameters);
  archive('采纳综合优化参数');state.draft=draft;loadModel(structuredClone(normalized),{keepDraft:true,keepHistory:true});
  try{hooks.apply(data);}catch(error){hooks.clear();state.applied=null;state.message='优化参数已写入，但 Skill 输入同步失败，请重新应用到所有 Skill。';persist();throw error;}
  state.applied={model:structuredClone(normalized),hash:data.modelHash,results:{}};
  state.message='优化参数已写入规格与模型，并已同步静力学、空间和动力学 Skill 输入。可进入对应页面计算；原版本已归档，仿真模型需重新导出。';persist();
  return {model_sha256:data.modelHash,revision:draft.revision};
 }finally{state.busy=false;}
}
function optimizationSyncText(){return state.applied&&!draftNeedsGeneration(state.draft)&&!Object.keys(state.edits).length?'已同步：静力学、空间分析、动力学输入均使用当前参数。':'当前参数尚未同步或已经修改，请应用到所有 Skill。';}
function optimizationSummaryHTML(){
 if(!state.model||!state.draft||!Object.values(state.draft.parameter_sources??{}).includes('optimization_concept'))return '';
 const fields=CONFIGURATION_TEMPLATES[state.draft.template_id].fields,origin=state.model.provenance.assumptions.find(v=>v.startsWith('综合优化采纳：'));
 return card('当前使用的综合优化参数',`<p>参数已写入当前公共模型，可在下方继续核对与修改。</p><div class="table-scroll"><table><thead><tr><th>尺寸</th><th>当前值 / mm</th><th>来源</th></tr></thead><tbody>${fields.map(f=>`<tr><td>${esc(f.label.replace(' / mm',''))}</td><td>${esc(state.draft.parameters[f.key]??'未知')}</td><td>${state.draft.parameter_sources[f.key]==='optimization_concept'?'综合优化（概念估算）':state.draft.parameter_sources[f.key]==='concept_assumption'?'概念初值':'保留或手动修改'}</td></tr>`).join('')}</tbody></table></div><p id="optimizationSyncState" role="status">${optimizationSyncText()}</p><div class="actions-row"><button class="button primary" id="moduleOptimizationApply" ${state.busy?'disabled':''}>应用当前参数到所有 Skill</button><button class="button primary" data-go="statics">查看静力学</button><button class="button primary" data-go="workspace">查看空间分析</button><button class="button primary" data-go="motion">查看动力学</button></div>${origin?`<details><summary>优化来源记录</summary><p>${esc(origin)}</p></details>`:''}<p>已同步指计算输入已准备；各页面需运行计算后查看新结果。仿真与 3D 实体模型仍需使用当前参数重新导出。</p>`);
}
function generateDraft(estimate){
 if(!state.draft)throw Error('请先确认具体构型。');
 let draft=estimate?fillConceptParameters(state.draft):structuredClone(state.draft);
  const previous=state.model?.configuration?.decision_id===draft.id?buildModel({allowStaleDimensions:true}):null;
  if(previous)draft.revision=Math.max(draft.revision,previous.configuration.revision);
 const model=buildConfigurationModel(draft,{estimateMass:estimate});
  if(previous){
    if(previous.simulation_dimensions)model.simulation_dimensions=structuredClone(previous.simulation_dimensions);
    const fields=previous.configuration.edited_fields??[];
    model.configuration.edited_fields=fields.filter(k=>/mass$|com$|range$/.test(k)||['name','payload','payloadCOM','gravity','mount','baseXYZ'].includes(k));
    if(model.configuration.edited_fields.length)model.configuration.modified_geometry=true;
    if(fields.includes('name'))model.name=previous.name;
    if(previous.payload?.provenance.source==='网页输入')model.payload=structuredClone(previous.payload);
    if(fields.some(k=>['mount','baseXYZ'].includes(k)))model.base_in_world=structuredClone(previous.base_in_world);
    if(fields.includes('gravity'))model.gravity_world_m_s2=[...previous.gravity_world_m_s2];
    for(const [i,joint] of model.joints.entries()){
      const old=previous.joints.find(j=>j.id===joint.id&&j.type===joint.type);
      if(old?.components?.some(c=>c.provenance.source!=='构型草稿概念估算'))joint.components=structuredClone(old.components);
      if(old?.simulation_limits)joint.simulation_limits=structuredClone(old.simulation_limits);
      if(old?.mechanical_limits){
        joint.mechanical_limits=joint.type==='prismatic'?[...joint.limits]:[...old.mechanical_limits];
        joint.limits=[Math.max(old.limits[0],joint.mechanical_limits[0]),Math.min(old.limits[1],joint.mechanical_limits[1])];
        if(joint.limits[0]>=joint.limits[1])throw Error('原工作限位与新机械行程不兼容，请先调整 '+joint.name+' 的尺寸或工作范围。');
      }
      if(joint.type==='revolute'&&previous.configuration.edited_fields?.includes('j'+i+'range'))joint.limits=[...old.limits];
    }
    if(previous.base_components)model.base_components=structuredClone(previous.base_components);
    model.provenance.assumptions.push('同一构型重新生成时保留了明确提供的质量属性、驱动上限及已编辑的旋转限位，需复核与新尺寸的匹配；高级几何由模板重建。');
  }
 archive('重新生成参数模型');draft.revision=model.configuration.revision;draft.generated_parameters=JSON.stringify(draft.parameters);draft.status='model_generated';state.draft=draft;
 loadModel(model,{keepDraft:true,keepHistory:true});state.message=estimate?'已按概念初值生成轴系和估算质量/惯量，请核对后应用。':'关节表已生成；未填写质量的运动体请补填后应用。';persist();
}
function configurationHTML(){
 const draft=state.draft,template=draft?CONFIGURATION_TEMPLATES[draft.template_id]:null;
 const controls=`<div class="actions-row"><button class="button primary" data-go="optimization">综合参数优化</button><button class="button primary" data-go="configuration">从场景进行构型选择</button><label>或手动指定构型<select id="moduleTemplate"><option value="">请选择具体结构</option>${Object.entries(CONFIGURATION_TEMPLATES).map(([id,t])=>`<option value="${id}">${esc(t.label)}</option>`).join('')}</select></label><label>自定义关节顺序<input id="moduleSequence" placeholder="例如 R,R,P,R"></label><button class="button primary" id="moduleCreateDraft">确认结构并创建草稿</button></div><p id="moduleChangePreview">切换构型会归档当前模型/草稿并清空旧计算结果，不迁移不对应的关节质量和惯量。</p>`;
 const history=state.history.length?`<details><summary>历史模型与草稿（最近 ${state.history.length} 版）</summary><select id="moduleHistory">${state.history.map(h=>`<option value="${esc(h.id)}">${esc(h.at+' · '+h.label+' · '+h.reason)}</option>`).join('')}</select><button class="button" id="moduleRestore">恢复所选版本</button></details>`:'';
 const project=`<div class="actions-row"><button class="button" id="moduleProjectSave">下载项目草稿 JSON</button><label>恢复项目草稿<input id="moduleProjectFile" type="file" accept=".json"></label></div>`;
 if(!draft)return card('构型与参数入口',`${controls}${state.model?.configuration?`<p>当前模型：${esc(state.model.configuration.template_id)} · 版本 ${state.model.configuration.revision} · 确认记录 ${esc(state.model.configuration.decision_id)}</p>`:''}${project}${history}${state.storageWarning?`<p>${esc(state.storageWarning)}</p>`:''}`);
 const unsupported=draft.template_id==='unsupported';
 return card('已确认构型与参数草稿',`<p><strong>${esc(template.label)}</strong> · ${esc(draft.joint_sequence||'拓扑待专用内核适配')} · ${unsupported?'自由度与支链关系以选型记录为准':draft.joint_sequence.replaceAll('F','').length+' 个活动关节'}</p><p>候选：${esc(draft.candidate_name)} · 确认时间 ${esc(draft.confirmed_at)} · 参数版本 ${draft.revision}</p><p>${unsupported?'当前仅保存需求与结构说明，不启用串联计算或仿真导出。':'当前计算范围：固定基座单臂。概念尺寸、轴系、质量和碰撞仍需设计复核。'}</p>${unsupported?'':`<div class="form-grid module-form">${template.fields.map(f=>`<label class="module-field"><span>${esc(f.label)}</span><input type="number" min="${f.minimum}" step="any" data-configuration-parameter="${f.key}" value="${esc(draft.parameters[f.key]??'')}" ${state.busy?'disabled':''}><small>${draft.parameter_sources[f.key]==='optimization_concept'?'综合优化结果（概念估算）':draft.parameter_sources[f.key]==='concept_assumption'?'概念初值':'用户填写，空白为未知'}</small></label>`).join('')}</div><p id="configurationDraftState" role="status">${draftNeedsGeneration(draft)?'参数尚未生成或已经变化，请生成/更新关节表。':'关节表对应当前尺寸；高级关节表手动修改会单独记录。'}</p><div class="actions-row"><button class="button primary" id="moduleGenerateDraft" ${state.busy?'disabled':''}>按已填尺寸生成/更新关节表</button><button class="button primary" id="moduleConceptDraft" ${state.busy?'disabled':''}>按常规假设补齐并生成</button></div><p>补齐操作只生成概念尺寸、限位与圆柱质量/惯量估算，不填入虚构的电机额定能力。仿真导出时需提供实际或明确采用的驱动限值。</p>`}<label class="module-field">设计说明与待补信息<textarea id="configurationDraftNotes" rows="3">${esc(draft.notes??'')}</textarea></label><details><summary>构型来源与原始选型依据</summary><pre class="matrix">${esc(JSON.stringify(draft.selection?{candidate:draft.selection.result.candidates.find(c=>c.id===draft.candidate_id),requirements:draft.selection.result.requirements,sources:draft.selection.execution?.sources}:draft.requirements,null,2))}</pre></details>${project}${history}<details><summary>切换到另一构型</summary>${controls}</details>${state.storageWarning?`<p>${esc(state.storageWarning)}</p>`:''}`);
}

function loadModel(model,{keepDraft=false,keepHistory=false}={}){
  initialize();validateDesignModel(model);if(!keepHistory)archive('载入另一模型');
  hooks?.clear();if(!keepDraft)state.draft=null;
  simulation.limits.clear();
  simulation.reportUrl='';simulation.message='';simulation.diagnostic=null;
  simulation.density=2000;
  state.model=model;
  state.baseRows=(model.base_components??[]).slice();
  state.edits={};
  state.spec=null;
  state.applied=null;
  state.analysisActive=false;
  simulation.robotName=exportModelName(model);persist();
}
async function loadExample(key=examples[0][0]){
  const response=await fetch('/model-examples/'+key+'.json');
  if(!response.ok)throw Error('示例模型无法载入');
  loadModel(await response.json());
  state.example=key;
  state.message='已载入示例模型。';
}
const value=(key,original)=>state.edits[key]??(Array.isArray(original)?original.map(x=>Number.isFinite(x)?Number(x.toFixed(6)):x).join(', '):String(original));
const input=(key,original,label,type='text',descriptionId)=>
  `<input type="${type}" ${type==='number'?'step="any"':''} data-module-field="${key}" aria-label="${esc(label)}" ${descriptionId?`aria-describedby="${descriptionId}"`:''} value="${esc(value(key,original))}" ${state.busy?'disabled':''}>`;
const field=(key,original,label,type,help)=>{
  const descriptionId=help?'help-'+key:undefined;
  return `<label class="module-field"><span>${label}</span>${input(key,original,label,type,descriptionId)}${help?`<small class="module-help" id="${descriptionId}">${help}</small>`:''}</label>`;
};
const jointColumns=[
  ['origin','原点 XYZ / mm','关节零位原点相对上游刚体原点的偏移，用上游刚体的轴表达。首关节相对基座填写。'],
  ['rpy','安装 RPY / °','关节零位坐标系相对上游刚体的固定旋转，依次填 Roll、Pitch、Yaw。'],
  ['axis','轴向 XYZ','在安装旋转后的关节局部系中填写非零方向向量。例如 0, 1, 0 表示局部 +Y；旋转正向遵循右手定则。'],
  ['range','限位下界、上界','从几何零位量起的机械行程，先填下界、再填上界。旋转关节用度，移动关节用毫米。'],
  ['mass','运动体质量 / kg','填写随本关节输出端运动的部件总质量。模组固定侧归上游刚体，下游部件逐级填写，避免重复计重。'],
  ['com','质心 XYZ / mm','填写本行部件的合成质心，从本关节运动后的输出刚体原点量起，沿该刚体的局部轴表达。'],
];

function bodyProperties(joint){
  if(!joint.components)return {mass:'',com:zero};
  const mass=joint.components.reduce((sum,c)=>sum+c.mass_kg,0);
  const com=mass?zero.map((_,axis)=>joint.components.reduce((sum,c)=>sum+c.com_m[axis]*c.mass_kg,0)/mass):zero;
  return {mass,com};
}
const inertiaFields=[['Ixx',0,0],['Iyy',1,1],['Izz',2,2],['Ixy',0,1],['Ixz',0,2],['Iyz',1,2]];
const coordinates=['X','Y','Z'];
function basePropertiesHTML(disabled){
  const rows=state.baseRows.map((component,index)=>{
    const key='baseComponent'+index+'-';
    if(edited(key+'removed'))return '';
    return `<fieldset class="base-component"><legend>基座部件 ${index+1}</legend>
      <div class="form-grid module-form">
        ${field(key+'name',component.name??'','部件名称','text','基座内唯一的标识，例如底板或安装支架。')}
        ${field(key+'mass',component.mass_kg??'','质量 / kg','number','固定部件的质量，例如 630 g 填 0.63。')}
        ${coordinates.map((axis,i)=>field(key+'com'+i,component.com_m?component.com_m[i]*1000:'','质心 '+axis+' / mm','number','从基座原点沿 '+axis+' 轴到该部件质心的有符号距离。')).join('')}
      </div>
      <div class="form-grid module-form">
        ${inertiaFields.map(([label,row,column])=>field(key+label,component.inertia_kg_m2?.[row]?.[column]??'',label+' / kg·m²','number',row===column?'绕穿过质心、平行于基座 '+coordinates[row]+' 轴的转动惯量。':coordinates[row]+coordinates[column]+' 非对角分量，可为正、负或零。')).join('')}
      </div>
      <button class="button" type="button" data-remove-base="${index}" ${disabled}>移除此部件</button>
    </fieldset>`;
  }).join('');
  return `<p><strong>基座约束：固定在世界坐标系</strong>。基座不参与运动，位置和安装朝向由上方基座 XYZ、安装 RPY 设置。无需填写基座质量或为其设置密度即可按固定基座导出。</p>
    <details><summary>高级：基座质量属性（可选，默认无需填写）</summary>
    <p>仅在需要保留基座实际质量属性时填写；留空时向仿真 Skill 声明固定基座并省略其质量属性，仍保留支座几何，不使用密度补齐基座。填写属性也不会解除固定约束，其质量不计入活动关节载荷。质心位置从基座原点量起，惯量取绕部件质心、沿基座轴表达的值。惯量六项可一起留空；填写时请核对 CAD 报告的参考点、单位和惯性积符号。</p>
    ${rows}<button class="button" type="button" id="addBaseComponent" ${disabled}>添加基座部件</button>
    </details>`;
}

function specsHTML(){
  initialize();
  const model=state.model,disabled=state.busy?'disabled':'';
  const options=`<div class="actions-row"><label for="moduleExample">示例模型</label>
    <select id="moduleExample" ${disabled}><option value="">选择示例</option>${examples.map(([key,label])=>`<option value="${key}" ${state.example===key?'selected':''}>${label}</option>`).join('')}</select>
    <label for="moduleFile">导入模型 JSON</label><input id="moduleFile" type="file" accept=".json,application/json" ${disabled}></div>`;
  const examplesHTML=`<details><summary>使用已有示例或导入公共模型</summary>${options}</details>`;
  if(!model)return configurationHTML()+card('公共模型',examplesHTML+`<p id="moduleStatus" role="status">${esc(state.message)}</p>`);
  const rows=model.joints.map((joint,i)=>{
    const key='j'+i,{mass,com}=bodyProperties(joint),rotary=joint.type==='revolute';
    const range=rotary?joint.limits.map(toDeg):joint.limits?.map(x=>x*1000);
    return `<tr><td>${esc(joint.name)}</td><td>${{revolute:'旋转',prismatic:'移动',fixed:'固定'}[joint.type]}</td>
      <td>${input(key+'origin',mm(joint.origin.xyz_m),joint.name+' 原点 XYZ / mm','text','joint-help-origin')}</td>
      <td>${input(key+'rpy',joint.origin.rpy_rad.map(toDeg),joint.name+' 安装 RPY / °','text','joint-help-rpy')}</td>
      <td>${joint.axis?input(key+'axis',joint.axis,joint.name+' 轴向 XYZ','text','joint-help-axis'):'—'}</td>
      <td>${range?input(key+'range',range,joint.name+' 限位 '+(rotary?'°':'mm'),'text','joint-help-range'):'—'}</td>
      <td>${input(key+'mass',mass,joint.name+' 运动体质量 / kg','number','joint-help-mass')}</td>
      <td>${input(key+'com',mm(com),joint.name+' 质心 XYZ / mm','text','joint-help-com')}</td></tr>`;
  }).join('');
  return optimizationSummaryHTML()+configurationHTML()+card('公共机械臂模型',`${examplesHTML}<div class="form-grid module-form">
    ${field('name',model.name,'模型名称','text','用于识别当前模型，也会写入分析结果和模型 JSON。')}
    ${field('tip',mm(model.tip.xyz_m),'末端 XYZ / mm','text','从最后一个输出刚体原点到末端工具坐标系原点的偏移，沿该刚体的局部轴填写。')}
    ${field('tipRPY',model.tip.rpy_rad.map(toDeg),'末端 RPY / °','text','工具坐标系相对最后一个输出刚体的朝向，决定 TCP 姿态和负载质心坐标轴。')}
    ${field('baseXYZ',mm(model.base_in_world?.xyz_m??zero),'基座 XYZ / mm','text','基座原点相对于世界原点的位置，沿世界 X、Y、Z 轴填写。')}
    ${field('gravity',model.gravity_world_m_s2??[0,0,-9.8],'世界重力 XYZ / m/s²','text','沿世界轴填写重力加速度。世界 Z 向上时可填 0, 0, -9.81，侧装通过安装 RPY 表达。')}
    ${field('mount',(model.base_in_world?.rpy_rad??zero).map(toDeg),'安装 RPY / °','text','基座相对世界的朝向。例如 0, 90, 0 使基座 +Z 指向世界 +X。')}
    ${field('payload',model.payload?.mass_kg??0,'末端负载 / kg','number','填写附加在工具端的质量。已计入连杆的部件无需重复填写；空载填 0。')}
    ${field('payloadCOM',mm(model.payload?.com_in_tip_m??zero),'负载质心 XYZ / mm','text','从工具坐标系原点到附加负载质心的偏移，沿工具坐标轴填写。质心在工具原点时填 0, 0, 0。')}
    </div>
    <p>向量按 XYZ 顺序、用逗号分隔。所有 RPY 按 Roll、Pitch、Yaw 的顺序输入，旋转矩阵为 Rz(yaw) · Ry(pitch) · Rx(roll)。</p>
    <details open><summary>关节表填写说明</summary>
      <dl class="joint-field-help">${jointColumns.map(([key,label,help])=>`<div><dt>${label}</dt><dd id="joint-help-${key}">${help}</dd></div>`).join('')}</dl>
    </details>
    <div class="table-scroll module-joints"><table><thead><tr><th>关节</th><th>类型</th>${jointColumns.map(([,label])=>`<th>${label}</th>`).join('')}</tr></thead><tbody>${rows}</tbody></table></div>
    ${basePropertiesHTML(disabled)}
    <details><summary>概念计算假设</summary><p>缺少部件惯量时按半径 40 mm 的均匀实心球估算，负载采用 50 mm。修改某行质量或质心后，该行按一个等效运动体计算。可导入带完整部件属性的模型。</p>
    <p>规格表使用中位往返轨迹，旋转关节默认 1 rad/s、2 rad/s²，移动关节默认 0.2 m/s、0.5 m/s²。固定安装、关节坐标系旋转及部件属性从模型保留。缺省重力为世界系 Z 向下 9.8 m/s²。</p></details>
    <div class="actions-row">
      <button class="button" id="moduleSave" ${disabled}>下载模型 JSON</button>
      <button class="button primary" id="moduleApply" ${disabled}>应用到所有 Skill</button>
    </div><p id="moduleStatus" role="status">${esc(state.message)}</p>`);
}
function numeric(key,label){
  const raw=state.edits[key].trim(),number=Number(raw);
  if(!raw||!Number.isFinite(number)||number<0)throw Error(label+'须填写非负数字');
  return number;
}
function vector(key,length,label){
  const values=state.edits[key].trim().split(/[,，\s]+/);
  if(values.length!==length||values.some(x=>!x||!Number.isFinite(Number(x))))throw Error(label+'须填写 '+length+' 个数字');
  return values.map(Number);
}
const edited=key=>Object.hasOwn(state.edits,key);
function buildModel({allowStaleDimensions=false}={}){
  if(!state.model)throw Error('请先确认构型并生成参数模型，或主动选择/导入一个模型。');
  if(draftNeedsGeneration(state.draft)&&!allowStaleDimensions)throw Error('构型尺寸已改变，请先生成/更新关节表。');
  const model=structuredClone(state.model);
  if(model.configuration&&Object.keys(state.edits).length){model.configuration.revision++;model.configuration.modified_geometry=true;model.configuration.edited_fields=[...new Set([...(model.configuration.edited_fields??[]),...Object.keys(state.edits)])];}
  if(edited('name'))model.name=state.edits.name.trim();
  if(edited('tip'))model.tip.xyz_m=meters(vector('tip',3,'末端 XYZ'));
  if(edited('tipRPY'))model.tip.rpy_rad=vector('tipRPY',3,'末端 RPY').map(toRad);
  if(edited('gravity'))model.gravity_world_m_s2=vector('gravity',3,'世界重力');
  if(edited('mount')||edited('baseXYZ'))model.base_in_world={
    xyz_m:edited('baseXYZ')?meters(vector('baseXYZ',3,'基座 XYZ')):model.base_in_world?.xyz_m??zero,
    rpy_rad:edited('mount')?vector('mount',3,'安装 RPY').map(toRad):model.base_in_world?.rpy_rad??zero,
  };
  if(state.baseRows.length||model.base_components){
    model.base_components=state.baseRows.flatMap((original,index)=>{
      const key='baseComponent'+index+'-';
      if(edited(key+'removed'))return [];
      const name=value(key+'name',original.name??'').trim();
      const mass=value(key+'mass',original.mass_kg??'').trim();
      const com=coordinates.map((_,i)=>value(key+'com'+i,original.com_m?original.com_m[i]*1000:'').trim());
      const inertia=inertiaFields.map(([label,row,column])=>value(key+label,original.inertia_kg_m2?.[row]?.[column]??'').trim());
      if(![name,mass,...com,...inertia].some(Boolean))return [];
      if(!Object.keys(state.edits).some(field=>field.startsWith(key)))return [original];
      if(!mass||!Number.isFinite(Number(mass))||Number(mass)<=0||com.some(part=>!part||!Number.isFinite(Number(part)))){
        throw Error(`基座部件 ${index+1} 须填写正质量和三个质心坐标`);
      }
      const component={name:name||'base_component_'+(index+1),mass_kg:Number(mass),
        com_m:com.map(part=>Number(part)/1000),provenance:{source:'网页输入',assumptions:[]}};
      if(inertia.some(Boolean)){
        if(inertia.some(part=>!part||!Number.isFinite(Number(part))))throw Error(`基座部件 ${index+1} 须填写六项惯量分量`);
        const [xx,yy,zz,xy,xz,yz]=inertia.map(Number);
        component.inertia_kg_m2=[[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]];
      }
      return [component];
    });
  }
  if(edited('payload')||edited('payloadCOM')){
    model.payload??={mass_kg:0,com_in_tip_m:zero,provenance:{source:'网页输入',assumptions:[]}};
    if(edited('payload'))model.payload.mass_kg=numeric('payload','负载质量');
    if(edited('payloadCOM'))model.payload.com_in_tip_m=meters(vector('payloadCOM',3,'负载质心'));
    model.payload.provenance={source:'网页输入',assumptions:[]};
  }
  for(const [i,joint] of model.joints.entries()){
    const key='j'+i;
    if(edited(key+'origin'))joint.origin.xyz_m=meters(vector(key+'origin',3,joint.name+' 原点'));
    if(edited(key+'rpy'))joint.origin.rpy_rad=vector(key+'rpy',3,joint.name+' 安装 RPY').map(toRad);
    if(edited(key+'axis'))joint.axis=vector(key+'axis',3,joint.name+' 轴向');
    if(edited(key+'range')){
      const limits=vector(key+'range',2,joint.name+' 限位');
      joint.limits=joint.type==='revolute'?limits.map(toRad):meters(limits);
    }
    if(edited(key+'mass')||edited(key+'com')){
      const body=bodyProperties(joint);
      const mass=edited(key+'mass')?numeric(key+'mass',joint.name+' 质量'):body.mass;
      if(mass==='')throw Error('请填写 '+joint.name+' 的运动体质量');
      const com=edited(key+'com')?meters(vector(key+'com',3,joint.name+' 质心')):body.com;
      joint.components=mass===0?[]:[{name:'等效运动体',mass_kg:mass,com_m:com,provenance:{source:'网页输入',assumptions:!joint.components&&!edited(key+'com')?['质心未单独填写，沿用当前显示的初值，需按实际设计复核。']:[]}}];
    }
  }
  return model;
}
function specificationsHTML(inline=false){
  const progress=state.applied?`<p>${Object.entries(skillLabels).map(([key,label])=>label+' '+(state.applied.results[key]?'已完成':'待计算')).join(' · ')}</p>`:'';
  if(!state.spec)return card('关节模组概念规格',`<p>完成三个 Skill 的同模型计算后，这里会显示规格表和导出按钮。</p>${progress}
    <div class="actions-row"><button class="button" data-go="specs">打开规格与模型</button><button class="button" data-go="motion">返回动力学分析</button>
    <button class="button primary" id="moduleRun" ${state.busy?'disabled':''}>运行三个 Skill 并生成规格表</button></div>
    <p id="moduleStatus" role="status">${esc(state.message)}</p>`);
  const spec=state.spec;
  const rows=spec.joints.map(j=>`<tr><td>${esc(j.name)}</td><td>${j.range.map(fixed2).join(' ～ ')} ${j.range_unit}</td>
    <td>${fixed2(j.holding_effort_abs)} ${j.effort_unit}</td><td>${fixed2(j.dynamic_peak_abs)} ${j.effort_unit}</td>
    <td>${fixed2(j.dynamic_rms)} ${j.effort_unit}</td><td>${fixed2(j.checked_effort_abs)} ${j.effort_unit}</td>
    <td>${fixed2(j.speed_peak_abs)} ${j.speed_unit}</td><td>${fixed2(j.effort_peak_90pct_window.duration_s)}</td><td>${fixed2(j.axial_force_peak_abs_N)}</td>
    <td>${fixed2(j.radial_force_peak_N)}</td><td>${fixed2(j.bending_moment_peak_Nm)}</td></tr>`).join('');
  const bounds=spec.workspace.bounds_base_m;
  const groupRows=spec.groups.map(g=>`<tr><td>${g.joints.join(' / ')}</td><td>${fixed2(g.holding_effort_abs)}</td><td>${fixed2(g.dynamic_peak_abs)}</td><td>${fixed2(g.checked_effort_abs)}</td><td>${fixed2(g.speed_peak_abs)}</td></tr>`).join('');
  return card('关节模组概念规格',`<p><strong>${esc(spec.model_name)}</strong> · ${fixed2(spec.cycle.duration_s)} s 轨迹 · 可达空间分析 ${spec.workspace.sample_count} 点</p>
    <p>${bounds?'基座系采样范围 / m · '+['X','Y','Z'].map((axis,i)=>axis+' '+fixed2(bounds.min[i])+' ～ '+fixed2(bounds.max[i])).join(' · '):'本次工作空间分析未获得可达位置。'}</p>
    <div class="table-scroll"><table><thead><tr><th>关节</th><th>设计行程</th><th>静态保持</th><th>动态峰值</th><th>轨迹 RMS</th><th>已查最大需求</th><th>轨迹最高速度</th><th>峰值附近 / s</th><th>轴向力 / N</th><th>径向力 / N</th><th>弯矩 / N·m</th></tr></thead><tbody>${rows}</tbody></table></div>
    <h3>关节模组规格指导</h3><p>以静态保持与动态峰值的较大值作为已查输出端最大需求，以轨迹 RMS 评估连续转矩需求，以最高速度确定输出转速；同时核对行程、轴向力、径向力及弯矩。选用减速器和电机时结合速比、效率、安全系数与热工况换算，不能将采样结果直接当作产品额定值。</p>
    <p>峰值附近时长统计本次峰值所在的连续区间，阈值为峰值的 90%。${spec.cycle.constraint_status==='verified'?'':' 轨迹约束状态：'+esc(spec.cycle.constraint_status)+'。'}</p>
    ${groupRows?`<h3>七轴分组参考</h3><div class="table-scroll"><table><thead><tr><th>组</th><th>静态保持 / Nm</th><th>动态峰值 / Nm</th><th>已查最大需求 / Nm</th><th>轨迹最高转速 / rpm</th></tr></thead><tbody>${groupRows}</tbody></table></div>`:''}
    <div class="actions-row"><button class="button primary" id="moduleCSV">下载规格表 CSV</button>
    <button class="button" id="moduleJSON">下载规格表 JSON</button>${inline?'':'<button class="button" data-go="specs">修改模型</button><button class="button" data-go="motion">返回动力学分析</button>'}</div>
    <details><summary>工况假设与结果来源</summary><ul>${spec.assumptions.map(x=>'<li>'+esc(x)+'</li>').join('')}</ul>
    <ul>${Object.entries(spec.sources).map(([key,source])=>'<li>'+skillLabels[key]+' · '+esc(source.engine_version)+' · '+esc(source.input_sha256)+'</li>').join('')}</ul></details>`);
}
function csv(spec){
  const encode=value=>'"'+String(value).replaceAll('"','""')+'"';
  const header=['关节','行程下界','行程上界','行程单位','运动体质量 kg','静态保持','动态峰值','轨迹 RMS','已查最大需求','力矩或推力单位','轨迹最高速度','速度单位','峰值附近 s','轴向力 N','径向力 N','弯矩 Nm'];
  const rows=spec.joints.map(j=>[
    /^[=+\-@\t\r\n]/.test(j.name)?"'"+j.name:j.name,...j.range,j.range_unit,j.body_mass_kg,j.holding_effort_abs,j.dynamic_peak_abs,
    j.dynamic_rms,j.checked_effort_abs,j.effort_unit,j.speed_peak_abs,j.speed_unit,j.effort_peak_90pct_window.duration_s,j.axial_force_peak_abs_N,j.radial_force_peak_N,j.bending_moment_peak_Nm,
  ]);
  return '\ufeff'+[header,...rows].map(row=>row.map(encode).join(',')).join('\r\n')+'\r\n';
}
async function action(mode,load,motionRequest){
  if(state.busy)return;
  const inline=!!motionRequest;
  if(inline)state.analysisActive=true;
  state.busy=true;
  state.message=mode==='run'?'正在运行静力学、可达空间及运动学与动力学 Skill…':'正在验证模型…';
  if(mode==='run'){state.spec=null;state.applied=null;}
  if(mode==='run'&&!inline&&!['#specs','#sizing'].includes(location.hash))hooks.go('sizing');
  else hooks.render();
  let showSizing=false;
  try{
    if(load)await load();
    else if(!state.model)throw Error('请先确认构型并生成参数模型，或主动选择/导入一个模型。');
    if(mode==='run')state.message='正在运行静力学、可达空间及运动学与动力学 Skill…';
    const response=await fetch('/api/module-specs',{method:'POST',headers:{'content-type':'application/json'},
      body:JSON.stringify({design_model:buildModel(),prepare_only:mode!=='run',...(motionRequest?{motion_request:motionRequest}:{})})});
    const data=await response.json();
    if(!response.ok||!data.ok)throw Error((skillLabels[data.stage]?skillLabels[data.stage]+' · ':'')+(data.detail??data.error));
    if(mode==='download'){
      hooks.download('arm-design-model.json',JSON.stringify(data.requests.motion.design_model,null,2));
      state.message='模型 JSON 已生成。';
    }else{
      hooks.apply(data);
      state.model=structuredClone(data.requests.motion.design_model);if(/^arm_(serial6|srs7|scara4|cartesian3|custom_serial)_v[0-9]+$/.test(simulation.robotName))simulation.robotName=exportModelName(state.model);state.edits={};state.baseRows=(state.model.base_components??[]).slice();
      if(state.draft&&state.model.configuration&&state.draft.id===state.model.configuration.decision_id)state.draft.revision=state.model.configuration.revision;
      state.applied={model:data.requests.motion.design_model,hash:data.modelHash,results:data.results??{}};
      state.spec=data.specifications??null;
      state.message=state.spec?'规格表已生成。':'公共模型已应用到所有 Skill，可在对应页面继续操作。';
      showSizing=!!state.spec&&!inline;
    }
    persist();
  }catch(error){state.message=error.message;}
  finally{state.busy=false;if(showSizing)hooks.go('sizing');else hooks.render();}
}
function bind(nextHooks){
  hooks=nextHooks;
  initialize();if(!boundOnce){boundOnce=true;hooks.clear();}
  const draftAction=fn=>{try{fn();}catch(error){state.message=error.message;}hooks.render();};
  if($('moduleTemplate'))$('moduleTemplate').onchange=e=>{const next=CONFIGURATION_TEMPLATES[e.target.value];if($('moduleChangePreview'))$('moduleChangePreview').textContent=(state.model?state.model.joints.map(j=>({revolute:'R',prismatic:'P',fixed:'F'})[j.type]).join(''):state.draft?.joint_sequence||'未确认')+' → '+(next?.sequence??next?.label??'未选择')+'；旧草稿保留，计算结果失效。';};
  if($('moduleCreateDraft'))$('moduleCreateDraft').onclick=()=>draftAction(()=>acceptConfiguration(createConfigurationDraft({template_id:$('moduleTemplate').value,sequence:$('moduleSequence').value})));
  if($('moduleGenerateDraft'))$('moduleGenerateDraft').onclick=()=>draftAction(()=>generateDraft(false));
  if($('moduleConceptDraft'))$('moduleConceptDraft').onclick=()=>draftAction(()=>generateDraft(true));
  document.querySelectorAll('[data-configuration-parameter]').forEach(control=>control.oninput=()=>{
    state.draft.parameters[control.dataset.configurationParameter]=control.value;state.draft.parameter_sources[control.dataset.configurationParameter]='user_input';state.draft.status='needs_parameters';
    hooks.clear();state.applied=null;state.spec=null;state.analysisActive=false;state.message='尺寸已修改，请先生成/更新关节表。';persist();
    if($('configurationDraftState'))$('configurationDraftState').textContent=state.message;
    if($('optimizationSyncState'))$('optimizationSyncState').textContent=optimizationSyncText();
    if($('moduleStatus'))$('moduleStatus').textContent=state.message;
  });
  if($('configurationDraftNotes'))$('configurationDraftNotes').oninput=e=>{state.draft.notes=e.target.value;persist();};
  if($('moduleProjectSave'))$('moduleProjectSave').onclick=()=>hooks.download('arm-design-project.json',JSON.stringify(projectRecord(),null,2));
  if($('moduleProjectFile'))$('moduleProjectFile').onchange=async e=>{
    try{if(state.busy||simulation.busy)throw Error('请等待当前计算或导出结束。');const file=e.target.files?.[0];if(!file)return;if(file.size>32*1024*1024)throw Error('项目草稿文件不可超过 32 MiB');
      const saved=JSON.parse(await file.text());if(saved.version!==1)throw Error('请选择项目草稿 JSON');
      checkProject(saved);
      archive('导入项目草稿');const history=[...state.history.slice(0,1),...(saved.history??[]),...state.history.slice(1)].filter((h,i,rows)=>rows.findIndex(other=>other.id===h.id)===i).slice(0,8);
      hooks.clear();Object.assign(state,{model:saved.model??null,draft:saved.draft??null,edits:saved.edits??{},baseRows:saved.baseRows??saved.model?.base_components??[],history,applied:null,spec:null,analysisActive:false});simulation.limits.clear();simulation.robotName=exportModelName(state.model);persist();state.message='项目草稿已恢复，请核对并应用当前模型。';
    }catch(error){state.message=error.message;}hooks.render();
  };
  if($('moduleRestore'))$('moduleRestore').onclick=()=>draftAction(()=>{
    if(state.busy||simulation.busy)throw Error('请等待当前计算或导出结束。');
    const saved=structuredClone(state.history.find(h=>h.id===$('moduleHistory').value));if(!saved)throw Error('历史记录不存在');checkProject(saved);
    archive('恢复历史前的版本');hooks.clear();Object.assign(state,{model:saved.model,draft:saved.draft,edits:saved.edits,baseRows:saved.baseRows,applied:null,spec:null,analysisActive:false});simulation.limits.clear();simulation.robotName=exportModelName(state.model);persist();state.message='已恢复历史草稿，旧结果未重新应用。';
  });
  if($('moduleExample'))$('moduleExample').onchange=event=>{
    const key=event.target.value;
    if(examples.some(([id])=>id===key))return action('apply',()=>loadExample(key));
  };
  if($('moduleFile'))$('moduleFile').onchange=async event=>{
    const file=event.target.files[0];
    if(!file)return;
    return action('apply',async()=>{
      if(file.size>2*1024*1024)throw Error('模型文件不可超过 2 MiB');
      const raw=JSON.parse(await file.text());
      const model=raw.design_model??raw;
      validateDesignModel(model);
      loadModel(model);
      state.example='';
    });
  };
  const modelEdited=()=>{
    if(state.applied)hooks.clear();
    state.spec=null;
    state.applied=null;
    state.message='模型已修改，请重新应用或计算。';
    persist();
    $('moduleStatus').textContent=state.message;
    if($('optimizationSyncState'))$('optimizationSyncState').textContent=optimizationSyncText();
  };
  document.querySelectorAll('[data-module-field]').forEach(control=>control.oninput=()=>{
    state.edits[control.dataset.moduleField]=control.value;
    modelEdited();
  });
  if($('addBaseComponent'))$('addBaseComponent').onclick=()=>{
    state.baseRows.push({});
    persist();
    hooks.render();
  };
  document.querySelectorAll('[data-remove-base]').forEach(button=>button.onclick=()=>{
    state.edits['baseComponent'+button.dataset.removeBase+'-removed']=true;
    modelEdited();
    hooks.render();
  });
  if($('simulationExport'))bindSimulation($('simulationExport'));
  if($('moduleSave'))$('moduleSave').onclick=()=>action('download');
  if($('moduleApply'))$('moduleApply').onclick=()=>action('apply');
  if($('moduleOptimizationApply'))$('moduleOptimizationApply').onclick=()=>action('apply');
  if($('moduleRun'))$('moduleRun').onclick=()=>action('run');
  bindSpecifications();
}
function bindSpecifications(){
  if($('moduleCSV'))$('moduleCSV').onclick=()=>hooks.download('arm-module-requirements.csv',csv(state.spec),'text/csv;charset=utf-8');
  if($('moduleJSON'))$('moduleJSON').onclick=()=>hooks.download('arm-module-requirements.json',JSON.stringify(state.spec,null,2));
}
function record(skill,result){
  const applied=state.applied;
  if(!applied)return;
  if(result?.design_model_sha256===applied.hash)applied.results[skill]=result;
  else delete applied.results[skill];
  state.spec=null;
  if(Object.keys(applied.results).length===3){
    try{
      state.spec=combineResults(applied.model,applied.hash,applied.results);
      state.message='规格表已生成。';
    }catch(error){state.message=error.message;}
  }else state.message=result&&result.design_model_sha256!==applied.hash
    ?skillLabels[skill]+'结果使用了其他模型，请重新应用公共模型。'
    :'等待三个 Skill 完成同模型计算。';
}
function simulationHTML(){
  if(state.draft?.template_id==='unsupported')return card('导出仿真模型','<p>当前机构需要专用拓扑与仿真适配，暂不支持串联导出。可在规格与模型保存设计草稿。</p><button class="button" data-go="specs">打开规格与模型</button>');
  if(!state.model)return card('导出仿真模型','<p>请先在「规格与模型」选择或导入模型。</p><button class="button" data-go="specs">打开规格与模型</button>');
  const disabled=simulation.busy||state.busy?'disabled':'';
  const active=state.model.joints.filter(joint=>joint.type!=='fixed');
  const rows=active.map(({id,name,type,simulation_limits},index)=>{
    const limits=simulation.limits.get(id);
    const limitField=(field,label,unit)=>{
      const fromModel=simulation_limits?.[field];
      return `<td><input name="${field}-${index}" type="number" step="any" min="0"
        ${fromModel===undefined?'required':'readonly'} value="${esc(fromModel??limits?.[field]??'')}" aria-label="${esc(name)} ${label}"> ${unit}</td>`;
    };
    return `<tr><td>${esc(name)}</td>
      ${limitField('effort','输出上限',type==='revolute'?'N·m':'N')}
      ${limitField('velocity','速度上限',type==='revolute'?'rad/s':'m/s')}</tr>`;
  }).join('');
  return card('导出仿真模型',`<div class="card-body">
    <p>当前模型 <strong>${esc(value('name',state.model.name))}</strong>
    <button class="button" data-go="specs">编辑规格与模型</button></p>
    <p><strong>基座：固定安装</strong>。保留公共模型中的安装位置与朝向；未填写基座质量属性时，直接省略基座质量、质心和惯量，无需为基座填写估算密度。运动刚体的质量属性仍需提供或估算。</p>
    <form id="simulationExport"><fieldset ${disabled}>
      <div class="actions-row">${Object.entries(simulationFormats).map(([target,label])=>
        `<label><input type="checkbox" name="target" value="${target}" ${simulation.targets.includes(target)?'checked':''}> ${label}</label>`).join('')}</div>
      <label>导出模型名 <input name="robotName" required maxlength="64" pattern="[A-Za-z][A-Za-z0-9_]*" value="${esc(simulation.robotName)}"></label>
      <h3>关节导出限值</h3><p>模型中已有的上限会自动带入，请补填空白项。</p>
      <div class="table-scroll"><table><thead><tr><th>关节</th><th>力矩或力上限</th><th>速度上限</th></tr></thead><tbody>${rows}</tbody></table></div>
      <p><strong>质量属性：自动补齐</strong>。默认使用几何代理估算缺失属性；已有质量、质心和惯量优先保留。仅缺惯量时按已知质量估算；运动刚体缺少质量部件时按等效密度 ${esc(simulation.density)} kg/m³ 估算（默认 2000）。未填写属性的固定基座不参与估算。</p>
      <details><summary>高级：调整估算密度与查看估算说明</summary>
        <label>等效估算密度 / kg/m³ <input type="number" name="density" min="0.000001" step="any" value="${esc(simulation.density)}" required></label>
        <p>默认 2000 kg/m³ 是前期概念估算假设，可按实际设计修改。仅在整个运动刚体缺少质量部件时，使用「密度 × 代理实体体积」估算质量；已有质量不受密度影响。若代理体积为 0.001 m³、目标质量为 2 kg，等效密度填 2000。</p>
        <p>「规格与模型 → 基座质量属性」可填写固定基座实际质量、质心和惯量。基座留空则省略其质量属性；已填基座质量但缺惯量时，按已知质量和代理几何补齐惯量。固定约束始终保留。</p>
        <p>估算只用于本次仿真导出，不回写公共模型。模型中的正质量末端负载作为附加质量导出，估算来源会保留在导出报告中。</p>
      </details>
      <div class="actions-row">
        <button type="submit" class="button primary">${simulation.busy?'正在生成并检查…':'生成并验收模型'}</button>
      </div>
    </fieldset></form><p>导出前检查装配、零件碰撞、资源完整性及 MuJoCo 运行状态；自动调整干涉零件的外壳直径、轴向厚度、截面和端部退让，默认最多修复六轮；臂杆长度、轴系、限位和首次解析的质量惯量保持不变。未通过时仅提供诊断包。检查覆盖报告中的有限姿态与运行测试，场景任务仍需单独预检。</p><p id="simulationStatus" role="status">${esc(simulation.message)}</p>${simulation.reportUrl?`<a class="button primary" href="${esc(simulation.reportUrl.replace(/validation$/,'report'))}" target="_blank" rel="noopener">打开模型检查报告</a><a class="button" href="${esc(simulation.reportUrl.replace(/validation$/,'report#repairs'))}" target="_blank" rel="noopener">查看验收与修复记录</a><button class="button" data-go="models3d">在 3D 页面查看并定位干涉</button>`:''}
    ${simulation.diagnostic?'<button id="simulationDiagnostic" class="button">下载诊断包（不可用于仿真）</button>':''}</div>`);
}
function bindSimulation(form){
  if($('simulationDiagnostic'))$('simulationDiagnostic').onclick=()=>hooks.download(simulation.diagnostic.filename,simulation.diagnostic.blob,'application/zip');
  const fields=form.elements;
  const active=state.model.joints.filter(joint=>joint.type!=='fixed');
  const readSettings=()=>{
    simulation.robotName=fields.robotName.value;
    simulation.targets=Array.from(form.querySelectorAll('input[name="target"]:checked'),input=>input.value);
    simulation.density=fields.density.value;
    for(const [index,joint] of active.entries()){
      const limits={};
      for(const field of ['effort','velocity']){
        const input=fields[field+'-'+index];
        if(!input.readOnly)limits[field]=input.value;
      }
      simulation.limits.set(joint.id,limits);
    }
  };
  form.oninput=readSettings;
  form.onsubmit=async event=>{
    event.preventDefault();
    if(simulation.busy||state.busy)return;
    readSettings();
    simulation.busy=true;
    simulation.message='正在生成模型，并执行装配与碰撞检查…';simulation.reportUrl='';simulation.diagnostic=null;
    hooks.render();
    try{
      const design_model=buildModel();
      const limits=Object.fromEntries([...simulation.limits].map(([id,limit])=>[
        id,Object.fromEntries(Object.entries(limit).map(([field,value])=>[field,Number(value)])),
      ]));
      const response=await fetch('/api/simulation-export',{method:'POST',headers:{'content-type':'application/json'},
        body:JSON.stringify({design_model,robot_name:simulation.robotName,targets:simulation.targets,limits,
          density_kg_m3:Number(simulation.density)})});
      if(!response.ok){
        const error=await response.json();
        throw Error(error.detail??error.error);
      }
      const targets=JSON.parse(response.headers.get('x-simulation-targets'));
      const sceneModelId=response.headers.get('x-scene-model-id');
      if(sceneModelId){try{sessionStorage.setItem('srs-latest-generated-model',sceneModelId);}catch{}}
      const filename=response.headers.get('content-disposition')?.match(/filename="([^"]+)"/)?.[1]??'arm-simulation.zip';
      const blob=await response.blob();
      const statuses=Object.entries(targets).map(([target,status])=>simulationFormats[target]+' '+(simulationStatus[status]??status));
      const ready=response.headers.get('x-scene-model-ready')==='true',diagnostic=response.headers.get('x-model-package-status')==='diagnostic'||!!sceneModelId&&!ready,partial=response.headers.get('x-model-package-status')==='partial';
      if(diagnostic)simulation.diagnostic={filename,blob};else hooks.download(filename,blob,'application/zip');
      simulation.reportUrl=response.headers.get('x-model-validation-url')??'';
      simulation.message=design_model.name+' · '+(diagnostic?'模型检查未通过，已停止交付；可查看报告或手动下载诊断包。':partial?'部分格式通过检查，已下载；其余格式不可使用，请查看报告。':'模型已通过对应检查，已下载。')+statuses.join('；')+'。'+(sceneModelId?(ready?'已通过场景接入报告检查，可继续进行任务预检；3D 模型已登记。':'仅登记为诊断/3D 查看，不能用于场景仿真，请先修复并重新导出。'):'')+'自动修复 '+(response.headers.get('x-model-repair-attempts')??'0')+' 次；详细状态见模型检查报告。';
    }catch(error){simulation.message=error.message;}
    finally{simulation.busy=false;hooks.render();}
  };
}
function provenanceHTML(){
  const model=state.model;
  if(!model)return card('公共模型来源','<p>请在「规格与模型」选择或导入模型。</p>');
  const provenance=[model.provenance,model.payload?.provenance,...(model.base_components??[]).map(component=>component.provenance),...model.joints.flatMap(joint=>(joint.components??[]).map(component=>component.provenance))].filter(Boolean);
  const sources=[...new Set(provenance.map(item=>item.source))];
  const assumptions=[...new Set(provenance.flatMap(item=>item.assumptions??[]))];
  return card('公共模型来源',`<p>${esc(value('name',model.name))}</p>
    <ul>${[...sources,...assumptions].map(text=>'<li>'+esc(text)+'</li>').join('')}</ul>
    <button class="button" data-go="specs">打开规格与模型</button>`);
}
export const ModuleDesignPage={modelName:()=>state.model?value('name',state.model.name):state.draft?.candidate_name??'尚未确认构型',specsHTML,specificationsHTML,provenanceHTML,simulationHTML,bind,bindSpecifications,analysisHTML:()=>state.analysisActive?(state.busy?card('关节模组分析','<p role="status">正在联合计算静力学、可达空间与动态载荷，请稍候…</p>'):state.spec?specificationsHTML(true):card('关节模组分析',`<p role="status">${esc(state.message)}</p>`)):'',analysisBusy:()=>state.busy,record,run:()=>action('run'),analyze:request=>action('run',null,request),save:()=>action('download'),
  acceptConfiguration,importModel:loadModel,projectRecord,
  optimizationSource,adoptOptimization,
  modelContext:()=>{initialize();let config;try{config=buildModel().configuration;}catch{config=state.model?.configuration;}return {active:!!state.model||!!state.draft,joint_sequence:state.model?.joints.map(j=>({revolute:'R',prismatic:'P',fixed:'F'})[j.type]).join('')??state.draft?.joint_sequence??'',decision_id:state.draft?.id??config?.decision_id??null,revision:config?.revision??null,model_sha256:state.applied?.hash??null,ready:!!state.model&&!!state.applied&&!draftNeedsGeneration(state.draft)&&!Object.keys(state.edits).length};},
  exportSpecifications:kind=>{
    if(!state.spec)return false;
    if(kind==='csv')hooks.download('arm-module-requirements.csv',csv(state.spec),'text/csv;charset=utf-8');
    else hooks.download('arm-module-requirements.json',JSON.stringify(state.spec,null,2));
    return true;
  }};

