// User-confirmed architecture -> parameter draft -> serial model. No Agent calls or reference-arm inertias.
const field=(key,label,minimum=0)=>({key,label,minimum:minimum?0.000001:0});
const articulated=[field('base_height_mm','基座至肩部高度 / mm'),field('upper_arm_mm','上臂长度 / mm',1),field('forearm_mm','前臂长度 / mm',1),field('wrist_mm','腕部轴向长度 / mm',1),field('tool_mm','法兰至 TCP 长度 / mm')];
export const CONFIGURATION_TEMPLATES=Object.freeze({
  serial6:{label:'六轴串联 · Z-Y-Y-X-Y-X',sequence:'RRRRRR',fields:[...articulated,field('shoulder_offset_mm','肩部水平偏置 / mm')]},
  srs7:{label:'七轴 SRS · Z-Y-X-Y-X-Y-X',sequence:'RRRRRRR',fields:articulated},
  scara4:{label:'四轴 SCARA · R-R-P-R',sequence:'RRPR',fields:[field('base_height_mm','基座高度 / mm'),field('upper_arm_mm','第一水平臂长 / mm',1),field('forearm_mm','第二水平臂长 / mm',1),field('stroke_mm','升降行程 / mm',1),field('tool_mm','末端工具长度 / mm')]},
  cartesian3:{label:'三轴直角坐标 · P-P-P',sequence:'PPP',fields:[field('base_height_mm','基座安装高度 / mm'),field('x_stroke_mm','X 轴行程 / mm',1),field('y_stroke_mm','Y 轴行程 / mm',1),field('z_stroke_mm','Z 轴下降行程 / mm',1),field('rail_gap_mm','导轨层间安装高度 / mm',1),field('tool_mm','末端工具长度 / mm')]},
  custom_serial:{label:'自定义串联 · 按 R/P/F 序列',sequence:null,fields:[field('base_height_mm','首关节安装高度 / mm'),field('spacing_mm','概念骨架安装间距 / mm',1),field('tool_mm','末端工具长度 / mm')]},
  unsupported:{label:'其他机构 · 仅保存设计草稿',sequence:null,fields:[]},
});
const uid=()=>globalThis.crypto?.randomUUID?.()??'decision-'+Date.now().toString(36)+'-'+Math.random().toString(36).slice(2);
const clone=value=>structuredClone(value);
export const jointSequence=model=>model.joints.map(j=>({revolute:'R',prismatic:'P',fixed:'F'})[j.type]).join('');
export function parseJointSequence(value){
  const sequence=String(value??'').toUpperCase().replace(/[\s,，\-]/g,'');
  if(!/^[RPF]{1,64}$/.test(sequence)||!/[RP]/.test(sequence)||sequence.replaceAll('F','').length>16)throw Error('自定义序列须为 R/P/F，至少一个活动关节，最多 16 个活动关节和 64 个连接。');
  return sequence;
}
export function candidateTemplateConflict(candidate,templateId,sequence){
  if(templateId==='unsupported')return null;
  const dof=candidate?.configuration?.arm_dof;
  const known=typeof dof==='number'?dof:typeof dof==='string'&&/^\s*\d+\s*(轴|自由度|DOF)?\s*$/i.test(dof)?parseInt(dof,10):null;
  if(known!==null&&known!==sequence.replaceAll('F','').length)return '候选独立自由度与当前模板不一致，请重新选择匹配的结构。';
  const title=String(candidate?.name??'')+' '+String(candidate?.configuration?.axis_layout??'');
  if(/delta|stewart|并联机构|并联机械臂|闭链|绳索并联|双臂协同/i.test(title))return '此候选涉及当前串联内核未支持的拓扑，请选择“其他机构”保存设计草稿。';
  if(/scara/i.test(title)&&templateId!=='scara4')return 'SCARA 候选应使用四轴 RRPR 模板。';
  return null;
}
export function createConfigurationDraft({template_id,sequence,selection=null,candidate_id=null,id=uid(),confirmed_at=new Date().toISOString()}){
  const template=CONFIGURATION_TEMPLATES[template_id];if(!template)throw Error('请选择一个具体构型模板。');
  const candidate=selection?.result?.candidates?.find(c=>c.id===candidate_id)??null;
  if(selection&&!candidate)throw Error('请选择本次分析中的候选。');
  if(candidate?.status==='excluded')throw Error('已明确排除的候选不能确认，请修订需求后重新分析。');
  const types=template_id==='unsupported'?'':template.sequence??parseJointSequence(sequence);
  const conflict=candidateTemplateConflict(candidate,template_id,types);if(conflict)throw Error(conflict);
  return {schema_name:'arm-configuration-draft',schema_version:'1.0',id,confirmed_at,template_id,joint_sequence:types,
    candidate_id:candidate?.id??null,candidate_name:String(candidate?.name??candidate?.id??template.label).slice(0,2048),
    selection:selection?clone(selection):null,requirements:clone(selection?.input??{}),parameters:Object.fromEntries(template.fields.map(f=>[f.key,''])),
    parameter_sources:{},revision:0,generated_parameters:null,notes:'',status:template_id==='unsupported'?'unsupported_topology':'needs_parameters'};
}
export function validateConfigurationDraft(draft){
  const template=CONFIGURATION_TEMPLATES[draft?.template_id];
  if(!template||draft.schema_name!=='arm-configuration-draft'||draft.schema_version!=='1.0'||typeof draft.id!=='string'||!draft.id||typeof draft.confirmed_at!=='string'||
    typeof draft.candidate_name!=='string'||!draft.parameters||Array.isArray(draft.parameters)||typeof draft.parameters!=='object'||!draft.parameter_sources||Array.isArray(draft.parameter_sources)||typeof draft.parameter_sources!=='object'||
    !Number.isInteger(draft.revision)||draft.revision<0||!draft.requirements||typeof draft.requirements!=='object'||typeof draft.notes!=='string')throw Error('构型草稿格式无效。');
  if(draft.template_id!=='unsupported'&&(parseJointSequence(draft.joint_sequence)!==draft.joint_sequence||(template.sequence&&template.sequence!==draft.joint_sequence)))throw Error('草稿关节序列与构型不一致。');
  if(Object.keys(draft.parameters).some(key=>!template.fields.some(f=>f.key===key))||Object.values(draft.parameters).some(v=>v!==null&&typeof v!=='string'&&typeof v!=='number')||Object.values(draft.parameters).some(v=>typeof v==='number'&&!Number.isFinite(v)))throw Error('草稿尺寸字段无效。');
  if(draft.selection&&(!Array.isArray(draft.selection.result?.candidates)||!draft.selection.result.candidates.some(c=>c.id===draft.candidate_id)))throw Error('草稿缺少对应的候选记录。');
  return draft;
}
export function fillConceptParameters(draft){
  const next=clone(draft),reach=Number(draft.requirements?.reach_mm)>0?Number(draft.requirements.reach_mm):600;
  const defaults={base_height_mm:.4*reach,upper_arm_mm:.45*reach,forearm_mm:.4*reach,wrist_mm:.05*reach,tool_mm:.1*reach,
    shoulder_offset_mm:.08*reach,stroke_mm:.35*reach,x_stroke_mm:reach,y_stroke_mm:.75*reach,z_stroke_mm:.5*reach,rail_gap_mm:.12*reach,spacing_mm:reach/Math.max(2,draft.joint_sequence.length)};
  for(const f of CONFIGURATION_TEMPLATES[draft.template_id].fields)if(next.parameters[f.key]===''||next.parameters[f.key]==null){next.parameters[f.key]=Number(defaults[f.key].toFixed(3));next.parameter_sources[f.key]='concept_assumption';}
  return next;
}
export function draftNeedsGeneration(draft){return !!draft&&draft.template_id!=='unsupported'&&JSON.stringify(draft.parameters)!==draft.generated_parameters;}
export function buildConfigurationModel(draft,{estimateMass=false}={}){
  validateConfigurationDraft(draft);
  const template=CONFIGURATION_TEMPLATES[draft.template_id];
  if(!template||draft.template_id==='unsupported')throw Error('当前机构仅支持保存草稿，尚不能交给串联计算或模型生成。');
  const values={};
  for(const f of template.fields){const raw=draft.parameters[f.key],n=Number(raw);if(raw==null||String(raw).trim()===''||!Number.isFinite(n)||n<f.minimum)throw Error('请填写有效的 '+f.label);values[f.key]=n;}
  const m=key=>values[key]/1000,h=m('base_height_mm'),upper=m('upper_arm_mm'),fore=m('forearm_mm'),wrist=m('wrist_mm'),tool=m('tool_mm');
  const zero=()=>[0,0,0],origins=[],axes=[],types=draft.joint_sequence.split('');
  let tip=[tool,0,0];
  if(draft.template_id==='serial6'){
    origins.push([0,0,h],[m('shoulder_offset_mm'),0,0],[upper,0,0],[fore,0,0],zero(),[wrist,0,0]);
    axes.push([0,0,1],[0,1,0],[0,1,0],[1,0,0],[0,1,0],[1,0,0]);
  }else if(draft.template_id==='srs7'){
    origins.push([0,0,h],zero(),[upper,0,0],zero(),[fore,0,0],zero(),[wrist,0,0]);
    axes.push([0,0,1],[0,1,0],[1,0,0],[0,1,0],[1,0,0],[0,1,0],[1,0,0]);
  }else if(draft.template_id==='scara4'){
    origins.push([0,0,h],[upper,0,0],[fore,0,0],zero());axes.push([0,0,1],[0,0,1],[0,0,-1],[0,0,1]);tip=[0,0,-tool];
  }else if(draft.template_id==='cartesian3'){
    origins.push([0,0,h],[0,0,m('rail_gap_mm')],[0,0,m('rail_gap_mm')]);axes.push([1,0,0],[0,1,0],[0,0,-1]);tip=[0,0,-tool];
  }else{
    types.forEach((type,i)=>{origins.push(i?[m('spacing_mm'),0,0]:[0,0,h]);axes.push((type==='P'?[[1,0,0],[0,1,0],[0,0,1]]:[[0,0,1],[0,1,0],[1,0,0]])[i%3]);});
  }
  const joints=types.map((type,i)=>{
    const joint={id:'J'+(i+1),name:'J'+(i+1),type:{R:'revolute',P:'prismatic',F:'fixed'}[type],origin:{xyz_m:origins[i],rpy_rad:zero()}};
    if(type!=='F'){
      joint.axis=axes[i];
      joint.limits=type==='R'?[-Math.PI*5/6,Math.PI*5/6]:[0,draft.template_id==='scara4'?m('stroke_mm'):draft.template_id==='cartesian3'?m(['x_stroke_mm','y_stroke_mm','z_stroke_mm'][i]):m('spacing_mm')];
    }
    if(estimateMass){
      const end=origins[i+1]??tip,span=Math.hypot(...end),length=Math.max(.06,span),radius=.03;
      const unit=span?end.map(v=>v/span):axes[i],mass=2000*Math.PI*radius**2*length;
      const parallel=mass*radius**2/2,perp=mass*(3*radius**2+length**2)/12;
      joint.components=[{name:'concept_body',mass_kg:mass,com_m:end.map(v=>v/2),inertia_kg_m2:unit.map((a,r)=>unit.map((b,c)=>(r===c?perp:0)+(parallel-perp)*a*b)),
        provenance:{source:'构型草稿概念估算',assumptions:['按当前安装跨度、半径 30 mm、等效密度 2000 kg/m³ 的均匀圆柱估算质量和质心惯量；非真实模组数据。']}}];
    }
    return joint;
  });
  const requirements=draft.requirements??{},known=['workpiece_mass_kg','tool_mass_kg'].filter(k=>typeof requirements[k]==='number');
  const installation=requirements.installation;
  const model={schema_name:'arm-design-model',schema_version:'1.0',name:template.label+' / '+draft.candidate_name.slice(0,140),
    joints,tip:{xyz_m:tip,rpy_rad:zero()},base_in_world:{xyz_m:zero(),rpy_rad:installation==='fixed_wall'?[0,Math.PI/2,0]:installation==='fixed_ceiling'?[Math.PI,0,0]:zero()},
    gravity_world_m_s2:[0,0,-9.81],
    provenance:{source:'用户确认的构型与参数草稿',assumptions:[
      '按 '+template.label+' 构造单臂固定基座概念轴系；尺寸取当前参数，不复用七轴示例的物理属性。',
      '关节限位是模板初值，不代表真实机械行程；轴系、尺寸、碰撞和承载需按实际设计验证。',
      ...(Object.values(draft.parameter_sources).includes('concept_assumption')?['部分尺寸是用户主动生成的概念初值；按需求作业距离分配比例，未证明任务覆盖。']:[]),
      ...(draft.template_id==='custom_serial'?['自定义骨架初始轴向按序交替，需在高级关节表核对实际机构轴系。']:[]),
      ...(installation&&!['fixed_floor','fixed_wall','fixed_ceiling'].includes(installation)?['部署描述保留在构型记录；当前仅计算固定基座单臂，不模拟移动底座或双臂耦合。']:[]),
      ...(installation&&installation!=='fixed_floor'?['安装朝向仅为模板初值，以当前 base_in_world 字段为准。']:[])]},
    configuration:{decision_id:draft.id,confirmed_at:draft.confirmed_at,template_id:draft.template_id,topology:'serial',joint_sequence:draft.joint_sequence,
      revision:draft.revision+1,source:draft.selection?'user_selection':'manual_template',candidate_name:draft.candidate_name,
      ...(draft.candidate_id?{candidate_id:draft.candidate_id}:{}),...(draft.selection?.execution?.input_sha256?{selection_input_sha256:draft.selection.execution.input_sha256}:{}),
      deployment:installation??'fixed_base_unspecified',parameter_mode:estimateMass||Object.values(draft.parameter_sources).includes('concept_assumption')?'concept':'manual',parameters:values,modified_geometry:false}};
  if(known.length||estimateMass)model.payload={mass_kg:known.reduce((sum,k)=>sum+requirements[k],0),com_in_tip_m:zero(),provenance:{source:'构型需求已知质量之和',assumptions:['仅计入已知工具和工件质量，未知部分未计入；质心初值在 TCP，后续以当前 payload 字段为准。']}};
  return model;
}
export function assertModelConfiguration(model){
  const config=model.configuration;if(!config)return;
  const template=CONFIGURATION_TEMPLATES[config.template_id];
  if(!template||config.template_id==='unsupported'||config.topology!=='serial')throw Error('当前计算仅支持已确认的单串联模型。');
  const actual=jointSequence(model);
  if(actual!==config.joint_sequence||(template.sequence&&actual!==template.sequence))throw Error('实际关节类型/数量与已确认构型不一致。');
  if(actual.replaceAll('F','').length>16)throw Error('当前联算最多支持 16 个活动关节。');
  if(config.template_id==='scara4'||config.template_id==='cartesian3'){
    // Evaluate axes in a common zero-pose frame; local RPY must not bypass topology checks.
    const mul=(A,B)=>A.map(row=>B[0].map((_,j)=>row.reduce((s,v,k)=>s+v*B[k][j],0)));
    let R=[[1,0,0],[0,1,0],[0,0,1]];
    const axes=model.joints.map(j=>{const [r,p,y]=j.origin.rpy_rad,c=Math.cos,s=Math.sin;
      R=mul(R,mul(mul([[c(y),-s(y),0],[s(y),c(y),0],[0,0,1]],[[c(p),0,s(p)],[0,1,0],[-s(p),0,c(p)]]),[[1,0,0],[0,c(r),-s(r)],[0,s(r),c(r)]]));
      const a=R.map(row=>row.reduce((n,v,k)=>n+v*j.axis[k],0)),l=Math.hypot(...a);return a.map(v=>v/l);});
    const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0);
    if(config.template_id==='scara4'&&axes.some(a=>Math.abs(dot(a,axes[0]))<1-1e-7))throw Error('SCARA 的旋转及升降轴应平行，请核对安装 RPY 和轴向。');
    if(config.template_id==='cartesian3'&&axes.some((a,i)=>axes.some((b,j)=>i!==j&&Math.abs(dot(a,b))>1e-7)))throw Error('直角坐标的三根移动轴应相互正交。');
  }
}
