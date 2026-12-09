import {CONFIGURATION_TEMPLATES,validateConfigurationDraft,fillConceptParameters,buildConfigurationModel} from '../../../shared/model/configuration.mjs';
import {validateDesignModel} from '../../../shared/model/design-model.mjs';
import {assertJSON,invalid} from '../../../shared/contracts/validate.mjs';
import {hash} from '../../../arm-kinematics-dynamics/scripts/lib/analyze.mjs';
export const fail=(path,message)=>invalid(path,message);
export function number(v,p,lo,hi){if(typeof v!=='number'||!Number.isFinite(v)||v<lo||v>hi)fail(p,`应为 ${lo}–${hi} 范围内的数值`);return v;}
const vector=(v,p)=>{if(!Array.isArray(v)||v.length!==3)fail(p,'须为三个 SI 数值');return v.map((x,i)=>number(x,p+'.'+i,-10000,10000));};
const object=(v,p,allowed)=>{if(!v||typeof v!=='object'||Array.isArray(v))fail(p,'须为对象');for(const key of Object.keys(v))if(!allowed.includes(key))fail(p+'.'+key,'未知字段');};
export const sourceHash=source=>hash({draft:source.draft,model:source.model??null});
export function normalizeRequest(raw){
 assertJSON(raw);object(raw,'$', ['draft','model','ranges','task','settings','capacities','concept_assumptions','safety']);
 validateConfigurationDraft(raw.draft);const draft=structuredClone(raw.draft),template=CONFIGURATION_TEMPLATES[draft.template_id];
 if(draft.template_id==='unsupported')fail('draft','当前仅支持固定基座单串联构型');
 if(raw.concept_assumptions!==true)fail('concept_assumptions','请明确接受概念尺寸与质量估算，或等待真实物理属性优化适配');
 const filled=fillConceptParameters(draft);let nominal=buildConfigurationModel(filled,{estimateMass:true});
 if(raw.model){validateDesignModel(raw.model);const c=raw.model.configuration;
  if(c?.decision_id!==draft.id||c.template_id!==draft.template_id||c.joint_sequence!==draft.joint_sequence)fail('model','模型与已确认构型不一致');
  for(let i=0;i<nominal.joints.length;i++)if(hash({origin:nominal.joints[i].origin,axis:nominal.joints[i].axis??null})!==hash({origin:raw.model.joints[i].origin,axis:raw.model.joints[i].axis??null}))fail('model','高级关节轴系已修改，请先按当前构型尺寸生成对应关节表；本版不覆盖自定义几何');
  if(hash(nominal.tip)!==hash(raw.model.tip))fail('model.tip','TCP 几何与当前模板不一致');
  nominal=structuredClone(raw.model);
 }
 if(!raw.ranges||typeof raw.ranges!=='object'||Array.isArray(raw.ranges))fail('ranges','请设置尺寸搜索范围');
 const keys=Object.keys(raw.ranges);if(keys.length<1||keys.length>6)fail('ranges','每次优化 1–6 个尺寸');
 const ranges={};for(const key of keys){if(!template.fields.some(f=>f.key===key))fail('ranges.'+key,'不属于当前构型');const r=raw.ranges[key];if(!Array.isArray(r)||r.length!==2)fail('ranges.'+key,'需要下界和上界');const min=template.fields.find(f=>f.key===key).minimum;const lo=number(r[0],key,Math.max(min,1),10000),hi=number(r[1],key,Math.max(min,1),10000);if(lo>=hi)fail(key,'上界必须大于下界');ranges[key]=[lo,hi];}
 const t=raw.task;object(t,'task',['mode','trajectory_count','random_seed','dexterity','description','base_in_world','waypoints_world_m','orientation_world_rpy_rad','region_points_world_m','initial_q','move_s','hold_s','payload_kg','payload_com_m','payload_radius_m','density_kg_m3','minimum_sigma','minimum_coverage','minimum_clearance_m','proxy_radius_m','obstacles','uncertainty_fraction','velocity_R','velocity_P','acceleration_R','acceleration_P']);
 const mode=t.mode??'manual';if(!['manual','random'].includes(mode))fail('task.mode','请选择自动随机或指定任务模式');
 if(mode==='manual'&&(!Array.isArray(t.waypoints_world_m)||t.waypoints_world_m.length<2||t.waypoints_world_m.length>8))fail('task.waypoints_world_m','提供 2–8 个按顺序执行的世界坐标任务点');
 const task={mode,trajectory_count:mode==='random'?number(t.trajectory_count??100,'trajectory_count',2,300):1,random_seed:number(t.random_seed??raw.settings?.seed??42,'random_seed',0,4294967295),description:String(t.description??'').slice(0,4000),waypoints_world_m:(mode==='random'?[]:t.waypoints_world_m).map((p,i)=>vector(p,'waypoints.'+i)),region_points_world_m:(t.region_points_world_m??[]).map((p,i)=>vector(p,'region.'+i)),orientation_world_rpy_rad:t.orientation_world_rpy_rad==null?null:vector(t.orientation_world_rpy_rad,'orientation'),
 move_s:number(t.move_s??3,'task.move_s',.5,30),hold_s:number(t.hold_s??1,'task.hold_s',0,10),payload_kg:number(t.payload_kg??nominal.payload?.mass_kg??0,'task.payload_kg',0,100),payload_com_m:vector(t.payload_com_m??nominal.payload?.com_in_tip_m??[0,0,0],'payload_com_m'),payload_radius_m:number(t.payload_radius_m??.05,'payload_radius_m',.001,1),
 density_kg_m3:number(t.density_kg_m3??2000,'density',100,20000),minimum_sigma:number(t.minimum_sigma??.02,'minimum_sigma',0,1),minimum_coverage:number(t.minimum_coverage??1,'minimum_coverage',.1,1),minimum_clearance_m:number(t.minimum_clearance_m??.005,'clearance',0,.2),proxy_radius_m:number(t.proxy_radius_m??.01,'proxy_radius',.001,.1),uncertainty_fraction:number(t.uncertainty_fraction??.2,'uncertainty',0,.5),
 velocity_R:number(t.velocity_R??1.5,'velocity_R',.01,20),velocity_P:number(t.velocity_P??.3,'velocity_P',.001,5),acceleration_R:number(t.acceleration_R??4,'acceleration_R',.01,100),acceleration_P:number(t.acceleration_P??1,'acceleration_P',.001,20)};
 const dex=t.dexterity??{};object(dex,'task.dexterity',['grid_steps','orientations']);
 task.dexterity={grid_steps:number(dex.grid_steps??3,'dexterity.grid_steps',2,4),orientations:number(dex.orientations??8,'dexterity.orientations',2,12)};
 if(!Object.values(task.dexterity).every(Number.isInteger))fail('task.dexterity','网格步数和朝向数量须为整数');
 if(!Number.isInteger(task.trajectory_count)||!Number.isInteger(task.random_seed))fail('task.random','轨迹条数和随机种子须为整数');
 if(mode==='random'&&task.orientation_world_rpy_rad)fail('task.orientation','随机综合测试采用位置轨迹；固定工具朝向请切换指定任务模式');
 if(task.region_points_world_m.length>24)fail('region','区域检查最多 24 个点');
 const base=t.base_in_world??nominal.base_in_world??{xyz_m:[0,0,0],rpy_rad:[0,0,0]};object(base,'base_in_world',['xyz_m','rpy_rad']);task.base_in_world={xyz_m:vector(base.xyz_m,'base.xyz_m'),rpy_rad:vector(base.rpy_rad,'base.rpy_rad')};
 const active=nominal.joints.filter(j=>j.type!=='fixed');if(active.length<1||active.length>16)fail('model','需要 1–16 个活动关节');
 if(t.initial_q!=null){if(!Array.isArray(t.initial_q)||t.initial_q.length!==active.length)fail('initial_q','数量须与活动关节一致');task.initial_q=t.initial_q.map((v,i)=>number(v,'initial_q',...active[i].limits));}
 task.obstacles=(t.obstacles??[]).map((o,i)=>{object(o,'obstacle.'+i,['center_m','radius_m']);return {center_m:vector(o.center_m,'obstacle.center'),radius_m:number(o.radius_m,'obstacle.radius',.001,5)};});if(task.obstacles.length>12)fail('obstacles','最多 12 个球形障碍');
 if((task.move_s+task.hold_s)*(task.waypoints_world_m.length-1)>90)fail('task','本轮测试总周期限制为 90 秒，请减少任务点或节拍');
 const s=raw.settings??{};object(s,'settings',['budget','seed','step_mm','reference_effort_R','reference_effort_P','refinement_tolerance']);
 const settings={budget:number(s.budget??48,'budget',12,192),seed:number(s.seed??42,'seed',0,4294967295),step_mm:number(s.step_mm??5,'step_mm',1,50),reference_effort_R:number(s.reference_effort_R??50,'reference_effort_R',.01,100000),reference_effort_P:number(s.reference_effort_P??500,'reference_effort_P',.01,100000),refinement_tolerance:number(s.refinement_tolerance??.05,'refinement_tolerance',.005,.2)};
 if(!Number.isInteger(settings.budget)||!Number.isInteger(settings.seed))fail('settings','预算和随机种子须为整数');
 let capacities=null;if(raw.capacities!=null){object(raw.capacities,'capacities',active.map(j=>j.id));capacities={};for(const j of active){const c=raw.capacities[j.id];object(c,'capacities.'+j.id,['peak','continuous']);capacities[j.id]={peak:number(c.peak,'peak',.001,100000),continuous:number(c.continuous,'continuous',.001,100000)};if(c.continuous>c.peak)fail('capacities.'+j.id,'连续能力不得大于峰值能力');}}
 const g=raw.safety??{};object(g,'safety',['limit_mode','minimum_range_fraction','minimum_dexterity_retention','range_samples']);
 const safety={limit_mode:g.limit_mode??'keep',minimum_range_fraction:number(g.minimum_range_fraction??.5,'safety.minimum_range_fraction',.25,1),minimum_dexterity_retention:number(g.minimum_dexterity_retention??.8,'safety.minimum_dexterity_retention',0,1),range_samples:number(g.range_samples??48,'safety.range_samples',8,512)};
 if(!['keep','optimize'].includes(safety.limit_mode)||!Number.isInteger(safety.range_samples))fail('safety','请选择保持原限位或允许优化工作限位，并使用整数采样预算');
 const source={draft,model:raw.model??null},input={draft:filled,model:nominal,ranges,task,settings,capacities,safety,concept_assumptions:true};
 return {...input,source_sha256:sourceHash(source),input_sha256:hash(input),dimension_keys:keys};
}
export function candidateModel(input,values,{heavy=false}={}){
 const draft=structuredClone(input.draft);for(let i=0;i<input.dimension_keys.length;i++){const key=input.dimension_keys[i];draft.parameters[key]=values[i];draft.parameter_sources[key]='optimization_concept';}
 const model=buildConfigurationModel(draft,{estimateMass:true}),prior=input.model;
 model.base_in_world=structuredClone(input.task.base_in_world);model.gravity_world_m_s2=prior.gravity_world_m_s2??[0,0,-9.81];model.configuration.revision=Math.max(draft.revision,prior.configuration?.revision??0)+1;
 if(prior.simulation_dimensions)model.simulation_dimensions=structuredClone(prior.simulation_dimensions);
 const factor=heavy?1+input.task.uncertainty_fraction:1;
 model.joints.forEach((j,i)=>{const old=prior.joints[i];j.id=old.id;j.name=old.name;if(old.limits&&j.type===old.type){const physical=j.type==='prismatic'&&input.draft.template_id!=='custom_serial'?j.limits:old.mechanical_limits??old.limits;j.mechanical_limits=[...physical];j.limits=[Math.max(old.limits[0],physical[0]),Math.min(old.limits[1],physical[1])];if(input._working_limits?.[j.id])j.limits=[...input._working_limits[j.id]];if(j.limits[0]<physical[0]||j.limits[1]>physical[1]||j.limits[0]>=j.limits[1])fail('working_limits','工作限位超出机械范围');}if(old.simulation_limits)j.simulation_limits=structuredClone(old.simulation_limits);
 if(j.type==='prismatic'){
  const length=Math.max(.01,j.mechanical_limits[1]-j.mechanical_limits[0]),radius=.03,mass=2000*Math.PI*radius**2*length,u=j.axis;
  const axial=mass*radius**2/2,perp=mass*(3*radius**2+length**2)/12;
  j.components=[{name:'concept_travel_body',mass_kg:mass,com_m:u.map(x=>x*length/2),inertia_kg_m2:u.map((a,r)=>u.map((b,c)=>(r===c?perp:0)+(axial-perp)*a*b)),provenance:{source:'综合优化移动轴概念估算',assumptions:['按全部行程长度、半径30 mm的等效移动圆柱估算；不代表真实导轨/滑块质量分配，固定轨道不另计入运动体。']}}];
 }
 for(const c of j.components){const ratio=input.task.density_kg_m3/2000*factor;c.mass_kg*=ratio;c.inertia_kg_m2=c.inertia_kg_m2.map(row=>row.map(x=>x*ratio));c.provenance.assumptions.push('综合优化统一概念密度 '+input.task.density_kg_m3+' kg/m³'+(heavy?'，高载荷误差工况':''));}});
 model.payload={mass_kg:input.task.payload_kg*factor,com_in_tip_m:[...input.task.payload_com_m],provenance:{source:'综合参数优化任务',assumptions:['附加工具与工件合计质量；惯量采用声明的等效球半径。']}};
 if(prior.base_components)model.base_components=structuredClone(prior.base_components);
 model.provenance.assumptions.push('本轮采用统一圆柱运动体质量/惯量重新估算，原真实模组物理属性未用于本次尺寸优化；尺寸不代表工程验收。');
 model.configuration.parameter_mode='concept';draft.parameters={...model.configuration.parameters};draft.revision=model.configuration.revision;draft.generated_parameters=JSON.stringify(draft.parameters);draft.status='model_generated';
 validateDesignModel(model,{require:'inertial_properties'});return {model,draft};
}
