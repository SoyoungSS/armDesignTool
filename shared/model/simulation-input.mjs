// One public-model adapter shared by export and optimization geometry checks.
import {invalid} from '../contracts/validate.mjs';
import {validateDesignModel,collectAssumptions} from './design-model.mjs';
import {hash} from '../../arm-kinematics-dynamics/scripts/lib/analyze.mjs';
const supportedTargets=new Set(['urdf','ros1','mujoco','isaac']);
const validName=/^[A-Za-z][A-Za-z0-9_]{0,63}$/;
const reservedNames=new Set(['tip','tool_fixed','world_fixed','tool_frame','world','base_link']);
const positive=value=>typeof value==='number'&&Number.isFinite(value)&&value>0;

export function simulationInput({design_model:model,robot_name,targets,limits,density_kg_m3}={}){
  validateDesignModel(model);
  if(typeof robot_name!=='string'||!validName.test(robot_name))invalid('robot_name','模型文件名须以英文字母开头，且仅使用英文字母、数字和下划线');
  if(!Array.isArray(targets)||!targets.length||targets.length>4||new Set(targets).size!==targets.length||targets.some(x=>!supportedTargets.has(x))){
    invalid('targets','请选择有效的导出格式');
  }
  if(density_kg_m3!==undefined&&!positive(density_kg_m3))invalid('density_kg_m3','估算密度须为正数');

  const names=new Set(model.joints.map(joint=>joint.name));
  const mapping=Object.create(null);
  const drives={};
  const exportComponents=(components=[])=>components.filter(component=>component.mass_kg>0).map(component=>({
    name:component.name,mass_kg:component.mass_kg,com_m:component.com_m,
    ...(component.inertia_kg_m2?{inertia_kg_m2:component.inertia_kg_m2,inertia_frame:'link'}:{}),
  }));
  const baseComponents=exportComponents(model.base_components);
  const joints=model.joints.map((joint,index)=>{
    let name=joint.name;
    if(!validName.test(name)||reservedNames.has(name)){
      name='Joint_'+(index+1);
      while(names.has(name))name+='_';
      names.add(name);
    }
    mapping[joint.id]=name;
    const {type,origin,axis,limits:range,components}=joint;
    const output={name,type,origin,components:exportComponents(components)};
    if(type!=='fixed'){
      const supplied=Object.hasOwn(limits??{},joint.id)?limits[joint.id]:null;
      const effort=joint.simulation_limits?.effort??supplied?.effort;
      const velocity=joint.simulation_limits?.velocity??supplied?.velocity;
      if(!positive(effort)||!positive(velocity))invalid('limits.'+joint.id,joint.name+' 的输出与速度上限须为正数');
      drives[name]={effort,velocity};
      Object.assign(output,{axis,limits:range,...(joint.mechanical_limits?{mechanical_limits:[...joint.mechanical_limits]}:{})});
    }
    return output;
  });
  const payload=model.payload?.mass_kg>0?{
    mass_kg:model.payload.mass_kg,com_in_tip_m:model.payload.com_in_tip_m,separate_mass_confirmed:true,
  }:undefined;
  const dimensions=model.simulation_dimensions?structuredClone(model.simulation_dimensions):undefined;
  if(dimensions?.joints)dimensions.joints=Object.fromEntries(Object.entries(dimensions.joints).map(([id,value])=>[mapping[id],value]));
  if(dimensions?.links)dimensions.links=Object.fromEntries(Object.entries(dimensions.links).map(([id,value])=>[id==='base_link'?id:mapping[id.slice(0,-5)]+'_link',value]));
  return {
    schema_version:'1.0',model:{name:robot_name,joints,tip:model.tip},drives,
    ...(dimensions?{dimensions}:{}),
    installation:{base_in_world:model.base_in_world,gravity_world_m_s2:model.gravity_world_m_s2},
    physics:{payload,components:{base_link:baseComponents},...(!baseComponents.length?{fixed_base_massless:true}:{}),...(density_kg_m3===undefined?{}:{estimation:{method:'uniform_density',density_kg_m3}})},
    export:{mode:density_kg_m3===undefined?'strict':'concept',targets},
    metadata:{design_model_sha256:hash(model),...(model.configuration?{configuration:structuredClone(model.configuration)}:{}),normalization_assumptions:[
      ...collectAssumptions(model),
      'Source web model: '+model.name,
      'The base is fixed to world; its installation pose is preserved.',
      ...(!baseComponents.length?['No base mass properties supplied: fixed base mass is omitted; moving-body mass properties remain required.']:[]),
      'Joint ID to exported name: '+JSON.stringify(mapping),
      ...(payload?['The web model payload is an additional tip mass.']:[]),
    ]},
  };
}

