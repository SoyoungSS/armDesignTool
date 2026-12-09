"""Portable object-transfer acceptance schema (no simulator dependency)."""
import math

def errors(contract):
    requirements=contract.get('task_requirements',{})
    spec=contract.get('task_acceptance')
    required=requirements.get('kind')=='object_transfer'
    if required and contract.get('simulation_scope')!='task':
        return ['Object transfer cannot be replaced by a load proxy']
    if not spec:
        return ['Object transfer requires independent task_acceptance'] if required else []
    if not isinstance(spec,dict) or spec.get('kind')!='object_transfer':
        return ['Unsupported task_acceptance kind']
    issues=[]
    if not isinstance(spec.get('tcp_site'),str) or not spec['tcp_site']:issues.append('task_acceptance needs tcp_site')
    if requirements.get('tcp_site') and spec.get('tcp_site')!=requirements['tcp_site']:issues.append('Use the original robot TCP site')
    objects=spec.get('objects')
    if not isinstance(objects,list) or not 1<=len(objects)<=50:return issues+['Define 1–50 dynamic transfer objects']
    if required and len(objects)!=requirements.get('object_count'):issues.append('Object count differs from the requested task')
    names=[];grips=[]
    for item in objects:
        if not isinstance(item,dict):issues.append('Object spec must be an object');continue
        for key in ['body','support_geom','grasp_equality']:
            if not isinstance(item.get(key),str) or not item[key]:issues.append('Object requires '+key)
        names.append(item.get('body'));grips.append(item.get('grasp_equality'))
        for key in ['target_position_m','grasp_offset_tcp_m']:
            v=item.get(key)
            if not isinstance(v,list) or len(v)!=3 or not all(isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x) for x in v):issues.append('Object needs finite '+key)
        offset=item.get('grasp_offset_tcp_m')
        if isinstance(offset,list) and len(offset)==3 and all(isinstance(x,(int,float)) and math.isfinite(x) for x in offset) and sum(x*x for x in offset)>.05**2:issues.append('Ideal capture offset cannot exceed 50 mm from the TCP')
    if len(set(names))!=len(names) or len(set(grips))!=len(grips):issues.append('Object bodies and grasp equalities must be unique')
    bounds={'position_tolerance_m':(.0001,.02),'capture_tolerance_m':(.0001,.01),'lift_height_m':(.01,.2),'minimum_transport_m':(.01,1.),'stable_s':(.2,5.),'linear_speed_max_m_s':(.001,.03),'angular_speed_max_rad_s':(.01,.3),'max_tilt_rad':(.01,.2)}
    for key,(lo,hi) in bounds.items():
        value=spec.get(key)
        if not isinstance(value,(int,float)) or isinstance(value,bool) or not math.isfinite(value) or not lo<=value<=hi:issues.append(f'task_acceptance.{key} must be within [{lo}, {hi}]')
    return issues
