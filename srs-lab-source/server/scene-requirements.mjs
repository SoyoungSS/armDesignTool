// Server-owned execution scope and object-task requirements; Agent cannot relax them.
export function taskRequirements(input,previous=null){
 const description=[input.description,input.success_criteria,input.additional_notes].filter(Boolean).join('\n');
 const scope=input.execution_scope??'task';
 if(scope==='load_proxy')return {execution_scope:scope,kind:'load_proxy'};
 const transfer=/分拣|搬运|抓放|抓取|取放|码垛|摆放|依次摆|(?:将|把).*(?:物品|物体|方块|正方体).*(?:摆在|放到|放在)|pick.?and.?place|sort(?:ing)?\b/i.test(description);
 if(!transfer){
  if(previous&&/速度|减半|负载改|物体改|节拍|加快|慢一点/.test(description)){
   const prior=previous.task_requirements?.kind==='object_transfer'?previous.task_requirements:taskRequirements({...previous,execution_scope:scope});
   const mass=description.match(/(\d+(?:\.\d+)?)\s*(?:kg|公斤|千克)/i);
   return {...prior,execution_scope:scope,...(mass&&prior.kind==='object_transfer'?{maximum_object_mass_kg:Number(mass[1])}:{})};
  }
  return {execution_scope:scope,kind:'generic'};
 }
 const numerals={'一':1,'二':2,'两':2,'三':3,'四':4,'五':5,'六':6,'七':7,'八':8,'九':9,'十':10};
 const count=description.match(/([1-9]\d?|[一二两三四五六七八九十])\s*[个件块]\s*(?:杂乱|散放|待分拣|小|桌面上)?\s*的?\s*(?:物品|物体|方块|正方体|货物|快递|箱|包裹)/)??description.match(/([1-9]\d?)\s*(?:objects?|items?|cubes?|parcels?)/i);
 const mass=description.match(/(\d+(?:\.\d+)?)\s*(?:kg|公斤|千克)/i);
 return {execution_scope:scope,kind:'object_transfer',tcp_site:'tool_frame',object_count:count?(numerals[count[1]]??Number(count[1])):1,...(mass?{maximum_object_mass_kg:Number(mass[1])}:{}),ordered:true};
}
export function assertExecutionScope(scope,input){
 if((input.execution_scope??'task')==='task'&&scope!=='task')throw Object.assign(Error('用户要求实际场景任务，不能自动降级为固定配重或高处摆动的载荷代理。请实现物品搬运，或报告具体不可执行原因。'),{code:'INVALID_AGENT_RESULT'});
}
export function completionSummary(input,result){
 if(!result)return null;
 const scope=result.simulation_scope??result.measured?.evaluation?.scope;
 const required=input.task_requirements??taskRequirements(input),proxy=scope==='load_proxy';
 const acceptance=result.measured?.task_acceptance;
 const verified=!proxy&&result.measured?.status==='passed'&&(required.kind!=='object_transfer'||acceptance?.status==='passed');
 return {scope:scope??'unknown',task_verified:verified,proxy_completed:proxy&&result.measured?.status==='passed',request_fulfilled:proxy?input.execution_scope==='load_proxy'&&result.measured?.status==='passed':verified,
  label:proxy?'载荷代理试算完成，未完成物品搬运等原场景任务':verified?'任务验收通过':'任务未通过或尚无独立验收证据'};
}

export function sceneAgentTimeout(input,operation,env=process.env){
 const requirements=input.task_requirements??taskRequirements(input);
 return Number(env.ARM_SCENE_AGENT_TIMEOUT_MS||(operation==='scene.prepare'&&requirements.kind==='object_transfer'?Math.min(900000,300000+60000*requirements.object_count):300000));
}
