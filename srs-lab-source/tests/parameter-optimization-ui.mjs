import test from 'node:test';
import assert from 'node:assert/strict';
import {optimizationInput} from './fixtures/optimization-input.mjs';
import {normalizeRequest,candidateModel} from '../../arm-parameter-optimization/scripts/lib/request.mjs';
import {prepareRequests} from '../server/module-specs.mjs';
import {hash} from '../../arm-kinematics-dynamics/scripts/lib/analyze.mjs';
import {makeDH} from '../../arm-parameter-optimization/scripts/lib/dh.mjs';

test('optimization UI submits the actual confirmed model, displays results and blocks adoption after edits',async()=>{
 const original=Object.fromEntries(['window','document','fetch','location','sessionStorage'].map(k=>[k,globalThis[k]])),raw=optimizationInput(),nodes={},controls=[];let submitted=null,adopted=0,visited='';
 let source={draft:raw.draft,model:raw.model};source.signature=JSON.stringify(source);
 const normalized=normalizeRequest(raw),entry={...candidateModel(normalized,[500,400])};entry.dh=makeDH(entry.model);entry.geometry_validation={status:'passed',fine:true,generator_review:{status:'passed'}};
 const row={id:'0123456789abcdef',verified:true,screen_feasible:true,parameters:{x_stroke_mm:500,y_stroke_mm:400},mass_kg:1,objectives:[1,.1,.1],coverage:1,minimum_sigma:1};
 const job={id:'00000000-0000-0000-0000-000000000001',status:'completed',stage:'优化完成',result:{baseline:{mass_kg:2,objectives:[2,.2,.2],failures:[]},recommended_id:row.id,verified:[row],candidates:[row],rechecks:[],failure_counts:{},scope:{capacity:'未提供能力'},alternatives:{lightweight:row.id}}};
 const decode=s=>s.replaceAll('&quot;','"').replaceAll('&#39;',"'").replaceAll('&lt;','<').replaceAll('&gt;','>').replaceAll('&amp;','&');
 const node=id=>({id,value:'',checked:false,textContent:'',get innerHTML(){return this.html??'';},set innerHTML(html){this.html=html;if(id==='content')mount(html);}});
 const mount=html=>{for(const id of Object.keys(nodes))if(id!=='content')delete nodes[id];controls.length=0;for(const m of html.matchAll(/id="([^"]+)"/g))nodes[m[1]]=node(m[1]);
 for(const m of [...html.matchAll(/<input\b([^>]*)>/g)].map(x=>({attrs:x[1],text:null})).concat([...html.matchAll(/<textarea\b([^>]*)>([\s\S]*?)<\/textarea>/g)].map(x=>({attrs:x[1],text:x[2]})))){
 const attrs=Object.fromEntries([...m.attrs.matchAll(/([\w-]+)="([^"]*)"/g)].map(a=>[a[1],decode(a[2])]));const control=attrs.id?nodes[attrs.id]:{};Object.assign(control,{name:attrs.name,value:m.text==null?attrs.value??'':decode(m.text),checked:/\bchecked\b/.test(m.attrs)});controls.push(control);}
 if(nodes.optimizationForm)nodes.optimizationForm.elements=controls;};
 nodes.content=node('content');globalThis.document={getElementById:id=>nodes[id]??null,querySelectorAll:()=>[]};globalThis.location={hash:'#optimization'};globalThis.sessionStorage={getItem:()=>null,setItem(){}};
 globalThis.window={ModuleDesignPage:{optimizationSource:()=>structuredClone(source),adoptOptimization:(value,signature)=>{assert.equal(signature,source.signature);assert.equal(value.dh.verification.passed,true);adopted++;}}};
 globalThis.fetch=async(url,options)=>{if(options){submitted=JSON.parse(options.body);return {ok:true,json:async()=>({ok:true,job})};}return {ok:true,json:async()=>url.includes('/adopt')?entry:{ok:true,job}};};
 try{
  const {ParameterOptimizationPage:page}=await import('../dist/parameter-optimization-page.mjs?ui-test');nodes.content.innerHTML=page.html();page.bind({go:view=>visited=view});await new Promise(r=>setImmediate(r));
  assert.match(nodes.content.innerHTML,/<details><summary>高级设置/);assert.equal(controls.some(c=>c.name==='points'),false);assert.equal(controls.find(c=>c.name==='trajectory_count').value,'100');
  await nodes.optimizationForm.onsubmit({preventDefault(){}});assert.equal(submitted.draft.id,raw.draft.id);assert.equal(submitted.model.configuration.template_id,'cartesian3');assert.equal(submitted.task.mode,'random');assert.equal(submitted.task.trajectory_count,100);assert.equal(submitted.task.waypoints_world_m,undefined);assert.equal(submitted.concept_assumptions,true);assert.equal(submitted.safety.limit_mode,'keep');
  nodes.optTrajectoryMode.onchange({target:{value:'manual'}});nodes.optReference.onclick();controls.push({name:'limit_mode',value:'optimize'});await nodes.optimizationForm.onsubmit({preventDefault(){}});assert.equal(submitted.task.mode,'manual');assert.equal(submitted.safety.limit_mode,'optimize');assert.equal(submitted.task.waypoints_world_m.length,3);
  await nodes.optRefresh.onclick();assert.ok(nodes.optAdopt);assert.ok(nodes.optAdoptTop);await nodes.optAdoptTop.onclick();assert.equal(adopted,1);assert.equal(visited,'specs');source={...source,signature:'changed'};await nodes.optAdopt.onclick();assert.equal(adopted,1);assert.match(nodes.content.innerHTML,/当前工程参数已变化/);
 }finally{for(const [k,v]of Object.entries(original)){if(v===undefined)delete globalThis[k];else globalThis[k]=v;}}
});

test('adoption prepares all three Skill inputs before committing and renders optimized dimensions',async()=>{
 const original=Object.fromEntries(['document','localStorage','fetch'].map(k=>[k,globalThis[k]]));let cleared=0,applied;
 globalThis.document={getElementById:()=>null,querySelectorAll:()=>[]};globalThis.localStorage={getItem:()=>null,setItem(){}};
 globalThis.fetch=async(url,options)=>{assert.equal(url,'/api/module-specs');const body=JSON.parse(options.body);assert.equal(body.prepare_only,true);const requests=prepareRequests(body.design_model);return {ok:true,json:async()=>({ok:true,requests,modelHash:hash(requests.motion.design_model)})};};
 try{const {ModuleDesignPage:page}=await import('../dist/module-design-page.mjs?optimization-adopt');page.bind({clear:()=>cleared++,render(){},go(){},apply:data=>{applied=data;}});
  const raw=optimizationInput();page.acceptConfiguration(raw.draft);const source=page.optimizationSource(),input=normalizeRequest({...raw,model:null}),entry=candidateModel(input,[500,400]);
  entry.model.joints[0].limits=[.05,.45];
  await assert.rejects(page.adoptOptimization(entry,source.signature),/几何/);entry.geometry_validation={status:'passed',fine:true,generator_review:{status:'passed'}};
  await page.adoptOptimization(entry,source.signature,{job_id:'test-job',candidate_id:'test-candidate'});
  assert.equal(page.projectRecord().model.configuration.template_id,'cartesian3');assert.equal(page.projectRecord().draft.parameters.x_stroke_mm,500);assert.equal(page.modelContext().ready,true);assert.ok(page.projectRecord().history.length);assert.ok(cleared>=2);
  for(const key of ['statics','workspace','motion']){assert.equal(applied.requests[key].design_model.configuration.parameters.x_stroke_mm,500);assert.equal(applied.requests[key].design_model.joints.length,3);assert.deepEqual(applied.requests[key].design_model.joints[0].limits,[.05,.45]);assert.deepEqual(applied.requests[key].design_model.joints[0].mechanical_limits,[0,.5]);assert.deepEqual(applied.requests[key].design_model,applied.requests.motion.design_model);}
  assert.equal(page.modelContext().model_sha256,applied.modelHash);
  assert.match(page.specsHTML(),/当前使用的综合优化参数/);assert.match(page.specsHTML(),/综合优化结果（概念估算）/);assert.match(page.specsHTML(),/已同步：静力学、空间分析、动力学/);assert.match(page.specsHTML(),/test-candidate/);
  await assert.rejects(page.adoptOptimization(entry,source.signature),/已过期/);
 }finally{for(const [k,v]of Object.entries(original)){if(v===undefined)delete globalThis[k];else globalThis[k]=v;}}
});

test('failed input preparation does not replace the project or clear existing consumer inputs',async()=>{
 const original=Object.fromEntries(['document','localStorage','fetch'].map(k=>[k,globalThis[k]]));let cleared=0,applied=0;
 globalThis.document={getElementById:()=>null,querySelectorAll:()=>[]};globalThis.localStorage={getItem:()=>null,setItem(){}};
 globalThis.fetch=async()=>({ok:false,json:async()=>({error:'test preparation failure'})});
 try{const {ModuleDesignPage:page}=await import('../dist/module-design-page.mjs?optimization-failed-sync');page.bind({clear:()=>cleared++,render(){},go(){},apply:()=>applied++});
  const raw=optimizationInput();page.acceptConfiguration(raw.draft);const source=page.optimizationSource(),before=structuredClone(page.projectRecord()),count=cleared,entry=candidateModel(normalizeRequest({...raw,model:null}),[500,400]);
  entry.geometry_validation={status:'passed',fine:true,generator_review:{status:'passed'}};await assert.rejects(page.adoptOptimization(entry,source.signature),/同步失败/);assert.deepEqual(page.projectRecord(),before);assert.equal(cleared,count);assert.equal(applied,0);assert.equal(page.analysisBusy(),false);
 }finally{for(const [k,v]of Object.entries(original)){if(v===undefined)delete globalThis[k];else globalThis[k]=v;}}
});
