import test from 'node:test';
import assert from 'node:assert/strict';
import {prepareRequests} from '../server/module-specs.mjs';
import {hash} from '../../arm-kinematics-dynamics/scripts/lib/analyze.mjs';
import {createConfigurationDraft} from '../../shared/model/configuration.mjs';

test('user confirms a candidate, generates matching parameters, persists drafts and restores history without automatic seven-axis loading',async()=>{
 const original={document:globalThis.document,location:globalThis.location,fetch:globalThis.fetch,localStorage:globalThis.localStorage};
 const storage=new Map(),nodes={},fields=[];let view='specs',cleared=0,applied=null,posts=[];
 globalThis.localStorage={getItem:key=>storage.get(key)??null,setItem:(key,value)=>storage.set(key,value)};
 globalThis.location={hash:'#specs'};
 const decode=s=>String(s??'').replaceAll('&quot;','"').replaceAll('&amp;','&').replaceAll('&#39;',"'").replaceAll('&lt;','<').replaceAll('&gt;','>');
 const node=id=>({id,value:'',textContent:'',files:[],elements:id==='selectionForm'?[{name:'scenario',value:'桌面取放'}]:undefined});
 const mount=html=>{
   for(const key of Object.keys(nodes))if(key!=='content')delete nodes[key];fields.length=0;
   for(const m of html.matchAll(/id="([^"]+)"/g))nodes[m[1]]=node(m[1]);
   for(const m of html.matchAll(/<input\b([^>]*)>/g)){
    const attrs=Object.fromEntries([...m[1].matchAll(/([\w-]+)="([^"]*)"/g)].map(a=>[a[1],decode(a[2])]));
    if(attrs.id&&nodes[attrs.id])nodes[attrs.id].value=attrs.value??'';
    const control={value:attrs.value??'',dataset:{}};
    if(attrs['data-configuration-parameter'])control.dataset.configurationParameter=attrs['data-configuration-parameter'];
    if(attrs['data-module-field'])control.dataset.moduleField=attrs['data-module-field'];fields.push(control);
   }
   return html;
 };
 nodes.content={get innerHTML(){return this.html??'';},set innerHTML(value){this.html=mount(value);}};
 globalThis.document={getElementById:id=>nodes[id]??null,querySelectorAll:selector=>selector==='[data-module-field]'?fields.filter(c=>c.dataset.moduleField):selector==='[data-configuration-parameter]'?fields.filter(c=>c.dataset.configurationParameter):[]};
 const candidate={id:'C4',name:'四轴 SCARA',status:'conditional',configuration:{arm_dof:4,axis_layout:'SCARA',elbow:null,wrist:'R',drive_layout:null,sensing_control:null,deployment:'固定安装'},fit_reasons:['平面作业'],tradeoffs:[],constraint_checks:[],evidence:[],pending_validations:['验证尺寸']};
 const selection={ok:true,input:{scenario:'桌面取放',reach_mm:500,tool_mass_kg:.2,workpiece_mass_kg:.1},execution:{input_sha256:'a'.repeat(64),executed_at:'test',sources:[]},result:{outcome:'shortlist',requirements:[],candidates:[candidate],open_questions:[],validation_plan:[],conclusion:'比较后人工选择',sources_read:[]}};
 globalThis.fetch=async(url,options)=>{
  if(!options)return {ok:true,json:async()=>({configured:true})};
  posts.push(url);
  if(url==='/api/configuration-selection')return {ok:true,json:async()=>selection};
  const input=JSON.parse(options.body);assert.equal(input.prepare_only,true);
  const requests=prepareRequests(input.design_model);return {ok:true,json:async()=>({ok:true,requests,modelHash:hash(requests.motion.design_model)})};
 };
 try{
  const {ModuleDesignPage:page}=await import('../dist/module-design-page.mjs?handoff-ui');
  const {ConfigurationSelectionPage:choose}=await import('../dist/configuration-selection-page.mjs?handoff-ui');
  let html='';
  const render=()=>{html=mount(view==='specs'?page.specsHTML():choose.html());page.bind(hooks);if(view==='configuration')choose.bind({confirm:draft=>{page.acceptConfiguration(draft);hooks.go('specs');}});};
  const hooks={render,go:next=>{view=next;location.hash='#'+next;render();},clear:()=>{cleared++;applied=null;},apply:data=>{applied=data;},download(){}};
  render();await new Promise(resolve=>setImmediate(resolve));assert.equal(posts.length,0);assert.equal(page.projectRecord().model,null);assert.doesNotMatch(html,/data-module-field="j0/);
  hooks.go('configuration');await new Promise(resolve=>setImmediate(resolve));await nodes.selectionForm.onsubmit({preventDefault(){}});
  assert.ok(nodes.selectionConfirm);assert.equal(page.projectRecord().model,null);
  nodes.selectionCandidate.onchange({target:{value:'C4'}});nodes.selectionTemplate.onchange({target:{value:'scara4'}});nodes.selectionConfirm.onclick();
  assert.equal(view,'specs');assert.equal(page.projectRecord().draft.joint_sequence,'RRPR');assert.ok(Object.values(page.projectRecord().draft.parameters).every(v=>v===''));
  nodes.moduleConceptDraft.onclick();assert.equal(page.projectRecord().model.joints.length,4);assert.equal(page.projectRecord().model.joints[2].type,'prismatic');assert.doesNotMatch(html,/data-module-field="j4/);
  await nodes.moduleApply.onclick();assert.equal(applied.requests.workspace.design_model.joints.length,4);assert.equal(page.modelContext().ready,true);
  const mass=fields.find(c=>c.dataset.moduleField==='j0mass');mass.value='5';mass.oninput();assert.equal(page.modelContext().ready,false);await nodes.moduleApply.onclick();assert.equal(page.projectRecord().model.joints[0].components[0].mass_kg,5);
  const parameter=fields.find(c=>c.dataset.configurationParameter==='forearm_mm');parameter.value='260';parameter.oninput();
  const before=posts.length;await nodes.moduleApply.onclick();assert.equal(posts.length,before);assert.match(html,/尺寸已改变/);
  nodes.moduleConceptDraft.onclick();assert.equal(page.projectRecord().model.joints[0].components[0].mass_kg,5);await nodes.moduleApply.onclick();
  const oldDecision=page.projectRecord().draft.id;
  page.acceptConfiguration(createConfigurationDraft({template_id:'cartesian3'}));render();nodes.moduleConceptDraft.onclick();assert.equal(page.projectRecord().model.joints.length,3);assert.ok(page.projectRecord().model.joints.every(j=>j.type==='prismatic'));assert.equal(applied,null);
  assert.ok(page.projectRecord().history.some(h=>h.draft?.id===oldDecision));
  const {ModuleDesignPage:reloaded}=await import('../dist/module-design-page.mjs?handoff-reload');
  reloaded.bind(hooks);assert.equal(reloaded.projectRecord().model.joints.length,3);assert.equal(reloaded.modelContext().ready,false);
  page.bind(hooks);
  const saved=page.projectRecord().history.find(h=>h.draft?.id===oldDecision&&h.model);
  nodes.moduleHistory.value=saved.id;nodes.moduleRestore.onclick();assert.equal(page.projectRecord().model.joints.length,4);assert.equal(page.modelContext().ready,false);
  page.acceptConfiguration(createConfigurationDraft({template_id:'unsupported'}));render();assert.match(html,/暂不|不启用/);assert.equal(page.projectRecord().model,null);assert.match(page.simulationHTML(),/暂不支持/);
  assert.ok(cleared>3);assert.ok(storage.get('arm-design-project-v1'));
 }finally{for(const [key,value] of Object.entries(original)){if(value===undefined)delete globalThis[key];else globalThis[key]=value;}}
});
