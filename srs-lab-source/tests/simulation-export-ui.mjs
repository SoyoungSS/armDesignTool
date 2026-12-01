import test from 'node:test';
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import {prepareRequests} from '../server/module-specs.mjs';

test('failed export requires an explicit diagnostic download, accepted model downloads automatically',async()=>{
 const original={document:globalThis.document,location:globalThis.location,fetch:globalThis.fetch};
 const nodes={},downloads=[],raw=JSON.parse(await readFile(new URL('../../examples/models/seven-axis.json',import.meta.url)));
 const model=prepareRequests(raw).motion.design_model;
 const {ModuleDesignPage:page}=await import('../dist/module-design-page.mjs?checked-export-ui');
 let diagnostic=true;
 globalThis.document={getElementById:id=>nodes[id]??null,querySelectorAll:()=>[]};globalThis.location={hash:'#simulation'};
 globalThis.fetch=async(url,options)=>{
  if(url==='/api/module-specs')return {ok:true,json:async()=>({ok:true,requests:prepareRequests(raw)})};
  assert.equal(url,'/api/simulation-export');assert.equal(JSON.parse(options.body).targets[0],'mujoco');
  return new Response(new Blob(['zip']),{headers:{'x-simulation-targets':JSON.stringify({mujoco:diagnostic?'failed':'runtime_validated'}),'x-model-package-status':diagnostic?'diagnostic':'generated','x-scene-model-ready':String(!diagnostic),'x-scene-model-id':'00000000-0000-0000-0000-000000000001','x-model-validation-url':'/api/generated-models/test/validation','content-disposition':'attachment; filename="arm.zip"'}});
 };
 const hooks={render(){},go(){},clear(){},apply(){},download:(...args)=>downloads.push(args)};
 try{
  page.bind(hooks,'simulation');page.importModel(model);await new Promise(resolve=>setImmediate(resolve));
  const elements={robotName:{value:'test_arm'},density:{value:'2000'}};
  for(const [index,joint] of model.joints.entries())for(const field of ['effort','velocity'])elements[field+'-'+index]={value:'100',readOnly:false};
  nodes.simulationExport={elements,querySelectorAll:()=>[{value:'mujoco'}]};page.bind(hooks,'simulation');
  await nodes.simulationExport.onsubmit({preventDefault(){}});
  assert.equal(downloads.length,0);assert.match(page.simulationHTML(),/已停止交付/);assert.match(page.simulationHTML(),/simulationDiagnostic/);
  nodes.simulationDiagnostic={};page.bind(hooks,'simulation');nodes.simulationDiagnostic.onclick();assert.equal(downloads.length,1);
  diagnostic=false;await nodes.simulationExport.onsubmit({preventDefault(){}});assert.equal(downloads.length,2);assert.doesNotMatch(page.simulationHTML(),/id="simulationDiagnostic"/);
 }finally{for(const [key,value] of Object.entries(original)){if(value===undefined)delete globalThis[key];else globalThis[key]=value;}}
});
