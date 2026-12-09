import test from 'node:test';
import assert from 'node:assert/strict';
import {mkdtemp,mkdir,writeFile,readFile,stat,symlink,rm} from 'node:fs/promises';
import {tmpdir} from 'node:os';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {spawnSync} from 'node:child_process';
const script=fileURLToPath(new URL('../server/scene-archive.py',import.meta.url));
const python=process.env.ARM_SCENE_PYTHON||'python3';
const build=(root,output)=>{const result=spawnSync(python,[script,root,output],{encoding:'utf8'});assert.equal(result.status,0,result.stderr);return JSON.parse(result.stdout);};
test('archive is valid, cached and rebuilt after a changed record',async()=>{
 const dir=await mkdtemp(path.join(tmpdir(),'arm-archive-')),root=path.join(dir,'project'),output=path.join(dir,'scene-records.zip');
 try{
  await mkdir(path.join(root,'data'),{recursive:true});await writeFile(path.join(root,'data/joints.csv'),'joint,effort\nJ1,2\n');
  await mkdir(path.join(root,'reports'));await writeFile(path.join(root,'reports/report.html'),'<h1>Actual report</h1>');
  const first=build(root,output);assert.equal(first.cached,false);assert.equal(first.crc_verified,true);assert.equal(first.file_count,2);
  const before=await stat(output),cached=build(root,output);assert.equal(cached.cached,true);assert.equal((await stat(output)).mtimeMs,before.mtimeMs);
  const inspect=spawnSync(python,['-c','import zipfile,sys;z=zipfile.ZipFile(sys.argv[1]);assert z.testzip() is None;assert z.read("data/joints.csv")==b"joint,effort\\nJ1,2\\n"',output],{encoding:'utf8'});assert.equal(inspect.status,0,inspect.stderr);
  await writeFile(path.join(root,'data/joints.csv'),'joint,effort\nJ1,99\n');const next=build(root,output);assert.equal(next.cached,false);assert.notEqual(next.source_signature,first.source_signature);
  assert.equal(await readFile(path.join(root,'data/joints.csv'),'utf8'),'joint,effort\nJ1,99\n');
 }finally{await rm(dir,{recursive:true,force:true});}
});
test('interrupted ZIP is repaired and symlinks/transient exports are excluded',async()=>{
 const dir=await mkdtemp(path.join(tmpdir(),'arm-archive-repair-')),root=path.join(dir,'project'),output=path.join(dir,'scene-records.zip');
 try{
  await mkdir(root);await writeFile(path.join(root,'record.csv'),'preserved');await writeFile(output,'broken ZIP');
  await writeFile(path.join(dir,'outside-secret.txt'),'outside');await symlink(path.join(dir,'outside-secret.txt'),path.join(root,'linked.txt'));
  await mkdir(path.join(root,'.joint-export-unfinished'));await writeFile(path.join(root,'.joint-export-unfinished/intermediate.csv'),'incomplete');
  const result=build(root,output);assert.equal(result.file_count,1);assert.equal(result.crc_verified,true);
  const files=await import('node:fs/promises').then(fs=>fs.readdir(dir));assert.ok(!files.some(f=>f.endsWith('.partial')));
 }finally{await rm(dir,{recursive:true,force:true});}
});
test('display bundle includes HTML, plot data and referenced media, with working local links',async()=>{
 const dir=await mkdtemp(path.join(tmpdir(),'arm-display-')),root=path.join(dir,'project'),run=path.join(root,'runs','one'),output=path.join(dir,'scene-report.zip');
 const compact=()=>{const r=spawnSync(python,[script,root,output,'--report-run','runs/one'],{encoding:'utf8'});assert.equal(r.status,0,r.stderr);return JSON.parse(r.stdout);};
 try{
  for(const sub of ['reports','data','media','source'])await mkdir(path.join(run,sub),{recursive:true});
  await writeFile(path.join(run,'data/joints.csv'),'large raw data not needed for display');
  await writeFile(path.join(run,'source/model.xml'),'do not package');
  await writeFile(path.join(run,'media/simulation.mp4'),'recorded video');await writeFile(path.join(run,'media/shot.png'),'screenshot');await writeFile(path.join(run,'media/unused.png'),'not referenced');
  await writeFile(path.join(run,'reports/report.html'),'<!doctype html><h1>Actual figures</h1><img src="data:image/png;base64,AAAA"><a href="../data/joints.csv">CSV download</a><video src="../media/simulation.mp4" poster="../media/shot.png"></video><h2 id="data">原始数据与统计</h2><ul><li><a href="../data/joints.csv">raw</a></li></ul><details><summary>Actual assumptions</summary>Retained</details>');
  const first=compact();assert.equal(first.profile,'report-data-v2');assert.equal(first.file_count,4);
  const check=spawnSync(python,['-c','import sys,zipfile;z=zipfile.ZipFile(sys.argv[1]);assert z.testzip() is None;assert set(z.namelist())=={"index.html","media/simulation.mp4","media/shot.png","data/joints.csv"};h=z.read("index.html").decode();assert "../media" not in h;assert "CSV download" in h;assert "data/joints.csv" in h;assert "Retained" in h;assert "media/simulation.mp4" in h',output],{encoding:'utf8'});assert.equal(check.status,0,check.stderr);
  await writeFile(path.join(run,'data/joints.csv'),'changed plot CSV');assert.equal(compact().cached,false);
  await writeFile(path.join(run,'media/simulation.mp4'),'updated recorded video');assert.equal(compact().cached,false);
  assert.equal(await readFile(path.join(run,'source/model.xml'),'utf8'),'do not package');
 }finally{await rm(dir,{recursive:true,force:true});}
});
