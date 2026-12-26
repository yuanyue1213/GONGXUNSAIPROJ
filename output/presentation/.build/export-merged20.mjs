import fs from 'node:fs/promises';
import {Presentation,PresentationFile} from 'file:///C:/Users/ASUS/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/@oai/artifact-tool/dist/artifact_tool.mjs';
import {finalizePresentation} from 'file:///C:/Users/ASUS/.codex/plugins/cache/openai-primary-runtime/presentations/26.1112.11217/skills/presentations/container_tools/artifact_tool_utils.mjs';
try {
const dir='F:/GONGXUNSAIPROJ/output/presentation';
const revive=(_k,v)=>v&&v.__bytes?new Uint8Array(Buffer.from(v.__bytes,'base64')):v;
const p=Presentation.load(JSON.parse(await fs.readFile(dir+'/.build/deck-reference-style.json','utf8'),revive));
const tail=JSON.parse(await fs.readFile(dir+'/.build/source-tail.json','utf8'),revive);
tail.images=tail.images.filter(i=>tail.slides.some(s=>s.elements.some(e=>e.imageReference?.id===i.id)));
p.importSlides(tail);
for (const [index,relative] of [[0,'camera/MaixVision/material_fast_preview_0.jpg'],[1,'tmp/rules_audit/field-map.png'],[11,'tmp/n10_cloud_preview.png'],[13,'camera/MaixVision/material_preview_0.jpg'],[14,'camera/MaixVision/circle_v2_subpixel_preview.jpg']]) {
 const b=await fs.readFile('F:/GONGXUNSAIPROJ/'+relative);
 p.slides.items[index].images.items[0].replace({blob:b.buffer.slice(b.byteOffset,b.byteOffset+b.byteLength),contentType:relative.endsWith('.png')?'image/png':'image/jpeg'});
}
for(let i=0;i<20;i++) {
 for(const s of p.slides.items[i].shapes.items) {
  const t=s.text.toString();
  if(i<17&&/^\d{2} \/ 17$/.test(t))s.text=t.replace('/ 17','/ 20');
  if(i>=17&&t===String(i-4))s.text=String(i+1);
 }
}
await fs.writeFile(dir+'/.build/deck-merged20.json',JSON.stringify(p.toProto(),(_k,v)=>v instanceof Uint8Array?{__bytes:Buffer.from(v).toString('base64')}:v));
for(let i=17;i<20;i++){
 const b=await p.export({slide:p.slides.items[i],format:'png',scale:1});
 await fs.writeFile(dir+'/.build/merged20-slide-'+(i+1)+'.png',new Uint8Array(await b.arrayBuffer()));
}
await (await PresentationFile.exportPptx(p)).save(dir+'/.build/candidate-merged20.pptx');
console.log(JSON.stringify({candidate:dir+'/.build/candidate-merged20.pptx',slides:p.slides.items.length}));
if(process.argv.includes('--finalize')) {
const skill='C:/Users/ASUS/.codex/plugins/cache/openai-primary-runtime/presentations/26.1112.11217/skills/presentations';
const r=await finalizePresentation({workspaceDir:'F:/GONGXUNSAIPROJ',candidatePath:dir+'/.build/candidate-merged20.pptx',finalPath:dir+'/智能搬运机器人项目汇报_技术汇报风格合并版.pptx',pythonExecutable:'C:/Users/ASUS/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe',integrityValidatorPath:skill+'/container_tools/inspect_presentation_package_integrity.py',layoutValidatorPath:skill+'/container_tools/inspect_presentation_layout_geometry.py',layoutArgs:['--expected-slide-size-emu','12192000,6858000','--validate-heading-fit'],explicitTotalSlideCount:20,requiredNativeTableOwnerSlides:[],fontPolicy:{basis:'design',families:['Microsoft YaHei']},verifyArtifactToolImport:true,receiptPath:'F:/GONGXUNSAIPROJ/tmp/presentation-validation-merged20.json'});
console.log(JSON.stringify(r));
}
}catch(e){console.error(e.stack?.split('\n').slice(0,5).join('\n')||e.message);process.exitCode=1;}
