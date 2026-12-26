import fs from 'node:fs/promises';
import {Presentation,PresentationFile} from 'file:///C:/Users/ASUS/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/@oai/artifact-tool/dist/artifact_tool.mjs';
import {finalizePresentation} from 'file:///C:/Users/ASUS/.codex/plugins/cache/openai-primary-runtime/presentations/26.1112.11217/skills/presentations/container_tools/artifact_tool_utils.mjs';
const dir='F:/GONGXUNSAIPROJ/output/presentation';
const p=Presentation.load(JSON.parse(await fs.readFile(dir+'/.build/deck-split-architecture.json','utf8')));
for (const [index,relative] of [[0,'camera/MaixVision/material_fast_preview_0.jpg'],[1,'tmp/rules_audit/field-map.png'],[10,'tmp/n10_cloud_preview.png'],[12,'camera/MaixVision/material_preview_0.jpg'],[13,'camera/MaixVision/circle_v2_subpixel_preview.jpg']]) {
  const b=await fs.readFile('F:/GONGXUNSAIPROJ/'+relative);
  p.slides.items[index].images.items[0].replace({blob:b.buffer.slice(b.byteOffset,b.byteOffset+b.byteLength),contentType:relative.endsWith('.png')?'image/png':'image/jpeg'});
}
await (await PresentationFile.exportPptx(p)).save(dir+'/.build/candidate-split-architecture.pptx');
const skill='C:/Users/ASUS/.codex/plugins/cache/openai-primary-runtime/presentations/26.1112.11217/skills/presentations';
const r=await finalizePresentation({workspaceDir:'F:/GONGXUNSAIPROJ',candidatePath:dir+'/.build/candidate-split-architecture.pptx',finalPath:dir+'/智能搬运机器人项目汇报_STM与ESP独立架构版.pptx',pythonExecutable:'C:/Users/ASUS/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe',integrityValidatorPath:skill+'/container_tools/inspect_presentation_package_integrity.py',layoutValidatorPath:skill+'/container_tools/inspect_presentation_layout_geometry.py',layoutArgs:['--expected-slide-size-emu','12192000,6858000','--validate-heading-fit'],explicitTotalSlideCount:16,requiredNativeTableOwnerSlides:[],fontPolicy:{basis:'design',families:['Microsoft YaHei']},verifyArtifactToolImport:true,receiptPath:'F:/GONGXUNSAIPROJ/tmp/presentation-validation-split-architecture.json'});
console.log(JSON.stringify(r));











