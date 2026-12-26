import fs from 'node:fs/promises';
import {Presentation,PresentationFile} from 'file:///C:/Users/ASUS/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/@oai/artifact-tool/dist/artifact_tool.mjs';
import {finalizePresentation} from 'file:///C:/Users/ASUS/.codex/plugins/cache/openai-primary-runtime/presentations/26.1112.11217/skills/presentations/container_tools/artifact_tool_utils.mjs';
try {
const dir='F:/GONGXUNSAIPROJ/output/presentation';
const skill='C:/Users/ASUS/.codex/plugins/cache/openai-primary-runtime/presentations/26.1112.11217/skills/presentations';
const r=await finalizePresentation({workspaceDir:'F:/GONGXUNSAIPROJ',candidatePath:dir+'/.build/candidate-radar-native.pptx',finalPath:dir+'/智能搬运机器人项目汇报_雷达归入视觉版.pptx',pythonExecutable:'C:/Users/ASUS/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe',integrityValidatorPath:skill+'/container_tools/inspect_presentation_package_integrity.py',layoutValidatorPath:skill+'/container_tools/inspect_presentation_layout_geometry.py',layoutArgs:['--expected-slide-size-emu','12192000,6858000','--validate-heading-fit'],explicitTotalSlideCount:21,requiredNativeTableOwnerSlides:[],fontPolicy:{basis:'design',families:['Microsoft YaHei']},verifyArtifactToolImport:true,receiptPath:'F:/GONGXUNSAIPROJ/tmp/presentation-validation-radar-in-vision.json'});
console.log(JSON.stringify({path:r.finalPath,slides:21,integrity:r.packageIntegrity.status,layoutFindings:r.presentationLayout.findingCount,importPassed:r.firstPartyImport.passed}));
}catch(e){console.error(e.stack?.split('\n').slice(0,5).join('\n')||e.message);process.exitCode=1;}




