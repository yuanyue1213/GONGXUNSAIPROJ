import fs from 'node:fs/promises';
import {PresentationFile,FileBlob} from 'file:///C:/Users/ASUS/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/@oai/artifact-tool/dist/artifact_tool.mjs';
try {
const dir='F:/GONGXUNSAIPROJ/output/presentation/.build';
const src=await PresentationFile.importPptx(await FileBlob.load('F:/GONGXUNSAIPROJ/output/presentation/视觉识别与定位系统_5页_实拍配图版.pptx'));
const count=src.slides.items.length;

const proto=src.toProto();
await fs.writeFile(dir+'/source-vision5.json',JSON.stringify(proto,(_k,v)=>v instanceof Uint8Array?{__bytes:Buffer.from(v).toString('base64')}:v));
for(let i=0;i<count;i++) {
  const b=await src.export({slide:src.slides.items[i],format:'png',scale:1});
  await fs.writeFile(dir+'/source-vision5-'+(i+1)+'.png',new Uint8Array(await b.arrayBuffer()));
}
console.log(JSON.stringify({slides:proto.slides.length,images:proto.images.map(i=>({id:i.id,keys:Object.keys(i),bytes:i.data?.length})),fonts:proto.fonts.map(f=>f.name)}));
} catch(e) { console.error(e.stack?.split('\n').slice(0,4).join('\n')||e.message); process.exitCode=1; }

