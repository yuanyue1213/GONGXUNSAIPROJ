import fs from 'node:fs/promises';
import {Presentation} from 'file:///C:/Users/ASUS/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/@oai/artifact-tool/dist/artifact_tool.mjs';
try{
const dir='F:/GONGXUNSAIPROJ/output/presentation/.build';
const proto=JSON.parse(await fs.readFile(dir+'/source-vision5.json','utf8'),(_k,v)=>v&&v.__bytes?new Uint8Array(Buffer.from(v.__bytes,'base64')):v);
const p=Presentation.load(proto);
const box=(s,x,y,w,h,c)=>s.shapes.add({geometry:'rect',position:{left:x,top:y,width:w,height:h},fill:c,line:{fill:'none',width:0}});
const txt=(s,t,x,y,w,h,size,color,bold=false)=>{let z=s.shapes.add({geometry:'textbox',position:{left:x,top:y,width:w,height:h},fill:'none',line:{fill:'none',width:0}});z.text=t;z.text.style={typeface:'Microsoft YaHei',fontSize:size,color,bold};return z;};
for(let i=0;i<6;i++){
const s=p.slides.items[i],get=id=>s.shapes.items.find(x=>x.id===id),section=i===5?'03 运动控制':'05 视觉',page=i===5?12:i+14;
s.background.fill='#F3F3F3';get(['14','20','13','19','18','16'][i])?.delete();get('4')?.delete();const title=get('2').text.toString();get('2').delete();box(s,0,0,1280,78,'#0097AD');box(s,0,686,1280,34,'#0097AD');txt(s,title,48,12,1000,60,40,'#FFFFFF',true);txt(s,section,1060,25,205,35,20,'#FFFFFF',true);txt(s,section+'    智能搬运机器人项目汇报',40,690,970,28,18,'#FFFFFF');txt(s,String(page)+' / 21',1180,690,95,28,18,'#FFFFFF');get('3').position={left:54,top:101,width:1170,height:45};get('3').text.style={fontSize:23,color:'#10266F',bold:true};
if(i===1){const bodies=['灰度图经大津阈值法二值化，\n提取细环轮廓。','OpenCV 椭圆拟合，排除数字、\n短弧和车体局部干扰。','将中心接近的 3 层轮廓分组，\n返回左、中、右工位中心。','训练好的 YOLO 模型识别序号，\n匹配对应颜色的物块。'];for(let j=0;j<4;j++){let y=196+j*105;get(String(5+j*3)).position={left:756,top:y,width:65,height:40};get(String(6+j*3)).position={left:824,top:y,width:390,height:40};let b=get(String(7+j*3));b.text=bodies[j];b.position={left:824,top:y+44,width:410,height:60};b.text.style={fontSize:21};}get('15').text='YOLO 序号识别';}
if(i===4){const bodies=['目标像素 (256,160)，像素与实际长度换算比为 1.090819 mm/px。\n按图像误差换算车体位移，使图像中心对准码垛中心。','由三工位中心拟合直线，θ = arctan(k)，每次角度修正限幅。\nIMU 提供闭环反馈，每步修正 3 次，使车身与物块平行。','收臂后恢复校准前航向，先撤销累计左右位移，再撤销累计前后位移，\n返回原导航路线并继续后续任务。'];for(let j=0;j<3;j++){let y=202+j*147;let num=get(String(5+j*4));num.text='（'+(j+1)+'）';num.position={left:55,top:y,width:95,height:45};get(String(6+j*4)).position={left:155,top:y,width:600,height:45};let b=get(String(7+j*4));b.text=bodies[j];b.position={left:64,top:y+53,width:1150,height:84};b.text.style={fontSize:25};get(String(8+j*4))?.delete();}}
for(const z of s.shapes.items)if(z.text.toString())z.text.style={typeface:'Microsoft YaHei'};
const png=await p.export({slide:s,format:'png',scale:1});await fs.writeFile(dir+'/vision-normal-'+(i+1)+'.png',new Uint8Array(await png.arrayBuffer()));
}
const out=p.toProto();out.layouts=out.layouts.filter(l=>['/ppt/slideMasters/slideMaster1.xml','/ppt/slideLayouts/slideLayout6.xml'].includes(l.id));await fs.writeFile(dir+'/vision-normal.json',JSON.stringify(out,(_k,v)=>v instanceof Uint8Array?{__bytes:Buffer.from(v).toString('base64')}:v));console.log('Prepared six source pages');
}catch(e){console.error(e.message);process.exitCode=1;}
