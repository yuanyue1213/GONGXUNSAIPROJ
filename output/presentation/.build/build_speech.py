from pathlib import Path
from docx import Document
from docx.shared import Cm, Pt, RGBColor
from docx.oxml import OxmlElement
from docx.oxml.ns import qn

out=Path('F:/GONGXUNSAIPROJ/output/documents')
out.mkdir(parents=True,exist_ok=True)
doc=Document()
sec=doc.sections[0]
sec.page_width=Cm(21);sec.page_height=Cm(29.7)
sec.top_margin=Cm(2.1);sec.bottom_margin=Cm(2.1)
sec.left_margin=Cm(2.25);sec.right_margin=Cm(2.25)
for name in ['Normal','Title','Heading 1','Heading 2']:
    st=doc.styles[name];st.font.name='Microsoft YaHei';st.font.color.rgb=RGBColor(0,0,0)
    st.element.get_or_add_rPr().rFonts.set(qn('w:eastAsia'),'Microsoft YaHei')
normal=doc.styles['Normal'];normal.font.size=Pt(11.5)
normal.paragraph_format.line_spacing=1.35
normal.paragraph_format.space_after=Pt(7)
for name,size in [('Title',20),('Heading 1',15),('Heading 2',12.5)]:
    st=doc.styles[name];st.font.size=Pt(size);st.font.bold=True
    st.paragraph_format.space_before=Pt(11);st.paragraph_format.space_after=Pt(7)
    st.paragraph_format.keep_with_next=True

doc.add_paragraph('智能搬运机器人项目汇报演讲稿','Title')
doc.add_paragraph('项目  架构  运动控制  调试\n对应 PPT 第 1 至 12 页',style='Subtitle')
doc.styles['Subtitle'].font.name='Microsoft YaHei';doc.styles['Subtitle'].font.size=Pt(10.5)
doc.styles['Subtitle'].font.color.rgb=RGBColor(0,0,0)
doc.styles['Subtitle'].font.italic=False
doc.styles['Subtitle'].element.get_or_add_rPr().rFonts.set(qn('w:eastAsia'),'Microsoft YaHei')
for st in doc.styles:
    for border in list(st.element.iter(qn('w:pBdr'))):
        border.getparent().remove(border)

parts=[
('一 项目',[
('第1页 开场',[
'各位老师好，下面由我汇报智能搬运机器人的系统设计与实现。我们的项目围绕自主导航、视觉定位和物料取放展开，目标是让机器人按照任务码，连续完成两批物料的搬运与同色码垛。接下来，我先介绍项目任务，再说明软件架构、运动控制和开发调试。']),
('第2页 汇报目录',[
'整个汇报分为项目、架构、运动控制、调试、视觉和硬件六个部分。前四部分主要说明机器人如何组织任务、如何执行动作，以及我们如何完成参数标定和联调。之后再介绍视觉、雷达感知与硬件机构。']),
('第3页 项目目标与任务流程',[
'机器人首先读取任务码，确定两批物料的颜色顺序和加工工位，然后依次完成原料抓取、粗加工、暂存和码垛。第一批物料按工位放置，第二批物料加工完成后，叠放到相同颜色的下层物料上，最后返回启停区。',
'为了把完整任务落实到程序中，我们编排了八段导航和二十四次物料转移。导航负责连接不同作业区域，视觉负责确定具体作业位置，底盘和机械臂共同完成取放，车载屏幕显示任务码与当前动作进度。下面介绍这些模块如何协作。'])]),
('二 架构',[
('第4页 系统整体架构',[
'请看右侧架构图，系统以 STM32H743 为运动与任务执行核心，以 ESP32-S3 为通信桥接节点。N10 雷达提供环境点云，电脑完成网格建图和路径规划；视觉相机负责扫码以及物料、工位定位。',
'规划结果和任务指令经过 ESP32 传给 STM32，STM32 再按流程表控制底盘、机械臂和舵机。启动 App 用于发送任务和查看状态，各模块通过明确的数据接口配合，完成从感知、规划到动作执行的过程。']),
('第5页 ESP32控制与雷达桥接',[
'ESP32 主要处理控制通信和雷达数据两条链路。控制链路运行在主循环中，接收 App 和电脑发来的 TCP 数据，按行组成完整指令，筛选协议后通过串口转发给 STM32，再把 STM32 返回的状态分发给 App 和电脑。',
'雷达链路使用独立的 FreeRTOS 任务。它持续读取雷达串口，解析完整数据帧，封装成带递增序号的数据包，再通过 UDP 发给电脑。这样，任务指令转发和点云采集分别组织，便于管理各自的数据处理流程。']),
('第6页 STM32任务与驱动架构',[
'STM32 的代码按任务调度、业务模块和底层运动接口组织。入口程序完成初始化与指令分发，任务执行器在启动前检查流程，再按顺序调用导航、视觉交互和机械臂动作。',
'业务模块中，路径模块管理导航段，相机模块处理视觉通信，机械臂模块根据区域和工位查表执行取放与收臂。下层的运动控制模块统一调用电机、升降和舵机驱动，同时获取 IMU 姿态反馈，显示模块更新任务进度。这个结构让上层任务能够复用同一套运动接口。']),
('第7页 流程表与动作复用',[
'这页展示代码架构中的一个特点：用流程表编排任务，用动作组复用机械臂动作。右侧上半部分描述导航、校准和抓取的顺序，任务执行器逐项解释执行；下半部分把区域切换、夹爪动作和姿态定位组合成可重复调用的动作组。',
'例如，在不同工位执行取放时，程序根据当前区域和工位读取相应姿态参数，再调用已有动作接口。流程、动作和参数分别维护，因此调整任务顺序或工位姿态时，可以集中修改相应部分。下面重点介绍这些接口如何实现具体运动。'])]),
('三 运动控制',[
('第8页 底盘定距移动与四轮同步',[
'底盘采用麦克纳姆轮运动分配，支持前后移动、左右横移和原地转向。上层给出车体运动方向与距离后，控制程序先进行距离到脉冲的换算，再通过轮组混合器计算四个车轮各自的运动目标。',
'这里我们分别标定了前后移动和横移的换算比例，前后为每米一万三千零六十四脉冲，横移为每米一万三千二百二十八脉冲。程序使用以毫米为单位的目标距离，换算并取整得到电机位置指令。',
'四个车轮的目标命令依次下发后，程序再统一触发同步运动。动作等待时间依据三角形或梯形速度模型估算，并增加五十毫秒的稳定等待，然后进入下一步。请结合右侧流程图看，完整过程就是目标输入、脉冲换算、四轮分配和同步触发。']),
('第9页 基于IMU的航向闭环转向',[
'转向控制通过 IMU 实时反馈航向角和角速度。路线转向的目标航向，由初始参考航向加累计路线转角得到；视觉微调则以当前航向为起点，建立相对转角目标。两类转向由各自的目标管理方式衔接到同一套反馈控制。',
'控制器采用 PD 调速。角度误差用于驱动机器人转向，角速度反馈用于抑制接近目标时的过冲。程序每二十毫秒更新一次轮速指令，默认把轮速限制在正负一百五十转每分钟以内。',
'普通转向完成需要同时满足角度和角速度条件：角差不超过一度，角速度不超过每秒三度，并保持稳定二百毫秒。满足这些条件后，程序才进入下一个动作。右侧闭环图中，IMU 的测量结果不断反馈给 PD 控制器，从而持续修正转向过程。']),
('第10页 舵机五次曲线与PWM更新',[
'舵机控制采用五次曲线插值。每次接收到新目标时，程序记录当前输出、目标值和峰值变化速度，根据行程计算运动时长，再随时间逐步更新目标输出，使动作平滑推进。运动中切换目标时，程序从当前输出值重新规划轨迹，保持位置指令的连续性。',
'右侧公式描述了整个插值过程。我们把运动时间归一化，利用五次多项式计算当前进度，再换算为舵机输出。这样，在给出最终位置的同时，也明确了舵机到位过程中的输出变化。',
'底座、夹爪和转盘分别维护独立轨迹，由 TIM6 每二十毫秒更新一次，再通过相应定时器输出 PWM。底座使用脉宽作为控制量，夹爪和转盘使用角度作为控制量，便于上层按不同执行器的实际含义下发动作。']),
('第11页 执行策略与多轴协同',[
'整场任务按流程依次推进，在一次机械臂定位内部，伸缩轴、升降轴和底座依次接收指令，各执行器分别运动。运动控制函数计算各轴预计运行时间，并取其中的最大值，作为本次动作的主要等待时间。',
'例如，伸缩轴预计需要一秒，升降轴预计需要一点五秒，底座预计需要零点八秒，那么本次主要等待时间就按一点五秒计算。这个例子对应右侧的最大值公式，用来说明等待时间的选取方法。',
'前台等待期间，程序继续处理启动链路、相机和 IMU 数据；定时器中断持续更新舵机轨迹。这样，任务推进、通信处理和轨迹更新各自承担明确职责，共同完成一次多轴动作。接下来介绍我们如何通过 App 验证这些单项功能。'])]),
('四 调试',[
('第12页 App开发调试与参数标定',[
'右侧展示的是机器人调试 v1 界面，主要用于开发阶段的单项功能验证和参数标定。我们可以编辑机械臂的伸缩、升降、底座 PWM 与转速参数，执行单次取放、姿态定位和舵机动作，也可以让底盘进行定距移动和九十度转向，分别检查各个运动环节。',
'视觉联调时，可以选择原料、粗加工、暂存或堆叠区域，执行中心对准、平行校准、收臂去校准和二维码读取测试。调好的参数按区域、任务、工位和槽位保存，界面同时显示逻辑姿态、反馈和最近通信记录，并提供停止全部功能，便于观察当前动作与指令的对应关系。',
'在使用分工上，调试 v1 用于单项验证与标定，v2 启动 App 用于完整任务启动和状态显示。通过先验证单个动作，再检查动作组合，最后运行完整流程，我们把底盘、机械臂、通信和视觉接口逐步联调起来。下面进入视觉部分，介绍机器人如何确定物料位置、识别工位，以及利用雷达完成路径规划。'])])]

for chapter,slides in parts:
    doc.add_paragraph(chapter,'Heading 1')
    for title,paras in slides:
        doc.add_paragraph(title,'Heading 2')
        for index,body in enumerate(paras):
            p=doc.add_paragraph(body)
            p.paragraph_format.widow_control=True
            p.paragraph_format.keep_with_next=index<len(paras)-1
footer=sec.footer.paragraphs[0]
footer.alignment=2
r=footer.add_run();r.font.size=Pt(9)
fld=OxmlElement('w:fldSimple');fld.set(qn('w:instr'),'PAGE');r._r.addnext(fld)
doc.core_properties.title='智能搬运机器人项目汇报演讲稿'
doc.core_properties.subject='项目 架构 运动控制 调试'
doc.core_properties.author=''
path=out/'智能搬运机器人项目汇报演讲稿.docx'
doc.save(path)
print(path)
print('Chinese and other characters:',sum(len(p.text) for p in doc.paragraphs))
