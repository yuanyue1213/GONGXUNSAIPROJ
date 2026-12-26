"""Run only the active v1 debugging architecture tests; legacy tests remain archived."""
from pathlib import Path
import subprocess
root = Path(__file__).resolve().parents[1]
v2 = root.parent / 'yundong_partv2'
app = root / 'stm32h743/zhukong/App'
out = root / 'tests/build'
out.mkdir(exist_ok=True)
cases = {
    'debug_protocol_test': [],
    'debug_alignment_test': ['debug_alignment.c'],
    'debug_control_test': ['debug_control.c'],
    'debug_motion_test': ['motion_control.c'],
    'debug_camera_test': ['camera_link.c'],
}
for name, modules in cases.items():
    exe = out / (name + '.exe')
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-I' + str(v2/'tests'), '-I' + str(app/'Inc'),
                    '-I' + str(v2/'stm32/yundongv2/App/Inc'),
                    '-I' + str(v2/'shared'), '-I' + str(root/'shared'),
                    str(root/'tests'/(name+'.c')), *[str(app/'Src'/m) for m in modules],
                    '-lm', '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True, timeout=20)
