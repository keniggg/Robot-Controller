"""Prepare a new Windows display bundle from a hash-bound physics capture."""
import argparse
import json
from pathlib import Path
import zipfile

from .evidence import reference,write_new
from .isolation import _storage


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--source',required=True)
    args=parser.parse_args()
    storage,binding=_storage(args.output,'ssd')
    scene=args.capture/'scene';manifest=json.loads((scene/'manifest.json').read_text())
    for name,expected in manifest['files'].items():
        if reference(scene/name)['sha256']!=expected:raise ValueError('scene bytes changed')
    if 'frames.json' not in manifest['files']:raise ValueError('actual recorded display states required')
    args.output.mkdir()
    source_root=Path(__file__).resolve().parent
    readme=('Windows 原生 MuJoCo 查看器\r\n\r\n'
        '解压后双击 start-viewer.cmd；使用 Windows Python 3.10–3.12，在当前文件夹创建独立 .venv。\r\n'
        '若提示没有 Python，Windows PowerShell 执行：winget install --exact --id Python.Python.3.12 --scope user\r\n'
        '安装后关闭并重新打开 PowerShell，再启动。不会使用或修改 WSL 的 Python/GraspNet 环境。\r\n'
        '首次安装依赖需要 Windows 能访问 PyPI；Ubuntu 端仅提供本查看器与模型文件。\r\n\r\n'
        '三维窗口：左键旋转、右键平移、滚轮缩放。统一监控面板显示 RGB、固定色标深度、实际关节、任务阶段、补视决策与标定范围。\r\n'
        '若 renderer 没有 RTX 4070：Windows 设置→系统→显示→图形，添加本目录 .venv\\Scripts\\python.exe，选择高性能 NVIDIA GPU，再重启查看器。\r\n'
        'viewer_diagnostics.json 保存实际 renderer/FPS。只有 Windows 上测到 renderer 后才能确认 4070 已用于显示。\r\n\r\n'
        'start-viewer.cmd 接收 Ubuntu 实时物理状态；断线会保持最后一帧并明确显示 STALE，不伪装继续运行。\r\n'
        'start-replay.cmd 明确播放随包提供的真实 mj_step 状态，不需要 Ubuntu 在线。\r\n'
        '当前是原完整 CAD 下的夹持/抬升失败参考，机械臂运动被原算法规定；完整自主抓取任务尚未验收。\r\n'
        '查看器只负责显示，不提供任何真实机械臂、ROS、夹爪或控制命令。\r\n')
    if manifest.get('capture_kind') == 'static_model_inspection':
        readme=readme.replace('start-viewer.cmd 接收 Ubuntu 实时物理状态',
            'start-viewer.cmd 接收 Ubuntu 已记录的静态模型检查状态')
        readme=readme.replace('start-replay.cmd 明确播放随包提供的真实 mj_step 状态',
            'start-replay.cmd 显示随包提供的一份真实 mj_forward 静态状态（0 次 mj_step）')
        readme=readme.replace('当前是原完整 CAD 下的夹持/抬升失败参考，机械臂运动被原算法规定；完整自主抓取任务尚未验收。',
            '当前为用户确认的 A/v5.5 CAD 静态检查。没有启动物理步进或抓取，不是实时动态仿真；sequence、cycle 和仿真时间保持 0。')
    elif manifest.get('capture_kind') == 'a_dynamic_component':
        readme=readme.replace('start-replay.cmd 明确播放随包提供的真实 mj_step 状态',
            'start-replay.cmd 仅显示本会话实际初始化的 mj_getState 快照；完整物理轨迹保存在 Ubuntu')
        readme=readme.replace('当前是原完整 CAD 下的夹持/抬升失败参考，机械臂运动被原算法规定；完整自主抓取任务尚未验收。',
            '当前为 A 派生模型的真实物理阶段实验，具体阶段见状态；完整自主抓取未验收。Windows 自动桥接器使用其现有可信查看器，只同步 scene 数据，不运行包内新 Python/CMD/PS1。新版统一面板须由 Windows 本地 Codex 审查并更新可信查看器；Ubuntu 不会远程自动执行它。现有只读浏览器面板位于显示源根地址。')
    cmd='@echo off\r\ncd /d "%~dp0"\r\npowershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_windows_viewer.ps1"\r\npause\r\n'
    replay='@echo off\r\ncd /d "%~dp0"\r\n"%~dp0.venv\\Scripts\\python.exe" "%~dp0windows_viewer.py"\r\npause\r\n'
    archive=args.output/'viewer.zip'
    with zipfile.ZipFile(archive,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
        for name in ('windows_viewer.py','viewer_panel.py','monitor_contract.py','local_rgbd.py','viewer_follow.py','start_windows_viewer.ps1'):
            z.write(source_root/name,name)
        for name in ('manifest.json',*manifest['files']):z.write(scene/name,'scene/'+name)
        z.writestr('start-viewer.cmd',cmd);z.writestr('start-replay.cmd',replay)
        z.writestr('README.txt',readme.encode('utf-8-sig'))
        z.writestr('display_source.json',json.dumps(dict(source=args.source,run_id=manifest['run_id'])))
    with zipfile.ZipFile(archive) as z:
        if z.testzip() is not None:raise ValueError('ZIP readback failed')
    receipt=dict(schema=1,bundle=reference(archive),bytes=archive.stat().st_size,
        scene_manifest=reference(scene/'manifest.json'),storage_binding=binding,
        viewer=reference(source_root/'windows_viewer.py'),launcher=reference(source_root/'start_windows_viewer.ps1'),
        viewer_dependencies={name:reference(source_root/name) for name in ('viewer_panel.py','monitor_contract.py','local_rgbd.py')},
        windows_rendering_tested=False,hardware_connected=False)
    write_new(args.output/'package_receipt.json',receipt);storage.validate(args.output,expected=binding)
    print(json.dumps(receipt,ensure_ascii=False))


if __name__=='__main__':main()
