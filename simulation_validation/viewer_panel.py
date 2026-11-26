"""Single native telemetry panel. Rendering only; no physics or command transport."""
import base64
import io
import tkinter as tk
from tkinter import ttk

from PIL import Image, ImageTk

try:
    from .monitor_contract import monitor_view, format_value
    from .local_rgbd import camera_for_panel
except ImportError:  # standalone Windows bundle
    from monitor_contract import monitor_view, format_value
    from local_rgbd import camera_for_panel


class TelemetryPanel:
    def __init__(self, root, manifest):
        self.root = root
        self.manifest = manifest
        self.images = {}
        self.image_key = None
        root.title('MuJoCo 仿真监视 | Ubuntu 物理 / Windows 显示')
        root.geometry('1160x900')
        root.minsize(800, 720)
        root.configure(background='#15202b')
        self.text = {}
        def label(parent, key, size=11, color='#eef4f7'):
            var = tk.StringVar()
            tk.Label(parent, textvariable=var, bg='#15202b', fg=color,
                     font=('Microsoft YaHei', size), anchor='w', justify='left',
                     wraplength=1100).pack(fill='x', padx=12, pady=3)
            self.text[key] = var
        label(root, 'headline', 16)
        label(root, 'progress')
        label(root, 'decision', 11, '#f2c88c')
        label(root, 'decision_reason', 10, '#b2c4d8')
        cameras = ttk.Frame(root)
        cameras.pack(fill='both', expand=True, padx=12, pady=8)
        cameras.columnconfigure(0, weight=1); cameras.columnconfigure(1, weight=1)
        cameras.rowconfigure(1, weight=1)
        self.camera_widgets = {}
        for column, (name, title) in enumerate((('rgb', '虚拟 RGB · 固定腕部相机'),
                                              ('depth', '虚拟深度 · 固定色标'))):
            ttk.Label(cameras, text=title).grid(row=0, column=column, sticky='w', padx=6)
            view = tk.Label(cameras, text='等待本会话图像', bg='#080d14', fg='#d7e3ef')
            view.grid(row=1, column=column, sticky='nsew', padx=4)
            self.camera_widgets[name] = view
        label(root, 'camera', 10)
        label(root, 'depth', 10)
        bottom = ttk.Frame(root); bottom.pack(fill='x', padx=12, pady=5)
        bottom.columnconfigure(0, weight=3); bottom.columnconfigure(1, weight=2)
        joints = ttk.LabelFrame(bottom, text='实际仿真关节反馈（力来自模型执行器）')
        joints.grid(row=0, column=0, sticky='nsew', padx=(0, 8))
        columns = ('name', 'position', 'velocity', 'command', 'effort', 'unit')
        self.joints = ttk.Treeview(joints, columns=columns, show='headings', height=8)
        for key, title, width in zip(columns, ('关节', '位置', '速度', '指令', '驱动力', '单位'),
                                     (70, 70, 70, 70, 70, 130)):
            self.joints.heading(key, text=title); self.joints.column(key, width=width, anchor='e')
        self.joints.pack(fill='both', expand=True)
        stages = ttk.LabelFrame(bottom, text='当前阶段与任务范围')
        stages.grid(row=0, column=1, sticky='nsew')
        self.stage_text = tk.StringVar()
        ttk.Label(stages, textvariable=self.stage_text, justify='left', wraplength=430).pack(fill='both', padx=8, pady=5)
        label(root, 'fidelity', 10, '#f2c88c')
        label(root, 'identity', 8, '#9eb1c7')
        label(root, 'renderer', 9, '#9eb1c7')
        self.controls = ttk.Frame(root); self.controls.pack(fill='x', padx=12, pady=6)

    def clear_images(self, message):
        for widget in self.camera_widgets.values():
            widget.configure(image='', text=message)
        self.images.clear(); self.image_key = None

    def update(self, frame, *, streaming, age, error, paused, fps, renderer,
               local_camera=None,local_mode=False,local_error='',local_stats=None):
        try:
            displayed = dict(frame,telemetry=dict(frame.get('telemetry') or {},rgbd=None)) if local_mode else frame
            view = monitor_view(displayed, self.manifest, streaming=streaming, age=age, error=error, paused=paused)
            self.text['headline'].set(view['status']+'  |  '+view['phase'])
            self.text['progress'].set('仿真时间 '+format_value(view['simulation_time_sec'])+' s  ·  cycle '+
                str(view['cycle'])+'  ·  sequence '+str(view['sequence'])+'  ·  真实物理步 '+
                str(view['physical_steps'])+'  ·  接触数 '+str(view['contact_count']))
            self.text['decision'].set(view['decision']['label']+' 〔'+view['decision_scope']+'〕')
            self.text['decision_reason'].set(view['decision']['reason'])
            camera = camera_for_panel(local_camera,frame) if local_mode else view['camera']
            if local_mode:
                delta=frame['simulation_time_sec']-camera['simulation_time_sec'] if camera else None
                view['camera_note']=('Windows 本机只读渲染 · 源 sequence %s · 图像时间 %.3f s · 与当前状态相差 %.3f s · 不回传算法%s' %
                    (camera['sequence'],camera['simulation_time_sec'],delta,' · 保留末帧' if not view['live'] else '')
                    if camera else '本机 RGB-D：'+(local_error or '等待有效状态'))
            if camera:
                key = (camera.get('render_source','Ubuntu'),frame['run_id'], camera['cycle'], camera['frame_index'])
                if key != self.image_key:
                    decoded = {}
                    for name, mime in (('rgb', 'jpeg'), ('depth', 'png')):
                        if local_mode:
                            picture=Image.fromarray(camera['rgb_array' if name=='rgb' else 'depth_rgb_array'])
                        else:
                            url = camera[name+'_data_url']; prefix = 'data:image/'+mime+';base64,'
                            if not url.startswith(prefix) or len(url) > 2*1024*1024:
                                raise ValueError('无效或过大的 RGB-D 图像')
                            picture = Image.open(io.BytesIO(base64.b64decode(url[len(prefix):], validate=True)))
                        if picture.size != (camera['width'], camera['height']) or picture.width*picture.height > 2000000:
                            raise ValueError('RGB-D 分辨率不一致')
                        picture.load(); picture.thumbnail((530, 350), getattr(Image, 'Resampling', Image).LANCZOS)
                        decoded[name] = ImageTk.PhotoImage(picture, master=self.root)
                    for name, picture in decoded.items():
                        self.camera_widgets[name].configure(image=picture, text='')
                    self.images = decoded; self.image_key = key
                scale = camera.get('depth_scale', {})
                self.text['depth'].set('深度色标 '+format_value(scale.get('min_m'), digits=2)+'–'+
                    format_value(scale.get('max_m'), digits=2)+' m（固定）；黑色无效。中心深度 '+
                    format_value(camera.get('depth_center_m'))+' m；有效像素 '+
                    format_value(camera.get('depth_valid_fraction'), 100., 1)+'%。')
            else:
                self.clear_images(local_error or '本会话未提供 RGB-D'); self.text['depth'].set('')
            self.text['camera'].set(view['camera_note'])
            for item in self.joints.get_children(): self.joints.delete(item)
            for row in view['joints']: self.joints.insert('', 'end', values=row)
            task = view['task']; labels = dict(completed='已完成', running='执行中', blocked='阻塞',
                                               not_started='未开始', stopped='停止')
            lines = [task.get('summary', '未提供任务范围')]
            for stage in task.get('stages', []):
                status = stage['status']
                if status == 'running' and not view['live']: status = 'stopped'
                lines.append(stage['label']+'：'+labels.get(status, status))
            lines.extend(task.get('blockers', []))
            self.stage_text.set('\n'.join(lines))
            fidelity = view['fidelity']
            self.text['fidelity'].set(fidelity['fidelity_level']+'。'+
                '；'.join(fidelity.get('uncalibrated', [])))
            self.text['identity'].set('run_id '+frame['run_id']+' | model '+frame['model_sha256'])
            self.text['renderer'].set('显示 %.1f FPS（不是物理性能） | %s | %s' %
                                      (fps, renderer, error or '只读显示，无控制接口'))
            if local_mode and local_stats:
                self.text['renderer'].set(self.text['renderer'].get()+
                    '\n本机 RGB-D：%.1f 张新状态/s · 渲染 p95 %.1f ms · %s' %
                    (local_stats.get('average_new_image_hz',0.),local_stats.get('render_p95_ms') or 0.,
                     local_stats.get('actual_renderer') or local_error or '等待渲染'))
        except Exception as exc:
            self.clear_images('状态校验失败')
            self.text['headline'].set('显示数据错误：'+str(exc))
            self.text['camera'].set('图像已清空；不会混合不同会话或轮次。')
            raise
