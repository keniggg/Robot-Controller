# 实际加载与 I/O 审核

最终回归从本轮根、各版代码根、neutral_cwd 等4个实际 cwd 启动独立子进程；另外两个套件入口从 `/home/zhuyupei/alicia_wa_full` 执行 --describe。-I 关闭当前目录/PYTHONPATH 隐式导入，代码入口按 __file__ 和显式映射定位，不从旧位置补读。

| 路径类别 | 实际检查 | 结果 |
|---|---|---|
| 模块与 vendor | module_origins、vendor __file__用例、原SHA、实际open trace | 全在本轮src；三份vendor保留SHA，无旧工具目录 fallback |
| 子进程 | 仅允许 strace 包裹当前显式 worker；argv/cwd/环境逐项存档 | 最终实际exec仅Python；未批准 true/uname 探针在执行前拒绝 |
| 默认配置 | 新默认adapter/output/control路径，enabled=false | 真实入口关闭；模拟开启需显式标记和guard |
| 日志/运行结果 | 主控与各worker文件路径、native open/write/unlink/rename日志 | 仅本轮followup域，未追加旧日志 |
| 临时/缓存 | TMPDIR、TMP、TEMP、XDG_CACHE_HOME、MPLCONFIGDIR、NUMBA_CACHE_DIR、PYTHONPYCACHEPREFIX | 指向worker域，禁用字节码；旧目录未新增文件 |
| 系统依赖 | /usr、/etc 等已安装Python/NumPy/OpenCV库和配置读取 | 只读依赖；没有安装/下载，系统pyc读取不等于旧研究目录生成pyc |
| 初始/最终审查工具 | 显式代码审查与本轮写域审计 | 来源旧档只读，新增脚本/清单/报告均在本轮 |
| 禁用资料目录 | 正式35个有限源/配置文件字面量扫描 | 没有发现引用；未启动正式程序，不声称证明全部动态依赖或当前加载版本 |

详表：checks/static_io_calls.json（662处AST I/O调用）、checks/path_literals.json（56处路径字面量，含未执行历史代码）、checks/actual_path_summary.json、每个worker actual_python_io.json、launch_logs/*.syscalls.log。静态字面量不冒充实际访问。Python守卫与native trace互相补充；审计范围是本轮进程，不是同机所有进程或操作系统权限隔离。
