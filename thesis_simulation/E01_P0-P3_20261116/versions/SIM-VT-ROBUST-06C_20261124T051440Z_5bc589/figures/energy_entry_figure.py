"""Compare finite energy and time-to-entry per final accepted reference row."""
from pathlib import Path
import os, sys, tempfile
root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / 'audit'))
from io06c import records, get, dump, sha
cache = tempfile.TemporaryDirectory(dir=root / 'figures')
os.environ['MPLCONFIGDIR'] = cache.name
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt, font_manager
font = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
if font.exists():
    plt.rcParams['font.family'] = font_manager.FontProperties(fname=str(font)).get_name()
plt.rcParams.update({'axes.unicode_minus':False, 'axes.spines.top':False, 'axes.spines.right':False, 'pdf.fonttype':42})
energy = 'soft_constraint_energy/final_defect_by_prefix.csv'
entry = 'terminal_invariant/finite_membership_by_reference.csv'
left, right = records(root / energy), records(root / entry)
assert len(left) == len(right) == 247
values = []
for i, (a, b) in enumerate(zip(left, right)):
    assert int(a['last_reference_index']) == int(b['last_reference_row']) == i
    values.append([i, float(a['total_with_extra_J'])*1e6, int(b['first_boundary_whose_remaining_measured_math_suffix_is_inside'])*2])
fig, axes = plt.subplots(2, 1, sharex=True, figsize=(8.6, 5.5))
x, y1, y2 = zip(*values)
axes[0].plot(x, y1, color='#266677')
axes[1].plot(x, y2, color='#8c492a')
axes[0].set_ylabel('累计正缺陷上界 (µJ)')
axes[1].set_ylabel('进入候选椭球 (ms)')
axes[1].set_xlabel('最后接受的参考行（从 0 起算）')
for ax in axes:
    ax.grid(axis='y', alpha=.20)
    ax.set_xlim(0,246)
    ax.set_ylim(bottom=0)
fig.suptitle('247 个冻结位置的有限能量与入集时间', x=.12, ha='left', weight='bold')
fig.text(.12,.025,'每条分支核对冻结后的 247 个数学边界。入集时间按 2 ms 步长计；实际停稳与保持时长仍待验证。',fontsize=9)
fig.tight_layout(rect=(.025,.06,1,.94))
paths = ['figures/energy_entry_figure.py']
for ext in ('png','pdf'):
    name = f'figures/thesis_{ext}/F06.{ext}'
    assert not (root / name).exists()
    fig.savefig(root / name, dpi=155)
    paths.append(name)
plt.close(fig)
src = 'figures/numerical_sources/F06.json'
dump(src, dict(columns=['reference_row','positive_defect_upper_uJ','finite_entry_ms'], rows=values, inputs={p:sha(root / p) for p in [energy,entry]}))
paths.append(src)
entry6=dict(id='F06', title='逐前缀有限能量与入集时间', files={p:sha(root/p) for p in paths})
dump('figure_manifest.json', get(root/'figures/全部论文图.json')+[entry6])
