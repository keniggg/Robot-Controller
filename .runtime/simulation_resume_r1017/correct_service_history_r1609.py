"""Append a correction without overwriting the earlier status evidence."""
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
sys.path.insert(0, str(W/'tools'))
from experiment_storage import select
from simulation_validation.evidence import reference, write_new

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
O = C/'production_transfer_status_r1607'
receipt = json.loads((O/'REFS.json').read_bytes())
storage = select('ssd')
binding = storage.validate(O, expected=receipt['storage_binding'])
source = W/'src/real-arm/alicia_d_driver/include/alicia_d_driver/physical_reference_ros.hpp'
content = source.read_text()
assert 'auto now=clock();auto e=evidence(now);' in content
assert 'e.sdk_stamp=row.stamp;found_sdk=true;' in content
assert 'e.encoder_stamp=row.stamp;e.encoder=row.q;found_encoder=true;' in content
assert 'else result=core_.prepare(b,r.request_sequence,now,e);' in content
original = O/'STATUS.md'
assert reference(original) == receipt['status']
note = O/'CORRECTION_SERVICE_HISTORY.md'
with note.open('x', encoding='utf-8') as stream:
    stream.write('''# 服务历史样本处理的说明更正

本说明修正相邻 STATUS.md 中“原准备请求仍绑定旧 SDK 时间戳，直接重试也会受到原 binding 检查”这一段的推断范围。两项既有业务修复及其验证结论不变。

原 PhysicalReferenceRos::service 先按最新 SDK 缓存计算 pending_complete，再按 PREPARE 请求指定的时间戳查询保留的 SDK/encoder 历史样本并交给事务内核。只读内核的精确时间戳检查，遗漏了这层服务处理。

因此，在同 word 写入消息真实交付后，只要旧请求引用的样本仍保留、足够新且其余契约成立，同一原始请求可能通过。不能断言它必然需要重新构造请求，也不能预先认定重试会因 binding 时间戳不一致拒绝。有限组件将使用完整原服务而非只调用内核，实测同一请求字节在交付前后的结果，同时保留样本缺失、过期、命令变化等负例。此时尚未执行该组件，尚未应用修复。

1599直接拒绝项 pending_complete=false 的实测结论不变；它不是已完成的第三项修复。旧报告与本更正均保留，未改写原实验结果、生产源码或门限。
''')
review = W/'.runtime/simulation_resume_r1017/staging_resume_r1578/prepare_stationary_independent_review/CORRECTION_ENDPOINT_HISTORY.json'
write_new(O/'CORRECTION_SERVICE_HISTORY.json', dict(schema=1,
    at_utc=datetime.now(timezone.utc).isoformat(), correction=reference(note),
    original_report=reference(original), original_source=reference(source),
    independent_correction=reference(review), component_executed=False,
    production_source_modified=False, helper=reference(__file__), storage_binding=binding))
storage.validate(O, expected=binding)
print(json.dumps(dict(correction=reference(note), production_source_modified=False), ensure_ascii=False))
