"""Bind each requested transaction integrity condition to the exact new software receipts."""
import sys
from pathlib import Path
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/"audit"))
from assemble import get,writecsv
C=[
 ("外部预留持久化后本地进程崩溃","witness/W01 parent/P17"),
 ("本地提交后外部连接中断","witness/W02 parent/P18"),
 ("外部序号落后","witness/W03"),
 ("外部账本头改变","witness/W04 witness/W22"),
 ("本地父端和观察者同时恢复旧副本","witness/W05"),
 ("两个不同 Ubuntu 进程并发争用同一预算","witness/W06"),
 ("新 PID 重复请求","witness/W07"),
 ("同 trial、新 nonce","witness/W08"),
 ("新 trial、旧 nonce","witness/W09"),
 ("复用旧 challenge","witness/W10"),
 ("观察者密钥改变","witness/W11 parent/P19"),
 ("父端进程身份改变","witness/W12 parent/P20"),
 ("运行库绑定变化","witness/W13 parent/P21"),
 ("外部服务持久数据恢复后查询已用请求","witness/W14 witness/W24"),
 ("外部服务重启与活动事务代次变化","witness/W15 parent/P28"),
 ("本地快照恢复后重新连到已重启的测试服务","witness/W16"),
 ("重放历史 ACK","parent/P23"),
 ("重放历史 GRANT","parent/P24"),
 ("观察者失联","parent/P22"),
 ("预留后或入口后进程崩溃","parent/P17 parent/P25 parent/P26")]
def main():
    by_id={r["id"]:r for r in get("fault_injection/QUALIFICATION_RESULTS.json")["cases"]}
    out=[]
    for i,(condition,ids) in enumerate(C,1):
        ids=ids.split()
        rs=[by_id[k] for k in ids]
        out.append(dict(requirement=i,condition=condition,test_ids=" | ".join(ids),
            observed=" | ".join(str(r["observed"]) for r in rs),raw_files=" | ".join(r["raw"] for r in rs),
            all_matched=all(r["passed"] for r in rs),scope="本机独立进程 / 软件替身 / 正式预算0"))
    writecsv("fault_injection/TRANSACTION_REQUIREMENTS.csv",out)
if __name__=="__main__":main()
