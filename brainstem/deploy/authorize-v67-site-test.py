"""Record an operator's explicit on-site acceptance for this boot's supported 10 s stand.

No CAN writer or HTTP POST. Final motion intent must be supplied from the operator console.
Existing detailed reports, site records and stop latches are never overwritten.
"""
import argparse
from datetime import datetime,timezone
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import time
import paramiko

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location("installer",HERE/"install-v67-control.py")
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
LIB=m.CONTROL+"/lib"
SITE="/run/doso-v67-site"
# Engineering protection for this supported 48 V bench session only. Not BMS specifications.
VBUS=(45.,50.)

def deploy(c,s,statement):
    if not statement.strip():raise ValueError("Missing field operator statement")
    m.check_idle(c)
    old=m.cmd(c,"readlink -f "+LIB)
    if not old.startswith(m.CONTROL+"/"):raise ValueError("Unexpected release root")
    m.cmd(c,f"test ! -e {m.ETC}/commission.json && test ! -e {SITE}/acceptance.json && test ! -L {SITE}")
    stage=m.cmd(c,"install -d -m 755 "+m.CONTROL+"/site-rollouts && mktemp -d "+m.CONTROL+"/site-rollouts/release.XXXXXXXX")
    dest=stage+"/lib"
    m.cmd(c,"set -eu; chmod 755 "+stage+"; cp -a "+m.Q(old)+" "+dest)
    for f in ("guard.py","runtime.py","server.py"):
        p=m.TOOLS/"v67_control"/f;target=dest+"/v67_control/"+f
        s.put(str(p),target+".new")
        m.cmd(c,"set -eu; test \"$(sha256sum "+target+".new | cut -d' ' -f1)\" = "+hashlib.sha256(p.read_bytes()).hexdigest()+"; chmod 644 "+target+".new; mv -T "+target+".new "+target)
    # Render and verify the page before making a real operator click possible.
    m.page(c,s)
    m.check_idle(c);v=m.safety_snapshot(c)
    if not (v["live_preflight"].get("passed") is True and v["enabled"]==[False]*12 and all(e is False for e in v["enabled"]) and v["faults"]==[0]*12 and v["online"]==12):
        raise RuntimeError("Live preflight changed; no site record installed: "+str(v))
    cal_bytes=s.open(m.ETC+"/calibration.json","rb")
    try:blob=cal_bytes.read()
    finally:cal_bytes.close()
    if blob!=(HERE/"v67-calibration.json").read_bytes():raise RuntimeError("Local and board calibration differ")
    cal=json.loads(blob)
    meta=json.loads(m.cmd(c,"python3 - <<'PY'\n"+'''import json, pathlib, time
p=pathlib.Path
d=json.loads(p("/run/doso-v67-control/monitor.json").read_bytes());now=time.monotonic()
print(json.dumps(dict(boot=p("/proc/sys/kernel/random/boot_id").read_text().strip(),vbus=d["vbus_v"],ages=[None if t is None else now-t for t in d["vbus_stamp"]],spi=d["names"])))
PY'''))
    if len(meta["vbus"])!=12 or len(meta["ages"])!=12 or any(type(n) not in (float,int) or not VBUS[0]<=n<=VBUS[1] for n in meta["vbus"]) or any(type(a) not in (float,int) or not 0<=a<=1. for a in meta["ages"]):
        raise RuntimeError("Voltage missing or outside this bench window: "+str(meta))
    if set(meta["spi"])!={"spi1.1","spi4.0","spi4.1"} or len(set(meta["spi"].values()))!=3:
        raise RuntimeError("Incorrect active buses")
    axes=[dict(spi=axis["spi"],motor_id=axis["motor_id"],watchdog_ticks=t,enabled=e,fault=f,vbus_v=b)
          for axis,t,e,f,b in zip(cal["axes"],v["ticks"],v["enabled"],v["faults"],meta["vbus"])]
    record=dict(schema="v67.supported-stand-site-acceptance/v1",scope="supported_stand_145mm",source="operator_attestation",
        operator_statement=statement,boot_id=meta["boot"],calibration_sha256=hashlib.sha256(blob).hexdigest(),
        created_utc=datetime.now(timezone.utc).isoformat(),axes=axes,vbus_window_v=VBUS,
        vbus_window_source="本次 48 V 支撑台架软件保护设定，45–50 V。RS02 手册给出的驱动工作范围为 24–60 V。本设定不是电池 BMS 规格。",
        telemetry_source="RK3588 本次启动会话 HTTPS GET /api/control/state 与 /run/doso-v67-control/monitor.json 实时只读数据；失能状态、故障、0x7028、母线电压分别核对。",
        notes="现场操作者确认同事已做过测试并已落实保护。该确认不提供逐项原始机械测量或停机时长。")
    raw=(json.dumps(record,ensure_ascii=False,indent=2)+"\n").encode()
    with s.open(stage+"/acceptance.json","wb") as fp:fp.write(raw)
    m.cmd(c,"chmod 600 "+stage+"/acceptance.json && test \"$(sha256sum "+stage+"/acceptance.json | cut -d' ' -f1)\" = "+hashlib.sha256(raw).hexdigest())
    # Validate the identical bytes as the target Linux service, including owner/path and real boot ID.
    m.cmd(c,"cd "+dest+" && python3 -B - "+stage+"/acceptance.json <<'PY'\n"+'''from pathlib import Path
import sys
from v67_control.guard import Commission
from v67_control.server import load_commission
r=load_commission(Path("/etc/doso-v67-control"),Path(sys.argv[1]))
if not (r.ready and r.authority=="site_attestation"):raise ValueError(r.issues)
PY''')
    _,audit,_=c.exec_command("python3 -B "+m.Q(old+"/v67_control/audit_readonly.py")+" 6",timeout=12)
    if audit.readline().strip()!="Passive capture ready":raise RuntimeError("passive monitor unavailable")
    m.check_idle(c)
    # /run is tmpfs. Preserve earlier releases for rollback, and never touch latch.json.
    m.cmd(c,f"""set -eu
test ! -e {m.ETC}/commission.json; test ! -L {SITE}
test "$(readlink -f {LIB})" = {m.Q(old)}
install -d -m 700 {SITE}
tmp=$(mktemp {SITE}/.site.XXXXXXXX); install -m 600 {stage}/acceptance.json "$tmp"; ln "$tmp" {SITE}/acceptance.json; unlink "$tmp"
ln -s {dest} {stage}/switch; mv -Tf {stage}/switch {LIB}
systemctl restart {m.UNIT}
""")
    auditdata=audit.read().decode().strip()
    if audit.channel.recv_exit_status()!=0:raise RuntimeError("passive audit failed")
    states=[]
    for _ in range(6):
        q=m.safety_snapshot(c);states.append(q);time.sleep(.22)
    folder=HERE.parents[1]/"calibration_records"/"supported_stand";folder.mkdir(parents=True,exist_ok=True)
    output=folder/("site-test-"+datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")+".json")
    output.write_text(json.dumps(dict(acceptance=record,read_only_verification=states,passive_capture=json.loads(auditdata)),ensure_ascii=False,indent=2),encoding="utf-8")
    print("Evidence",output,"\nPassive capture",auditdata)
    print("Status",[(x["state"],x["commission_source"],x["ready"],x["has_start_nonce"],x["reasons"]) for x in states])
    if not any(x["commission_source"]=="site_attestation" and x["ready"] and x["has_start_nonce"] for x in states):
        print("No automatic motion or retry. Check current state and interlocks.",file=sys.stderr);return 2
    return 0

def main():
    p=argparse.ArgumentParser();p.add_argument("--operator-statement",required=True);a=p.parse_args()
    with paramiko.SSHClient() as c:
        c.load_host_keys(os.path.expanduser("~/.ssh/known_hosts"));pw=os.environ.get("V67_SSH_PASSWORD")
        c.connect(m.HOST,username="root",password=pw,allow_agent=not pw,look_for_keys=not pw,timeout=8,banner_timeout=8)
        with c.open_sftp() as s:return deploy(c,s,a.operator_statement)
if __name__=="__main__":sys.exit(main())
