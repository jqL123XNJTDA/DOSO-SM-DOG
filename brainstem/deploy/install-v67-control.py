"""Install V67 console over pinned SSH. Never calls a motor action endpoint.

Usage: python install-v67-control.py install | check | pair | page | preflight
Set V67_SSH_PASSWORD in the caller environment, or use an SSH key/agent.
Only the uncommissioned machine can be upgraded by this unattended installer.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import posixpath
import shlex
import subprocess
import sys
import time
import paramiko

ROOT=Path(__file__).resolve().parents[1]
TOOLS=ROOT/"tools"
CONTROL="/opt/doso-v67-control"
ETC="/etc/doso-v67-control"
MON="/opt/doso-can-monitor"
UNIT="doso-v67-control.service"
HOST="192.168.1.131"
Q=shlex.quote

def cmd(c,command,timeout=40):
    _,out,err=c.exec_command(command,timeout=timeout)
    data=out.read(); errors=err.read()
    if out.channel.recv_exit_status():raise RuntimeError(errors.decode(errors="replace") or data.decode(errors="replace") or "Board command failed")
    return data.decode().strip()

def fetch(c,s,path):
    with s.open(path,"rb") as f:return f.read().decode().strip()

def safety_snapshot(c):
    """GET-only, excludes credentials and launch nonces. Preserve the operator's persisted latch."""
    return json.loads(cmd(c,"python3 - <<'PY'\n"+'''import base64,json,ssl,urllib.request as u
from pathlib import Path
p=Path("/etc/doso-v67-control"); f=Path("/var/lib/doso-v67-control/latch.json")
h={"Authorization":"Basic "+base64.b64encode(("operator:"+(p/"operator.key").read_text().strip()).encode()).decode()}
with u.urlopen(u.Request("https://192.168.1.131:8443/api/control/state",headers=h),context=ssl.create_default_context(cafile=str(p/"cert.pem")),timeout=3) as r:v=json.load(r)
t=v["telemetry"]
print(json.dumps({k:v[k] for k in ("active","ready","state","commissioned","reasons","stop_pending")}|dict(commission_source=v.get("commission_source"),has_start_nonce=bool(v.get("start_nonce")),latch=json.loads(f.read_bytes()).get("state") if f.exists() else "absent",record=(p/"commission.json").exists(),enabled=t["enabled"],faults=t["faults"],ticks=t["drive_timeout_ticks"],online=t["joints_online"],live_preflight=v.get("live_preflight"))))
PY'''))

def check_idle(c):
    v=safety_snapshot(c)
    if not (v["state"]=="IDLE" and v["active"] is False and v["ready"] is False and v["stop_pending"] is False
            and v["commissioned"] is False and not v["record"] and v["latch"] in ("idle","absent")
            and v["online"]==12 and len(v["enabled"])==12 and all(x is False for x in v["enabled"])
            and v["faults"]==[0]*12 and not any("驱动的新鲜使能" in s for s in v["reasons"])):
        raise RuntimeError("Uncommissioned IDLE and 12 fresh disabled drives required; leaving the controller untouched: "+str(v))

def preflight(c,s):
    """Install only the live-preflight observer on a confirmed inhibited machine. No reset or latch writes."""
    check_idle(c)
    src=cmd(c,"readlink -f "+CONTROL+"/lib")
    if not(src.startswith(CONTROL+"/releases/") or src.startswith(CONTROL+"/preflight-rollouts/")):raise RuntimeError("Unexpected lib root")
    files={f:TOOLS/"v67_control"/f for f in ("guard.py","runtime.py")}
    upgraded=all(cmd(c,"sha256sum "+Q(src+"/v67_control/"+f)).split()[0]==hashlib.sha256(p.read_bytes()).hexdigest() for f,p in files.items())
    if not upgraded:
        out=cmd(c,"install -d -m 755 "+CONTROL+"/preflight-rollouts && mktemp -d "+CONTROL+"/preflight-rollouts/release.XXXXXXXX")
        dest=out+"/lib"
        cmd(c,"set -eu; chmod 755 "+Q(out)+"; cp -a "+Q(src)+" "+Q(dest))
        for f,p in files.items():
            destfile=dest+"/v67_control/"+f
            s.put(str(p),destfile+".stage")
            cmd(c,"set -eu; test \"$(sha256sum "+Q(destfile+".stage")+" | cut -d' ' -f1)\" = "+hashlib.sha256(p.read_bytes()).hexdigest()+"; chmod 644 "+Q(destfile+".stage")+"; mv "+Q(destfile+".stage")+" "+Q(destfile))
        cmd(c,"cd "+Q(dest)+" && /usr/bin/python3 -B -c 'from v67_control.runtime import Supervisor; from v67_control.guard import Guard'")
        _,audit,_=c.exec_command("python3 -B "+Q(src+"/v67_control/audit_readonly.py")+" 8",timeout=15)
        if audit.readline().strip()!="Passive capture ready":raise RuntimeError("CAN passive audit unavailable")
        check_idle(c)
        cmd(c,"set -eu; test \"$(readlink -f "+CONTROL+"/lib)\" = "+Q(src)+"; ln -s "+Q(dest)+" "+Q(out+"/switch")+"; mv -Tf "+Q(out+"/switch")+" "+CONTROL+"/lib; systemctl restart "+UNIT)
        data=audit.read().decode().strip()
        if audit.channel.recv_exit_status()!=0:raise RuntimeError("CAN audit failed")
        observed=json.loads(data);print("Passive CAN audit",observed)
        if observed["actuation_or_write_frames"]:raise RuntimeError("Unexpected CAN commands observed. Web rollout halted.")
    for _ in range(5):
        v=safety_snapshot(c)
        if not isinstance(v["live_preflight"],dict):raise RuntimeError("No live diagnostic from supervisor")
        print(json.dumps(v,ensure_ascii=False));time.sleep(.22)
    page(c,s)

def page(c,s):
    """Replace just the operator HTML without restarting the supervisor or changing its release."""
    local=TOOLS/"can_monitor/control.html"
    sha=hashlib.sha256(local.read_bytes()).hexdigest()
    web=CONTROL+"/www"
    # Overlay the static assets from the currently running deployment. Keep previous releases intact.
    src=cmd(c,"readlink -f "+Q(web))
    if not src.startswith(CONTROL+"/") or not src:raise RuntimeError("unexpected webroot")
    pid=cmd(c,"systemctl show -p MainPID --value "+UNIT)
    if not pid.isdigit() or int(pid)<=0:raise RuntimeError("supervisor unavailable")
    if cmd(c,"sha256sum "+Q(src+"/control.html")).split()[0]!=sha:
        d=cmd(c,"install -d -m 755 "+CONTROL+"/web-updates && mktemp -d "+CONTROL+"/web-updates/page.XXXXXXXX")
        s.put(str(local),d+"/control.html")
        cmd(c,f"""set -eu
test "$(sha256sum {Q(d+'/control.html')} | cut -d' ' -f1)" = {sha}
chmod 755 {Q(d)}; chmod 644 {Q(d+'/control.html')}
for f in pose.html calibration_model; do asset=$(realpath -e {Q(src)}/$f); ln -s "$asset" {Q(d)}/$f; done
test "$(readlink -f {Q(web)})" = {Q(src)}
ln -s {Q(d)} {Q(d+'.link')}; mv -Tf {Q(d+'.link')} {Q(web)}
""")
    print(cmd(c,"python3 - "+sha+" <<'PY'\n"+'''import base64,hashlib,ssl,sys,urllib.request as u
from pathlib import Path
p=Path("/etc/doso-v67-control")
h={"Authorization":"Basic "+base64.b64encode(("operator:"+(p/"operator.key").read_text().strip()).encode()).decode()}
with u.urlopen(u.Request("https://192.168.1.131:8443/control/",headers=h),context=ssl.create_default_context(cafile=str(p/"cert.pem")),timeout=3) as r:
    assert hashlib.sha256(r.read()).hexdigest()==sys.argv[1]
print("Verified served HTML via HTTPS GET.")
PY'''))
    if cmd(c,"systemctl show -p MainPID --value "+UNIT)!=pid:raise RuntimeError("supervisor PID changed")
    print("Supervisor PID unchanged:",pid)

def install(c,s):
    cmd(c,f"set -eu; ! systemctl is-active --quiet doso-brainstem.service; test -r {MON}/server.py")
    base="lib/v67_control/"
    files={base+f:TOOLS/"v67_control"/f for f in ("guard.py","transport.py","runtime.py","server.py","monitor_cache.py")}
    for f in ("lope12_calibration.py","v67_shadow_imu.py","v67_shadow_capture.py"): files["lib/"+f]=TOOLS/f
    files[base+"audit_readonly.py"]=TOOLS/"v67_control/audit_readonly.py"
    for f in ("pose.html","control.html"):files["www/"+f]=TOOLS/"can_monitor"/f
    for f in ("model.json","model.bin","rigid_fold.json","fold_landmarks.webp"):files["www/calibration_model/"+f]=TOOLS/"can_monitor/calibration_model"/f
    for f in ("index.html","server.py","pose.html","model_static.py","calibration.py","imu.py"):files["monitor/"+f]=TOOLS/"can_monitor"/f
    files["monitor/monitor_cache.py"]=TOOLS/"v67_control/monitor_cache.py"
    files["deploy/"+UNIT]=ROOT/"deploy"/UNIT
    files["deploy/calibration.json"]=ROOT/"deploy/v67-calibration.json"
    manifest={p:hashlib.sha256(f.read_bytes()).hexdigest() for p,f in files.items()}
    release=CONTROL+"/releases/"+hashlib.sha256(json.dumps(manifest,sort_keys=True).encode()).hexdigest()[:20]
    dirs=" ".join(Q(release+"/"+p) for p in sorted({posixpath.dirname(k) for k in files}))
    cmd(c,f"set -eu; umask 022; mkdir -p {dirs}; install -d -m 755 {ETC}")
    for p,f in files.items():
        dest=release+"/"+p; sha=manifest[p]
        if cmd(c,"if test -f "+Q(dest)+"; then sha256sum "+Q(dest)+" | cut -d' ' -f1; fi")==sha:continue
        part=dest+".upload";s.put(str(f),part)
        cmd(c,"set -eu; test \"$(sha256sum "+Q(part)+" | cut -d' ' -f1)\" = "+sha+"; chmod 644 "+Q(part)+"; mv "+Q(part)+" "+Q(dest))
    _,audit,ae=c.exec_command("python3 -B "+Q(release+"/"+base+"audit_readonly.py")+" 9",timeout=20)
    if audit.readline().strip()!="Passive capture ready":raise RuntimeError("passive audit did not open CAN buses")
    cmd(c,f"""set -eu
cd {release}/lib
python3 -B -c 'import v67_control.server, v67_control.transport, v67_control.guard, v67_control.monitor_cache, v67_shadow_imu'
cd {release}/monitor
python3 -B -c 'import server, monitor_cache'
cd {ETC}
umask 077
test -s operator.key || openssl rand -hex 24 > operator.key
if ! test -s cert.pem && ! test -s key.pem; then
openssl req -x509 -newkey rsa:2048 -nodes -sha256 -days 825 -subj /CN={HOST} -addext subjectAltName=IP:{HOST} -addext basicConstraints=critical,CA:FALSE -keyout key.pem -out cert.pem 2>/dev/null
fi
test -s key.pem; test -s cert.pem; chmod 600 key.pem operator.key; chmod 644 cert.pem
backup={CONTROL}/backups/$(date +%Y%m%d-%H%M%S)
mkdir -p "$backup"; cp -p {MON}/server.py {MON}/index.html {MON}/pose.html "$backup"/
rm -f /var/lib/doso-v67-control/latch.json
systemctl stop doso-can-monitor.service
trap 'systemctl start doso-can-monitor.service || true' EXIT
install -m 644 {release}/deploy/calibration.json {ETC}/calibration.json
for p in lib www; do ln -sfn {release}/$p {CONTROL}/$p.new; mv -Tf {CONTROL}/$p.new {CONTROL}/$p; done
for f in {release}/monitor/*; do install -m 644 "$f" {MON}/; done
install -m 644 {release}/deploy/{UNIT} /etc/systemd/system/{UNIT}
systemctl daemon-reload
systemctl enable {UNIT}
systemctl restart {UNIT}
systemctl start doso-can-monitor.service
trap - EXIT
""")
    seen=audit.read().decode().strip()
    if audit.channel.recv_exit_status():raise RuntimeError("Passive audit incomplete")
    print("Installed",release,seen)

def check(c):
    # Authenticate locally on board. Do not print operator credentials or action nonces.
    report=cmd(c,"python3 - <<'PY'\n"+'''import urllib.request as u, ssl, base64, json, time
from pathlib import Path
root=Path("/etc/doso-v67-control")
ctx=ssl.create_default_context(cafile=str(root/"cert.pem"))
auth="Basic "+base64.b64encode(("operator:"+(root/"operator.key").read_text().strip()).encode()).decode()
def get(p):
    with u.urlopen(u.Request("https://192.168.1.131:8443"+p,headers={"Authorization":auth}),context=ctx,timeout=3) as r:return r.read()
print("page,pose,CAD bytes:",*[len(get(p)) for p in ("/control/","/control/pose/?control=1","/calibration-model/model.bin")])
for _ in range(3):
    s=json.loads(get("/api/control/state"));t=s["telemetry"]
    print(json.dumps(dict(state=s["state"],ready=s["ready"],active=s["active"],commissioned=s["commissioned"],online=t["joints_online"],ages_ms=t["joint_age_ms"],q_rad=t["q_rad"],imu_ms=t["imu_age_ms"],tilt=t["tilt_deg"],quat=t["quat_wxyz"],timeout_ticks=t["drive_timeout_ticks"],enabled=t["enabled"],blockers=s["reasons"]),ensure_ascii=False));time.sleep(.3)
for p in ("/","/api/calibration","/api/status","/api/imu","/pose/"):
    with u.urlopen("http://192.168.1.131:8092"+p,timeout=3) as r:print("monitor",p,r.status,len(r.read()))
PY''')
    print(report);print(cmd(c,"systemctl is-active doso-v67-control doso-can-monitor; ip -br link show type can; cat /run/brainstem-can.env"))

def main():
    p=argparse.ArgumentParser();p.add_argument("action",choices=("install","check","pair","page","preflight"));a=p.parse_args()
    with paramiko.SSHClient() as c:
        c.load_host_keys(os.path.expanduser("~/.ssh/known_hosts"))
        pw=os.environ.get("V67_SSH_PASSWORD")
        c.connect(HOST,username="root",password=pw,allow_agent=not pw,look_for_keys=not pw,timeout=8,banner_timeout=8)
        if a.action=="check":return check(c)
        with c.open_sftp() as s:
            if a.action=="install":return install(c,s)
            if a.action=="page":return page(c,s)
            if a.action=="preflight":return preflight(c,s)
            payload=dict(operator_key=fetch(c,s,ETC+"/operator.key"),cert_pem=fetch(c,s,ETC+"/cert.pem")+"\n")
            subprocess.run([sys.executable,"-B",str(TOOLS/"v67_control/pc_bridge.py"),"init"],input=json.dumps(payload).encode(),check=True)

if __name__=="__main__":main()
