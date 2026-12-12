"""Run the narrow V67 reporting/watchdog utility via pinned SSH; store its raw evidence locally."""
import hashlib
import json
import os
from datetime import datetime,timezone
from pathlib import Path
import sys
import paramiko

def main():
    stage=sys.argv[1]
    if stage not in ("inspect","report","watchdog","verify"):raise ValueError(stage)
    root=Path(__file__).resolve().parents[2]
    script=(root/"brainstem/tools/v67_control/rs02_setup.py").read_bytes()
    with paramiko.SSHClient() as ssh:
        ssh.load_host_keys(os.path.expanduser("~/.ssh/known_hosts"))
        pw=os.environ.get("V67_SSH_PASSWORD")
        ssh.connect("192.168.1.131",username="root",password=pw,allow_agent=not pw,look_for_keys=not pw,timeout=8,banner_timeout=8)
        cin,out,err=ssh.exec_command("python3 -B - "+stage,timeout=50)
        cin.write(script);cin.flush();cin.channel.shutdown_write()
        raw=out.read().decode();detail=err.read().decode();rc=out.channel.recv_exit_status()
    now=datetime.now(timezone.utc);dest=root/"calibration_records/rs02_setup"
    dest.mkdir(exist_ok=True)
    data=json.loads(raw) if raw.strip() else {}
    data.update(utc=now.isoformat(),exit_code=rc,script_sha256=hashlib.sha256(script).hexdigest(),stderr=detail)
    path=dest/(now.strftime("%Y%m%dT%H%M%S%fZ")+"-"+stage+".json")
    path.write_text(json.dumps(data,indent=2,ensure_ascii=False),encoding="utf-8")
    print(path,flush=True)
    for k,v in data.items():
        if k=="rows":
            for row in v:print(row)
        elif k!="stderr":print(k,v)
    if detail:print(detail,file=sys.stderr)
    sys.exit(rc)
if __name__=="__main__":main()
