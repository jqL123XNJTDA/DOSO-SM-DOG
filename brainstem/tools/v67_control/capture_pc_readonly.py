"""Capture a read-only dashboard screenshot from this Windows user's already-paired bridge."""
import json
import argparse
from pathlib import Path
import subprocess
import pc_bridge as b


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument("--check-click", action="store_true",
                        help="verify the non-actuating test button in a fresh browser session")
    mode.add_argument("--live-window", action="store_true",
                      help="verify separate live 0.5 s evidence and start permission, and save a distinct screenshot")
    mode.add_argument("--ready-no-click", action="store_true",
                      help="verify operator-confirmed ready state and enabled start button using only GET, without any clicks")
    args=parser.parse_args()
    cfg=b.Config(json.loads(b.dpapi(b.store_path().read_bytes(),True)))
    if not b.probe(cfg):raise SystemExit("The running local bridge does not match the paired credentials.")
    ticket=b.Sessions(cfg).ticket()
    cmd=["node",str(Path(__file__).with_name("capture_pc_readonly.cjs"))]
    if args.check_click:cmd.append("--check-click")
    if args.live_window:cmd.append("--live-window")
    if args.ready_no_click:cmd.append("--ready-no-click")
    raise SystemExit(subprocess.run(cmd,input=b.ORIGIN+"/_local/open#"+ticket,text=True,
                                    timeout=45,check=False).returncode)
