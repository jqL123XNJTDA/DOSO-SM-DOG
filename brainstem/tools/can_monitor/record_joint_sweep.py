"""Capture timestamped snapshots of the RK3588 passive angle cache.

Uses a single fixed GET endpoint, has no access to CAN, and never wakes the
voltage/pose sampler. A STOP file in the run directory ends the capture.
"""
import argparse
import datetime as dt
import http.client
import json
import math
import os
from pathlib import Path
import time

HOST, PORT, ROUTE = '192.168.1.131', 8092, '/api/calibration'
LEGS = [('FR', 'spi1.1', 'CAN 6', 1), ('FL', 'spi1.1', 'CAN 6', 4),
        ('RR', 'spi4.0', 'CAN 2', 1), ('RL', 'spi4.1', 'CAN 3', 1)]
BINDINGS = {(leg, kind, spi, port, start+i) for leg,spi,port,start in LEGS
            for i,kind in enumerate(('hip', 'thigh', 'calf'))}


def now():
    return dt.datetime.now(dt.timezone.utc).isoformat(timespec='milliseconds')


def fetch():
    conn = http.client.HTTPConnection(HOST, PORT, timeout=1.1)
    try:
        conn.request('GET', ROUTE)
        resp = conn.getresponse()
        if resp.status != 200:
            raise ValueError('HTTP %d' % resp.status)
        data = resp.read(65537)
        if len(data) > 65536:
            raise ValueError('oversized snapshot')
        snap = json.loads(data)
        rows = snap['joints']
        if snap.get('ttl_ms') != 1000 or not isinstance(rows,list) or len(rows) != 12:
            raise ValueError('invalid snapshot shape')
        identities = {(r['leg'],r['joint'],r['spi'],r['port'],r['id']) for r in rows}
        if identities != BINDINGS:
            raise ValueError('wire identity mismatch')
        return rows
    finally:
        conn.close()


TARGET_RL_CALF = ('RL', 'calf', 'spi4.1', 'CAN 3', 3)


def select_rows(rows, target):
    if target is None:
        return rows
    selected = [r for r in rows if (r.get('leg'), r.get('joint'), r.get('spi'), r.get('port'), r.get('id')) == target]
    if len(selected) != 1:
        raise ValueError('target binding mismatch')
    return selected


def capture(folder, timeout, rate, target=None):
    folder.mkdir(parents=True,exist_ok=False)
    st = time.monotonic()
    rows_read = failures = 0
    report = {'url':'http://%s:%s%s'%(HOST,PORT,ROUTE), 'start_utc':now(), 'requested_hz':rate,
              'max_duration_s':timeout, 'raw_log':'capture.jsonl','status':'recording',
              'selected_binding': target, 'first_selected_online_utc':None,
              'any_sequence_change':0, 'last_error':None}
    if target is None: report['first_all_12_utc']=None
    last, moving, ranges = {}, set(), {}
    def write_status():
        report.update(snapshots=rows_read, read_failures=failures, updated_utc=now(),
                      elapsed_s=round(time.monotonic()-st,2),any_sequence_change=len(moving),
                      observed_raw_span_deg={k:round(math.degrees(hi-lo),2) for k,(lo,hi) in ranges.items()})
        tmp=folder/'status.new'
        tmp.write_text(json.dumps(report,indent=2,allow_nan=False),'utf-8')
        os.replace(str(tmp),str(folder/'status.json'))
    write_status()
    next_status=st
    reason='duration_limit'
    try:
        with (folder/'capture.jsonl').open('x', encoding='utf-8',buffering=1) as f:
            while time.monotonic()-st < timeout:
                if (folder/'STOP').exists():
                    reason='operator_stop'
                    break
                start=time.monotonic()
                rec={'t_utc':now(),'t_elapsed_s':round(start-st,4)}
                try:
                    rows=select_rows(fetch(),target)
                    rec['joints']=rows
                    latency=round((time.monotonic()-start)*1000,1)
                    rec['request_ms']=latency
                    fresh=0
                    for r in rows:
                        if r.get('state')!='online' or not isinstance(r.get('raw_rad'),(float,int)) or not math.isfinite(r['raw_rad']): continue
                        if not isinstance(r.get('age_ms'),(float,int)) or not 0<=r['age_ms']<1000-latency: continue
                        k=r['leg']+'-'+r['joint']; seq=r.get('frame_seq')
                        if type(seq)!=int or seq<0:continue
                        fresh+=1
                        if k in last and seq>last[k]:moving.add(k)
                        last[k]=seq;v=r['raw_rad'];lo,hi=ranges.get(k,(v,v));ranges[k]=min(lo,v),max(hi,v)
                    report['fresh_now']=fresh
                    if fresh==len(rows) and not report['first_selected_online_utc']:
                        report['first_selected_online_utc']=rec['t_utc']
                        if target is None:report['first_all_12_utc']=rec['t_utc']
                    rows_read+=1
                except (ConnectionError,OSError,http.client.HTTPException,KeyError,ValueError,TypeError) as ex:
                    failures+=1;rec.update(joints=[],error=str(ex)[:240]);report['last_error']=rec['error'];report['fresh_now']=0
                f.write(json.dumps(rec,separators=(',',':'),allow_nan=False)+'\n')
                if time.monotonic()>=next_status:
                    write_status();next_status=time.monotonic()+1
                time.sleep(max(0,1/rate-(time.monotonic()-start)))
    except KeyboardInterrupt:
        reason='interrupted'
    except BaseException:
        reason='capture_error'
        raise
    finally:
        report.update(status='stopped',end_utc=now(),stop_reason=reason)
        write_status()


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory',type=Path)
    p.add_argument('--max-seconds',type=int,default=1800)
    p.add_argument('--hz',type=int,default=15)
    p.add_argument('--rl-calf-only',action='store_true',help='store only board CAN3 / spi4.1, motor ID 3')
    a=p.parse_args()
    if not 1<=a.hz<=25 or not 1<=a.max_seconds<=3600:p.error('invalid duration or rate')
    capture(a.directory,a.max_seconds,a.hz,TARGET_RL_CALF if a.rl_calf_only else None)
