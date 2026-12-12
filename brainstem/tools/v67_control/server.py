"""LAN HTTPS control UI. All dispatch is local and allowlisted. No shell API."""
import argparse
import base64
import contextlib
import hashlib
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
import os
from pathlib import Path
import secrets
import signal
import ssl
import sys
import threading
import time

from .runtime import Supervisor

class API:
    def __init__(self,runtime,secret):
        self.runtime=runtime
        self.basic="Basic "+base64.b64encode(("operator:"+secret).encode()).decode()
        self.csrf=secrets.token_urlsafe(32)
        self.epoch=secrets.token_bytes(32)
        self.lock=threading.Lock(); self.stopping=0
    def nonce(self):
        t=str(time.monotonic_ns())
        return t+"."+hmac.new(self.epoch,t.encode(),hashlib.sha256).hexdigest()
    def valid_nonce(self,value):
        if not isinstance(value,str) or len(value)>96:return False
        t,sep,mac=value.partition(".")
        return bool(sep and t.isascii() and t.isdigit() and len(t)<22 and
            0<=time.monotonic_ns()-int(t)<=3_000_000_000 and
            hmac.compare_digest(hmac.new(self.epoch,t.encode(),hashlib.sha256).hexdigest(),mac))
    def state(self):
        s=self.runtime.status()
        with self.lock:return dict(s,csrf=self.csrf,start_nonce=self.nonce() if s["ready"] and not self.stopping else None)
    def action(self,name,data):
        if name=="stop":
            with self.lock:self.stopping+=1;self.epoch=secrets.token_bytes(32)
            try:return self.runtime.stop()
            finally:
                with self.lock:self.stopping-=1;self.epoch=secrets.token_bytes(32)
        if name=="start":
            with self.lock:
                if self.stopping:return 409,dict(ok=False,error="正在请求失能")
                ticket=self.runtime.start_ticket()
                self.epoch=secrets.token_bytes(32)
            return self.runtime.start(ticket)
        if name=="reset":
            with self.lock:
                if self.stopping:return 409,dict(ok=False,error="正在请求失能")
                self.epoch=secrets.token_bytes(32)
            return self.runtime.reset()
        if name=="heartbeat":return self.runtime.heartbeat(data.get("lease"))
        return 404,dict(ok=False,error="未知操作")

class HTTP(BaseHTTPRequestHandler):
    server_version="V67"
    def reply(self,code,data,mime="application/json",extra=None):
        if not isinstance(data,bytes):data=json.dumps(data,ensure_ascii=False,allow_nan=False).encode()
        self.send_response(code); self.send_header("Content-Type",mime)
        self.send_header("Content-Length",str(len(data)))
        self.send_header("Cache-Control","no-store")
        self.send_header("Referrer-Policy","no-referrer");self.send_header("X-Content-Type-Options","nosniff")
        child=self.path.partition("?")[0]=="/control/pose/"
        self.send_header("X-Frame-Options","SAMEORIGIN" if child else "DENY")
        self.send_header("Content-Security-Policy","base-uri 'self'; object-src 'none'; frame-src 'self'; connect-src 'self'; frame-ancestors "+("'self'" if child else "'none'"))
        for k,v in (extra or {}).items():self.send_header(k,v)
        self.end_headers()
        try:self.wfile.write(data)
        except (BrokenPipeError,ConnectionResetError,ssl.SSLError,TimeoutError):pass
    def access(self,post=False):
        if self.headers.get_all("Host",[])!=[self.server.canonical]:
            self.reply(403,{"error":"invalid host"});return False
        if not hmac.compare_digest(self.headers.get("Authorization","").encode(),self.server.api.basic.encode()):
            self.reply(401,{"error":"需要操作员登录"},extra={"WWW-Authenticate":'Basic realm="V67 operator", charset="UTF-8"'});return False
        if post and (self.headers.get_all("Origin",[])!=["https://"+self.server.canonical] or
                not hmac.compare_digest(self.headers.get("X-CSRF-Token","").encode(),self.server.api.csrf.encode())):
            self.reply(403,{"error":"请求来源或控制令牌无效"});return False
        return True
    def do_GET(self):
        if not self.access():return
        path=self.path.partition("?")[0]
        if path=="/api/control/state":
            return self.reply(200,self.server.api.state())
        if path in ("/","/control","/control/"):
            filename,mime="control.html","text/html; charset=utf-8"
        elif path=="/control/pose/":
            filename,mime="pose.html","text/html; charset=utf-8"
        elif path in ("/calibration-model/model.json","/calibration-model/model.bin","/calibration-model/rigid_fold.json","/calibration-model/fold_landmarks.webp"):
            filename="calibration_model/"+path.split("/")[-1]
            mime={".bin":"application/octet-stream",".json":"application/json",".webp":"image/webp"}[Path(filename).suffix]
        else:return self.reply(404,{"error":"not found"})
        try:body=(self.server.webroot/filename).read_bytes()
        except OSError:return self.reply(404,{"error":"asset absent"})
        self.reply(200,body,mime)
    def do_POST(self):
        if not self.access(True):return
        if self.path not in ("/api/control/start","/api/control/stop","/api/control/reset","/api/control/heartbeat"):
            return self.reply(404,{"error":"not found"})
        try:
            if self.headers.get_content_type()!="application/json" or self.headers.get("Transfer-Encoding") or len(self.headers.get_all("Content-Length",[]))!=1:raise ValueError()
            size=int(self.headers["Content-Length"])
            if not 0<size<=1024:raise ValueError()
            obj=json.loads(self.rfile.read(size))
            if not isinstance(obj,dict):raise ValueError()
        except (ValueError,OSError):return self.reply(400,{"error":"invalid request"})
        code,resp=self.server.api.action(self.path.split("/")[-1],obj)
        self.reply(code,resp)
    def log_message(self,*args): pass

class Web(ThreadingHTTPServer):
    daemon_threads=True
    request_queue_size=64
    def finish_request(self,request,address):
        request.settimeout(2.0)
        try:
            with self.tls.wrap_socket(request,server_side=True) as tls:
                super().finish_request(tls,address)
        except (OSError,ssl.SSLError):pass

def load_commission(etc,site_file=None):
    from .guard import Commission
    return Commission.load(etc/"commission.json",etc/"calibration.json")

def main():
    import fcntl
    from .transport import Transport
    from .monitor_cache import Publisher
    from v67_shadow_imu import ImuInput
    p=argparse.ArgumentParser()
    p.add_argument("--bind",default="192.168.1.131");p.add_argument("--port",type=int,default=8443)
    p.add_argument("--etc",type=Path,default=Path("/etc/doso-v67-control"))
    p.add_argument("--state-dir",type=Path,default=Path("/var/lib/doso-v67-control"))
    p.add_argument("--webroot",type=Path,required=True)
    a=p.parse_args();logging.basicConfig(level=logging.INFO)
    # A second process on this boot cannot claim the control bus or the IMU.
    lock=(a.state_dir/"service.lock").open("a")
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    secret=(a.etc/"operator.key").read_text().strip()
    if len(secret)<32:raise ValueError("missing secure operator credential")
    cal=a.etc/"calibration.json"
    com=load_commission(a.etc,Path("/run/doso-v67-site/acceptance.json"))
    server=Web((a.bind,a.port),HTTP);server.webroot=a.webroot
    server.tls=ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER);server.tls.minimum_version=ssl.TLSVersion.TLSv1_2
    server.tls.load_cert_chain(a.etc/"cert.pem",a.etc/"key.pem")
    server.canonical=f"{a.bind}:{a.port}"
    with ImuInput() as imu:
        cache=Publisher()
        runtime=Supervisor(com,lambda:Transport(cal,commission=com,imu=imu),a.state_dir/"latch.json",imu=imu,cache=cache)
        server.api=API(runtime,secret)
        def finish(*_): threading.Thread(target=server.shutdown,daemon=True).start()
        signal.signal(signal.SIGTERM,finish);signal.signal(signal.SIGINT,finish)
        runtime.boot()
        try:server.serve_forever(poll_interval=.15)
        finally:runtime.shutdown();cache.close();server.server_close()

if __name__=="__main__":main()
