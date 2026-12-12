"""Windows per-user loopback bridge for the V67 operator. No third-party dependencies."""
import argparse
import base64
import ctypes
from ctypes import wintypes
import hashlib
import hmac
import http.client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import re
import secrets
import socket
import ssl
import subprocess
import sys
import tempfile
import threading
import time
import webbrowser

HOST, PORT = "127.0.0.1", 18145
LOCAL = "%s:%d" % (HOST, PORT)
ORIGIN = "http://" + LOCAL
BOARD, TLS_PORT = "192.168.1.131", 8443
UP = "%s:%d" % (BOARD, TLS_PORT)
GET = {"/", "/control", "/control/", "/api/control/state", "/control/pose/", "/control/pose/?control=1",
       "/calibration-model/model.json", "/calibration-model/model.bin", "/calibration-model/rigid_fold.json",
       "/calibration-model/fold_landmarks.webp"}
POST = {"/api/control/" + s for s in ("start", "stop", "reset", "heartbeat")}
MAX_ASSET = 12 * 1024 * 1024
BOOT = """<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>V67 本机控制台</title>
<h1>V67 本机控制台</h1><p id="m">请在这台电脑上双击 open_control.cmd 打开操作员会话。</p>
<script>(async()=>{const t=location.hash.slice(1);history.replaceState(null,'',location.pathname);
if(!t)return; try{let r=await fetch('/_local/session',{method:'POST',mode:'same-origin',
credentials:'same-origin',headers:{'Content-Type':'application/json'},body:JSON.stringify({ticket:t})});
if(r.ok){sessionStorage.setItem('v67bridge',(await r.json()).cap);location.replace('/control/')}else throw Error()}catch(e){document.querySelector('#m').textContent='会话未建立，请重新双击 open_control.cmd。'}})()</script></html>""".encode()

# Browsers scope cookies by host, not by port. A second, origin-bound capability
# makes a cookie sent to a different loopback port insufficient to read or act.
PROOF = b"""<script>(()=>{if(!sessionStorage.getItem('v67bridge')){location.replace('/_local/open');return}
const orig=window.fetch.bind(window);window.fetch=(u,o={})=>{
let dest=new URL(u instanceof Request?u.url:u,document.baseURI);
if(dest.origin===location.origin&&dest.pathname.startsWith('/api/control/')){
const h=new Headers(o.headers||(u instanceof Request?u.headers:{}));h.set('X-V67-Local',sessionStorage.getItem('v67bridge')||'');o={...o,headers:h}}
return orig(u,o)}})()</script>"""


def dpapi(data, decrypt=False):
    if os.name != "nt": raise OSError("Windows DPAPI is required")
    class Blob(ctypes.Structure):
        _fields_ = [("cb", wintypes.DWORD), ("ptr", ctypes.POINTER(ctypes.c_ubyte))]
    inp = ctypes.create_string_buffer(data)
    src = Blob(len(data), ctypes.cast(inp, ctypes.POINTER(ctypes.c_ubyte)))
    out = Blob()
    dll = ctypes.WinDLL("Crypt32", use_last_error=True)
    kernel = ctypes.WinDLL("Kernel32", use_last_error=True)
    fn = dll.CryptUnprotectData if decrypt else dll.CryptProtectData
    fn.argtypes = [ctypes.POINTER(Blob), ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
                   wintypes.DWORD, ctypes.POINTER(Blob)]
    fn.restype = wintypes.BOOL
    kernel.LocalFree.argtypes = [ctypes.c_void_p]
    kernel.LocalFree.restype = ctypes.c_void_p
    # UI_FORBIDDEN. No LOCAL_MACHINE flag, no registry or global CA changes.
    if not fn(ctypes.byref(src), None, None, None, None, 1, ctypes.byref(out)):
        raise ctypes.WinError(ctypes.get_last_error())
    try: return ctypes.string_at(out.ptr, out.cb)
    finally:
        ctypes.memset(out.ptr, 0, out.cb)
        kernel.LocalFree(out.ptr)


class Config:
    def __init__(self, cfg):
        key, pem = cfg["operator_key"], cfg["cert_pem"]
        if not isinstance(key,str) or not 32<=len(key)<=256 or not key.isascii() or not all(33<=ord(c)<=126 for c in key):
            raise ValueError("invalid operator key")
        if not isinstance(pem,str) or len(pem)>24576 or pem.count("BEGIN CERTIFICATE")!=1: raise ValueError("invalid certificate")
        self.pin = hashlib.sha256(ssl.PEM_cert_to_DER_cert(pem.strip())).digest()
        self.tls = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        self.tls.minimum_version = ssl.TLSVersion.TLSv1_2
        self.tls.load_verify_locations(cadata=pem)
        self.auth = "Basic "+base64.b64encode(("operator:"+key).encode("ascii")).decode("ascii")
        self.mac = hmac.digest(key.encode("ascii"), b"v67-local-bridge-v1"+self.pin, "sha256")
    def sign(self, msg):
        return hmac.new(self.mac,msg.encode("ascii"),hashlib.sha256).hexdigest()


def store_path():
    if os.name!="nt" or not os.environ.get("LOCALAPPDATA"): raise OSError("Windows LOCALAPPDATA is required")
    return Path(os.environ["LOCALAPPDATA"])/"DosoV67Control"/"operator.dpapi"


def initialize(raw, path=None):
    if len(raw)>32768: raise ValueError("oversized")
    r=json.loads(raw.decode("utf-8-sig"))
    if not isinstance(r,dict) or set(r)!={"operator_key","cert_pem"}: raise ValueError("invalid credential bundle")
    cfg=Config(r)
    p=path or store_path(); p.parent.mkdir(exist_ok=True,parents=True)
    with tempfile.NamedTemporaryFile(dir=str(p.parent),delete=False) as f:
        tmp=Path(f.name)
        try: f.write(dpapi(json.dumps(r).encode())); f.flush(); os.fsync(f.fileno())
        except BaseException: f.close();tmp.unlink();raise
    try: os.replace(tmp,p)
    finally:
        if tmp.exists():tmp.unlink()
    return cfg


class Pinned(http.client.HTTPSConnection):
    def __init__(self,cfg):
        super().__init__(BOARD,TLS_PORT,context=cfg.tls,timeout=2.5); self.pin=cfg.pin
    def connect(self):
        super().connect()
        try:
            ser=self.sock.getpeercert(binary_form=True)
            if not ser or not hmac.compare_digest(hashlib.sha256(ser).digest(),self.pin):
                raise ssl.SSLError("board certificate fingerprint changed")
        except BaseException: self.close(); raise


class Sessions:
    def __init__(self,cfg):
        self.cfg=cfg; self.cookie=secrets.token_hex(32);self.cap=secrets.token_hex(32); self.redeemed={};self.lock=threading.Lock()
    def ticket(self):
        data="%d.%s"%(int(time.time()),secrets.token_hex(16))
        return data+"."+self.cfg.sign("url:"+data)
    def redeem(self,t):
        if not isinstance(t,str) or not re.fullmatch(r"[0-9]{10,12}\.[a-f0-9]{32}\.[a-f0-9]{64}",t):return False
        data,mac=t.rsplit(".",1);issued=int(data.split(".",1)[0]);now=time.time()
        if not 0<=now-issued<=30 or not hmac.compare_digest(self.cfg.sign("url:"+data),mac):return False
        with self.lock:
            self.redeemed={k:v for k,v in self.redeemed.items() if now-v<=30}
            if t in self.redeemed:return False
            self.redeemed[t]=issued;return True


class HTTP(BaseHTTPRequestHandler):
    server_version="V67Local"
    def log_message(self,*args): pass
    def reply(self,code,body=b"",mime="application/json",headers=None):
        self.send_response(code)
        out=dict({"Content-Type":mime,"Content-Length":str(len(body)),"Cache-Control":"no-store","Referrer-Policy":"no-referrer",
                  "X-Content-Type-Options":"nosniff","X-Frame-Options":"DENY","Cross-Origin-Resource-Policy":"same-origin",
                  "Content-Security-Policy":"default-src 'none'; script-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'"},
                 **(headers or {}))
        for k,v in out.items():self.send_header(k,v)
        self.end_headers()
        try:self.wfile.write(body)
        except OSError: pass
    def fail(self,code,msg):
        self.reply(code,json.dumps({"error":msg},ensure_ascii=False).encode())
    def allowed(self,post):
        if self.headers.get_all("Host",[])!=[LOCAL] or self.client_address[0]!=HOST:return False
        origins=self.headers.get_all("Origin",[])
        if (post or origins) and origins!=[ORIGIN]:return False
        if self.headers.get_all("Sec-Fetch-Site",[]) not in ([],["same-origin"],["none"]):return False
        return not self.headers.get_all("Transfer-Encoding") and not self.headers.get_all("Expect")
    def auth(self):
        cookies=self.headers.get_all("Cookie",[])
        if len(cookies)!=1:return False
        tokens=[v.strip().split("=",1)[1] for v in cookies[0].split(";") if v.strip().startswith("v67pc=")]
        return len(tokens)==1 and hmac.compare_digest(tokens[0].encode("latin1"),self.server.sessions.cookie.encode())
    def proof(self):
        cap=self.headers.get_all("X-V67-Local",[])
        return len(cap)==1 and hmac.compare_digest(cap[0].encode("latin1"),self.server.sessions.cap.encode())
    def do_GET(self):
        if not self.allowed(False) or self.headers.get_all("Content-Length"):return self.fail(403,"请求来源无效")
        if self.path=="/_local/probe":
            val=self.headers.get_all("X-V67-Probe",[])
            if len(val)!=1 or not re.fullmatch("[a-f0-9]{64}",val[0]):return self.fail(400,"probe")
            return self.reply(200,self.server.cfg.sign("probe:"+val[0]).encode(),"text/plain")
        if self.path=="/_local/open" or (self.path in ("/","/control","/control/") and not self.auth()):
            return self.reply(200,BOOT,"text/html; charset=utf-8")
        if self.path not in GET:return self.fail(404,"未知路径")
        if not self.auth():return self.fail(403,"请双击本机 open_control.cmd")
        if self.path=="/api/control/state" and not self.proof():return self.fail(403,"请双击本机 open_control.cmd")
        self.forward("GET",None,{})
    def do_POST(self):
        if not self.allowed(True):return self.fail(403,"请求来源无效")
        if self.path not in POST and self.path!="/_local/session":return self.fail(404,"未知路径")
        cl=self.headers.get_all("Content-Length",[])
        if (self.headers.get_all("Content-Type",[])!=["application/json"] or len(cl)!=1 or not re.fullmatch("[0-9]{1,4}",cl[0])
                or not 0<int(cl[0])<=1024):return self.fail(400,"请求无效")
        body=self.rfile.read(int(cl[0]))
        try:
            obj=json.loads(body)
            if len(body)!=int(cl[0]) or not isinstance(obj,dict):raise ValueError()
        except (ValueError,RecursionError):return self.fail(400,"请求无效")
        if self.path=="/_local/session":
            if not self.server.sessions.redeem(obj.get("ticket")):return self.fail(403,"本机登录凭据已失效")
            return self.reply(200,json.dumps({"cap":self.server.sessions.cap}).encode(),headers={"Set-Cookie":"v67pc="+self.server.sessions.cookie+"; Path=/; HttpOnly; SameSite=Strict"})
        if not self.auth() or not self.proof():return self.fail(403,"请双击本机 open_control.cmd")
        csrf=self.headers.get_all("X-CSRF-Token",[])
        if len(csrf)!=1 or not re.fullmatch(r"[A-Za-z0-9_-]{32,128}",csrf[0]):return self.fail(403,"缺少页面控制令牌")
        self.forward("POST",body,{"Content-Type":"application/json","X-CSRF-Token":csrf[0],"Origin":"https://"+UP})
    def forward(self,method,body,h):
        conn=Pinned(self.server.cfg)
        try:
            conn.request(method,self.path,body=body,headers=dict(h,Host=UP,Authorization=self.server.cfg.auth,Connection="close"))
            res=conn.getresponse()
            if not 200<=res.status<300 and not 400<=res.status<600:return self.fail(502,"板端返回了不支持的响应")
            content=res.read(MAX_ASSET+1)
            if len(content)>MAX_ASSET:return self.fail(502,"板端数据过大")
            if res.status==200 and self.path in ("/","/control","/control/"):
                if b"<head>" not in content:return self.fail(502,"页面格式异常")
                content=content.replace(b"<head>",b"<head>"+PROOF,1)
            sec={k:res.getheader(k) for k in ("Content-Security-Policy","X-Frame-Options") if res.getheader(k)}
            self.reply(res.status,content,res.getheader("Content-Type","application/octet-stream"),sec)
        except (OSError,ssl.SSLError,http.client.HTTPException):
            self.fail(502,"未连接到指定的 RK3588，或板端证书校验失败")
        finally:conn.close()


class Web(ThreadingHTTPServer):
    allow_reuse_address=False
    daemon_threads=True
    def server_bind(self):
        if os.name=="nt":self.socket.setsockopt(socket.SOL_SOCKET,socket.SO_EXCLUSIVEADDRUSE,1)
        super().server_bind()
    def get_request(self):
        sock,addr=super().get_request();sock.settimeout(4);return sock,addr


def probe(cfg):
    conn=http.client.HTTPConnection(HOST,PORT,timeout=.5)
    try:
        nonce=secrets.token_hex(32)
        conn.request("GET","/_local/probe",headers={"X-V67-Probe":nonce})
        r=conn.getresponse()
        return r.status==200 and hmac.compare_digest(r.read(65),cfg.sign("probe:"+nonce).encode())
    except (OSError,http.client.HTTPException):return False
    finally:conn.close()


def main():
    p=argparse.ArgumentParser()
    p.add_argument("action",choices=("init","serve","launch","open"))
    a=p.parse_args()
    if a.action=="init":
        cfg=initialize(sys.stdin.buffer.read(32769))
        print("Stored Windows user credentials. Board SHA-256 "+cfg.pin.hex());return
    cfg=Config(json.loads(dpapi(store_path().read_bytes(),True)))
    if a.action=="serve":
        with Web((HOST,PORT),HTTP) as server:
            server.cfg=cfg; server.sessions=Sessions(cfg); server.serve_forever()
        return
    if not probe(cfg):
        subprocess.Popen([sys.executable,"-B",str(Path(__file__).resolve()),"serve"],stdin=subprocess.DEVNULL,
                         stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,creationflags=subprocess.CREATE_NO_WINDOW)
        for _ in range(50):
            time.sleep(.1)
            if probe(cfg):break
        else:raise OSError("Local bridge is unavailable or port is in use")
    if a.action=="open":
        webbrowser.open(ORIGIN+"/_local/open#"+Sessions(cfg).ticket())
    print(ORIGIN+"/control/")

if __name__=="__main__":
    try:main()
    except (ValueError,KeyError,TypeError,OSError) as e:
        # Never log input or the operator credential.
        print("Bridge failed. Check Windows user credentials, certificate and local port.", file=sys.stderr)
        sys.exit(1)
