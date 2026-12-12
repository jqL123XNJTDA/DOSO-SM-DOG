"""PC bridge regression. Both endpoints bind IPv4 loopback on ephemeral ports, with fresh test keys."""
import datetime
import http.client
import ipaddress
import json
import os
from pathlib import Path
import ssl
import subprocess
import tempfile
import threading
import unittest
from unittest.mock import patch
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer

import pc_bridge as b


class FakeBoard(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def handle(self):
        # Client rejects the deliberately wrong pin immediately after the handshake.
        try:super().handle()
        except (ConnectionResetError,ConnectionAbortedError):pass
    def do_GET(self):
        self.server.records.append((self.path,self.command,self.headers))
        if getattr(self.server,"fixture",False):
            from urllib.parse import urlsplit
            path=urlsplit(self.path).path
            web=Path(__file__).parent.parent/"can_monitor"
            if path=="/api/control/state":
                data=json.dumps(dict(state="IDLE",ready=False,csrf="q"*43,reasons=["offline test"],telemetry=dict(
                  q_rad=[0,-.6,.7,0,.6,-.7]*2,joint_age_ms=[5]*12,imu_age_ms=5,joints_online=12,
                  gravity_body=[0,0,-1],quat_wxyz=[1,0,0,0]))).encode();mime="application/json"
            elif path in ("/control/","/control/pose/"):
                data=(web/("control.html" if path=="/control/" else "pose.html")).read_bytes();mime="text/html; charset=utf-8"
            elif path.startswith("/calibration-model/") and self.path in b.GET:
                data=(web/"calibration_model"/path.rsplit("/",1)[-1]).read_bytes();mime="application/json" if path.endswith(".json") else "application/octet-stream"
            else:
                self.send_error(404);return
            self.send_response(200);self.send_header("Content-Type",mime);self.send_header("Content-Length",str(len(data)))
            child=path=="/control/pose/";self.send_header("X-Frame-Options","SAMEORIGIN" if child else "DENY")
            self.send_header("Content-Security-Policy","base-uri 'self'; object-src 'none'; frame-src 'self'; connect-src 'self'; frame-ancestors "+("'self'" if child else "'none'"))
            self.end_headers();self.wfile.write(data);return
        data=b"<html><head></head></html>" if self.path=="/control/" else b"{}"
        self.send_response(200)
        self.send_header("Content-Length",str(len(data)))
        self.send_header("Content-Type","text/html")
        self.end_headers()
        self.wfile.write(data)
    do_POST=do_GET


@unittest.skipUnless(os.name=="nt","Windows DPAPI")
class TestBridge(unittest.TestCase):
    def test_bridge(self):
        from cryptography import x509
        from cryptography.hazmat.primitives.asymmetric import rsa
        from cryptography.hazmat.primitives import serialization as z, hashes
        def background(server):
            threading.Thread(target=server.serve_forever,daemon=True).start()
            self.addCleanup(server.server_close);self.addCleanup(server.shutdown)
        tmp=tempfile.TemporaryDirectory();self.addCleanup(tmp.cleanup);d=Path(tmp.name)
        key=rsa.generate_private_key(public_exponent=65537,key_size=2048)
        nam=x509.Name([x509.NameAttribute(x509.NameOID.COMMON_NAME,"Loopback")])
        now=datetime.datetime.utcnow()
        crt=(x509.CertificateBuilder().issuer_name(nam).subject_name(nam).public_key(key.public_key()).serial_number(174)
             .not_valid_before(now-datetime.timedelta(days=1)).not_valid_after(now+datetime.timedelta(days=1))
             .add_extension(x509.SubjectAlternativeName([x509.IPAddress(ipaddress.ip_address("127.0.0.1"))]),False).sign(key,hashes.SHA256()))
        c=d/"c";k=d/"k";c.write_bytes(crt.public_bytes(z.Encoding.PEM));k.write_bytes(key.private_bytes(z.Encoding.PEM,z.PrivateFormat.PKCS8,z.NoEncryption()))
        dat={"cert_pem":c.read_text(),"operator_key":"T"*48}
        cfg=b.initialize(json.dumps(dat).encode(),d/"cfg");blob=(d/"cfg").read_bytes()
        self.assertNotIn(b"T"*48,blob);self.assertEqual(json.loads(b.dpapi(blob,True)),dat)
        s=ThreadingHTTPServer(("127.0.0.1",0),FakeBoard);s.records=[]
        tls=ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER);tls.load_cert_chain(c,k);s.socket=tls.wrap_socket(s.socket,server_side=True);background(s)
        p=patch.multiple(b,BOARD="127.0.0.1",TLS_PORT=s.server_port,UP="127.0.0.1:"+str(s.server_port));p.start();self.addCleanup(p.stop)
        bb=b.Web(("127.0.0.1",0),b.HTTP);bb.cfg=cfg;bb.sessions=b.Sessions(cfg);background(bb)
        def req(method,path,heads=None,data=None):
            x=http.client.HTTPConnection("127.0.0.1",bb.server_port,timeout=5)
            try:
                x.request(method,path,body=data,headers={"Host":b.LOCAL,**(heads or {})});r=x.getresponse();return r.status,r.headers,r.read()
            finally:x.close()
        self.assertEqual(req("GET","/")[0],200)
        for bad in ({"Host":"evil"},{"Origin":"https://evil"},{"Sec-Fetch-Site":"cross-site"}):self.assertEqual(req("GET","/",bad)[0],403)
        self.assertEqual(req("GET","/api/control/state")[0],403);self.assertFalse(s.records)
        self.assertEqual(req("GET","https://invalid.invalid/control")[0],404)
        h={"Origin":b.ORIGIN,"Content-Type":"application/json"};body=json.dumps({"ticket":bb.sessions.ticket()})
        self.assertEqual(req("POST","/_local/session",{**h,"Origin":"http://evil"},body)[0],403)
        code,hh,data=req("POST","/_local/session",h,body)
        self.assertEqual(code,200);self.assertIn("HttpOnly",hh["Set-Cookie"]);self.assertEqual(req("POST","/_local/session",h,body)[0],403)
        cookie=hh["Set-Cookie"].split(";")[0];proof=json.loads(data)["cap"]
        for bad in ("/../../etc/passwd","/api/control/start?","/%2f%2fevil","/api/control/state?t=1"):self.assertEqual(req("GET",bad,{"Cookie":cookie})[0],404)
        self.assertEqual(req("GET","/api/control/state",{"Cookie":cookie})[0],403)
        hd={"Cookie":cookie,"X-V67-Local":proof};self.assertEqual(req("GET","/api/control/state",hd)[0],200)
        self.assertIn(b"X-V67-Local",req("GET","/control/",hd)[2])
        self.assertEqual(req("GET","/control/pose/?control=1",hd)[0],200)
        self.assertEqual(req("POST","/api/control/stop",{**hd,**h},"{}")[0],403)
        hdr={**hd,**h,"X-CSRF-Token":"t"*32,"Authorization":"Basic evil","X-Forwarded-For":"bad"}
        self.assertEqual(req("POST","/api/control/stop",{**hdr,"Origin":"http://evil"},"{}")[0],403)
        self.assertEqual(req("POST","/api/control/stop",hdr,"{}")[0],200)
        u=s.records[-1][2];self.assertEqual(u["Authorization"],cfg.auth);self.assertEqual(u["Origin"],"https://"+b.UP)
        for name in ("Cookie","X-V67-Local","X-Forwarded-For"):self.assertIsNone(u.get(name))
        n=len(s.records);pin=cfg.pin;cfg.pin=os.urandom(32)
        self.assertEqual(req("GET","/api/control/state",hd)[0],502);self.assertEqual(len(s.records),n)
        self.assertEqual(req("GET","/_local/probe",{"X-V67-Probe":"0"*64})[-1],cfg.sign("probe:"+"0"*64).encode())
        if os.environ.get("V67_TEST_LOCAL_CHROME")=="1":
            cfg.pin=pin;s.fixture=True;s.records=[]
            origin="http://127.0.0.1:"+str(bb.server_port)
            with patch.multiple(b,LOCAL=origin[7:],ORIGIN=origin):
                subprocess.run(["node",str(Path(__file__).with_name("test_pc_bridge_browser.cjs"))],
                    input=origin+"/_local/open#"+bb.sessions.ticket(),text=True,check=True,timeout=40)
            self.assertIn("/calibration-model/model.bin",[r[0] for r in s.records]);self.assertFalse([r for r in s.records if r[1]=="POST"])


if __name__=="__main__":unittest.main()
