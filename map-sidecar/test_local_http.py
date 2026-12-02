import unittest
from unittest.mock import patch
from http.server import BaseHTTPRequestHandler, HTTPServer
import threading, json, importlib
import local_http

class DirectLocalTest(unittest.TestCase):
    def test_dead_system_proxy_is_not_used(self):
        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                data=json.loads(self.rfile.read(int(self.headers['Content-Length'])))
                body=json.dumps({'path':self.path,'data':data}).encode()
                self.send_response(200); self.end_headers(); self.wfile.write(body)
            def log_message(self,*args): pass
        server=HTTPServer(('127.0.0.1',0),Handler)
        worker=threading.Thread(target=server.serve_forever,daemon=True);worker.start()
        original=local_http.urllib.request.Request
        def redirect(url,*args,**kwargs):
            return original(url.replace(':8765/',':'+str(server.server_port)+'/'),*args,**kwargs)
        try:
            with patch('urllib.request.getproxies',return_value={'http':'http://127.0.0.1:1'}), patch('urllib.request.proxy_bypass',return_value=False):
                importlib.reload(local_http)
                with patch('local_http.urllib.request.Request',side_effect=redirect):
                    result=local_http.post('telemetry',{'x':123})
                self.assertEqual(result,{'path':'/api/telemetry','data':{'x':123}})
        finally:
            server.shutdown();server.server_close();worker.join()
    def test_only_map_endpoints_allowed(self):
        with self.assertRaises(ValueError):local_http.post('https://example.com',{})

if __name__=='__main__':unittest.main()
