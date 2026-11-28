"""Minimal Jupyter kernel client (stdlib only). Usage: jx.py 'shell cmd' [timeout_s]
Runs the shell command on the Pi via a persistent kernel and prints output."""
import base64, json, os, socket, struct, sys, time, uuid, urllib.request

HOST, PORT = '192.168.4.1', 8888
STATE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'kernel_id')


import http.cookiejar
JAR = http.cookiejar.CookieJar()
OPENER = urllib.request.build_opener(urllib.request.HTTPCookieProcessor(JAR))


def xsrf():
    if not any(c.name == '_xsrf' for c in JAR):
        OPENER.open(f'http://{HOST}:{PORT}/tree', timeout=10).read()
    return next((c.value for c in JAR if c.name == '_xsrf'), '')


def cookie_header():
    xsrf()
    return '; '.join(f'{c.name}={c.value}' for c in JAR)


def api(method, path, body=None):
    req = urllib.request.Request(f'http://{HOST}:{PORT}{path}', method=method,
                                 data=json.dumps(body).encode() if body is not None else None,
                                 headers={'Content-Type': 'application/json', 'X-XSRFToken': xsrf()})
    with OPENER.open(req, timeout=60) as r:
        return json.loads(r.read() or b'null')


def kernel_id():
    if os.path.exists(STATE):
        kid = open(STATE).read().strip()
        if any(k['id'] == kid for k in api('GET', '/api/kernels')):
            return kid
    kid = api('POST', '/api/kernels', {'name': 'python3'})['id']
    open(STATE, 'w').write(kid)
    return kid


class WS:
    def __init__(self, path):
        self.s = socket.create_connection((HOST, PORT), timeout=5)
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall((f'GET {path} HTTP/1.1\r\nHost: {HOST}:{PORT}\r\nUpgrade: websocket\r\n'
                        f'Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\nCookie: {cookie_header()}\r\nOrigin: http://{HOST}:{PORT}\r\n\r\n').encode())
        buf = b''
        while b'\r\n\r\n' not in buf:
            buf += self.s.recv(4096)
        if b' 101 ' not in buf.split(b'\r\n')[0]:
            raise RuntimeError(buf[:200])
        self.buf = buf.split(b'\r\n\r\n', 1)[1]

    def send(self, text):
        data = text.encode(); mask = os.urandom(4); n = len(data)
        hdr = b'\x81' + (bytes([0x80 | n]) if n < 126 else (b'\xfe' + struct.pack('>H', n) if n < 65536 else b'\xff' + struct.pack('>Q', n)))
        self.s.sendall(hdr + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))

    def _read(self, n):
        while len(self.buf) < n:
            c = self.s.recv(65536)
            if not c:
                raise EOFError
            self.buf += c
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def recv(self):
        msg = b''
        while True:
            b0, b1 = self._read(2)
            n = b1 & 0x7f
            if n == 126: n = struct.unpack('>H', self._read(2))[0]
            elif n == 127: n = struct.unpack('>Q', self._read(8))[0]
            payload = self._read(n)
            op = b0 & 0x0f
            if op == 9:  # ping
                continue
            if op == 8:
                raise EOFError
            msg += payload
            if b0 & 0x80:
                return msg.decode('utf-8', 'replace')


def run(code, timeout):
    kid = kernel_id()
    ws = WS(f'/api/kernels/{kid}/channels')
    ws.s.settimeout(timeout)
    mid = uuid.uuid4().hex
    ws.send(json.dumps({'header': {'msg_id': mid, 'username': 'c', 'session': uuid.uuid4().hex,
                                   'msg_type': 'execute_request', 'version': '5.3'},
                        'parent_header': {}, 'metadata': {}, 'channel': 'shell',
                        'content': {'code': code, 'silent': False, 'store_history': False,
                                    'user_expressions': {}, 'allow_stdin': False}}))
    while True:
        try:
            m = json.loads(ws.recv())
        except socket.timeout:
            print('[jx timeout]'); api('POST', f'/api/kernels/{kid}/interrupt'); return
        if m.get('parent_header', {}).get('msg_id') != mid:
            continue
        t, c = m['msg_type'], m['content']
        if t == 'stream':
            sys.stdout.write(c['text']); sys.stdout.flush()
        elif t in ('execute_result', 'display_data'):
            print(c['data'].get('text/plain', ''))
        elif t == 'error':
            print('\n'.join(c['traceback']))
        elif t == 'status' and c['execution_state'] == 'idle':
            return


if __name__ == '__main__':
    arg = sys.argv[1]
    to = float(sys.argv[2]) if len(sys.argv) > 2 else 60
    if arg.startswith('py:'):
        code = arg[3:]
    else:
        code = ('import subprocess,sys\n'
                f'p=subprocess.run(["bash","-lc",{arg!r}],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout={to - 2})\n'
                'sys.stdout.write(p.stdout.decode("utf-8","replace")); print("[rc=%d]"%p.returncode)')
    run(code, to)
