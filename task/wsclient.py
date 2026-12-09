"""Minimal WebSocket client (RFC 6455, text frames) for the virtual phone and the tests: no extra packages."""
import base64, json, os, socket, struct, threading, time


class WsClient:
    def __init__(self, host="127.0.0.1", port=8080, path="/ws", timeout=5.0):
        self.s = socket.create_connection((host, port), timeout=timeout)
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall((f"GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                        f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
        buf = b""
        while b"\r\n\r\n" not in buf:
            chunk = self.s.recv(4096)
            if not chunk:
                raise ConnectionError("handshake closed")
            buf += chunk
        head, self.buf = buf.split(b"\r\n\r\n", 1)
        if b" 101 " not in head.split(b"\r\n")[0]:
            raise ConnectionError(head.decode(errors="replace"))
        self.s.settimeout(None)
        self.lock = threading.Lock()
        self.telemetry = None; self.messages = []; self.alive = True
        self.on_message = None
        threading.Thread(target=self._reader, daemon=True).start()

    def send(self, obj):
        data = json.dumps(obj, separators=(",", ":")).encode()
        mask = os.urandom(4)
        n = len(data)
        hdr = bytes([0x81]) + (bytes([0x80 | n]) if n < 126 else (bytes([0x80 | 126]) + struct.pack(">H", n) if n < 65536
                                                                   else bytes([0x80 | 127]) + struct.pack(">Q", n)))
        payload = bytes(b ^ mask[i & 3] for i, b in enumerate(data))
        with self.lock:
            self.s.sendall(hdr + mask + payload)

    def _recv_exact(self, n):
        while len(self.buf) < n:
            chunk = self.s.recv(65536)
            if not chunk:
                raise ConnectionError("closed")
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def _reader(self):
        try:
            while True:
                b0, b1 = self._recv_exact(2)
                n = b1 & 0x7F
                if n == 126:
                    n = struct.unpack(">H", self._recv_exact(2))[0]
                elif n == 127:
                    n = struct.unpack(">Q", self._recv_exact(8))[0]
                data = self._recv_exact(n)
                if b0 & 0x0F == 0x8:
                    break
                if b0 & 0x0F == 0x1:
                    msg = json.loads(data)
                    if msg.get("t") == "tel":
                        self.telemetry = msg
                    else:
                        self.messages.append(msg)
                    if self.on_message:
                        self.on_message(msg)
        except (ConnectionError, OSError, ValueError):
            pass
        self.alive = False

    def wait(self, pred, timeout=10.0, period=0.02):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.telemetry and pred(self.telemetry):
                return self.telemetry
            time.sleep(period)
        return None

    def close(self):
        try:
            self.s.close()
        except OSError:
            pass
