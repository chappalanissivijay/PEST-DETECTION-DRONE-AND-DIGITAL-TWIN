"""USB link to the ESP32-S3 running the TSAGRI twin firmware.

Wire format (both directions), little-endian:

    0xA5 0x5A | type:u8 | len:u32 | payload[len] | fletcher16(payload):u16

ESP32 -> PC
  0x01 FRAME   seq:u32 w:u16 h:u16 rgb888[w*h*3]   (the 96x96 image the model saw)
  0x02 RESULT  UTF-8 JSON {"seq","src","dsp","cls","dets":[{"l","v","x","y","w","h"}]}
  0x03 HELLO   UTF-8 JSON {"fw","w","h","labels":[...],"od":true,"mode":"live"}
PC -> ESP32
  0x10 HIL_FRAME seq:u32 w:u16 h:u16 rgb888[w*h*3]  (ESP32 runs the model on it)
  0x11 SET_MODE  u8 (0 = live camera, 1 = HIL)
  0x12 PING      (ESP32 answers with HELLO)

Anything outside a valid packet (Serial.print text from the firmware or the Edge
Impulse SDK) is collected line by line and exposed as log text.
"""
import json
import struct
import threading
import time

SYNC = b"\xA5\x5A"
T_FRAME, T_RESULT, T_HELLO = 0x01, 0x02, 0x03
T_HIL_FRAME, T_SET_MODE, T_PING = 0x10, 0x11, 0x12
MAX_PAYLOAD = 512 * 1024


def fletcher16(data: bytes) -> int:
    s1 = s2 = 0
    # process in chunks to keep the modulo cheap
    for i in range(0, len(data), 4096):
        for b in data[i:i + 4096]:
            s1 += b
            s2 += s1
        s1 %= 255
        s2 %= 255
    return (s2 << 8) | s1


try:  # fast path when numpy is available (Webots setups usually have it)
    import numpy as _np

    def fletcher16(data: bytes) -> int:  # noqa: F811
        a = _np.frombuffer(data, dtype=_np.uint8).astype(_np.int64)
        n = a.size
        s1 = int(a.sum()) % 255
        # s2 = sum_{i} (n - i) * a[i]
        s2 = int(((n - _np.arange(n, dtype=_np.int64)) * a).sum()) % 255
        return (s2 << 8) | s1
except ImportError:
    pass


def build_packet(ptype: int, payload: bytes) -> bytes:
    return SYNC + struct.pack("<BI", ptype, len(payload)) + payload + struct.pack("<H", fletcher16(payload))


class PacketParser:
    """Incremental parser; feed() bytes, get back a list of (type, payload)."""

    def __init__(self):
        self.buf = bytearray()
        self.text = bytearray()
        self.bad = 0

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                # keep a trailing 0xA5 in case the next byte is 0x5A
                keep = 1 if self.buf.endswith(b"\xA5") else 0
                self.text += self.buf[:len(self.buf) - keep]
                del self.buf[:len(self.buf) - keep]
                break
            if i > 0:
                self.text += self.buf[:i]
                del self.buf[:i]
            if len(self.buf) < 7:
                break
            ptype, plen = struct.unpack_from("<BI", self.buf, 2)
            if plen > MAX_PAYLOAD:
                del self.buf[:2]
                self.bad += 1
                continue
            total = 7 + plen + 2
            if len(self.buf) < total:
                break
            payload = bytes(self.buf[7:7 + plen])
            (ck,) = struct.unpack_from("<H", self.buf, 7 + plen)
            if ck != fletcher16(payload):
                del self.buf[:2]  # resync on the next magic
                self.bad += 1
                continue
            del self.buf[:total]
            out.append((ptype, payload))
        return out

    def pop_lines(self):
        lines = []
        while b"\n" in self.text:
            line, _, rest = self.text.partition(b"\n")
            self.text = bytearray(rest)
            printable = sum(32 <= b < 127 or b == 9 for b in line)
            if line and printable >= 0.9 * len(line):   # drop binary junk from mid-packet starts
                lines.append(line.decode("utf-8", "replace").rstrip("\r"))
        if len(self.text) > 4096:  # binary junk without newlines
            self.text.clear()
        return lines


class Esp32Link:
    """Background reader thread + helpers. Thread-safe getters for the latest data."""

    def __init__(self, port: str, baud: int = 2000000, log_device_text: bool = False):
        import serial  # pyserial
        self.ser = serial.Serial(port, baud, timeout=0.02, write_timeout=2)
        try:  # opening the port toggles DTR/RTS on some boards -> reset; give it time
            self.ser.dtr = True
            self.ser.rts = False
        except Exception:
            pass
        self.parser = PacketParser()
        self.lock = threading.Lock()
        self.hello = None
        self.frames = {}          # seq -> (w, h, rgb bytes)
        self.results = []         # pending results (dicts), consumer pops them
        self.last_frame = None    # (seq, w, h, rgb)
        self.last_result = None
        self.rx_packets = 0
        self.log_device_text = log_device_text
        self.device_log = []
        self._stop = False
        self._t = threading.Thread(target=self._reader, daemon=True)
        self._t.start()

    # ---------------------------------------------------------------- reader
    def _reader(self):
        while not self._stop:
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except Exception as e:  # unplugged
                print(f"[esp32] serial error: {e}")
                self._stop = True
                break
            if not data:
                continue
            for ptype, payload in self.parser.feed(data):
                self._handle(ptype, payload)
            for line in self.parser.pop_lines():
                if line.strip():
                    self.device_log.append(line)
                    self.device_log = self.device_log[-50:]
                    if self.log_device_text:
                        print(f"[esp32] {line}")

    def _handle(self, ptype, payload):
        with self.lock:
            self.rx_packets += 1
            if ptype == T_FRAME and len(payload) >= 8:
                seq, w, h = struct.unpack_from("<IHH", payload, 0)
                rgb = payload[8:]
                if len(rgb) == w * h * 3:
                    self.frames[seq] = (w, h, rgb)
                    self.last_frame = (seq, w, h, rgb)
                    if len(self.frames) > 8:
                        for k in sorted(self.frames)[:-8]:
                            del self.frames[k]
            elif ptype == T_RESULT:
                try:
                    res = json.loads(payload.decode("utf-8"))
                except ValueError:
                    return
                res["_t"] = time.time()
                self.results.append(res)
                self.results = self.results[-32:]
                self.last_result = res
            elif ptype == T_HELLO:
                try:
                    self.hello = json.loads(payload.decode("utf-8"))
                except ValueError:
                    pass

    # ---------------------------------------------------------------- API
    def wait_hello(self, timeout=4.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.hello:
                return self.hello
            self.ping()
            time.sleep(0.4)
        return None

    def ping(self):
        self._send(T_PING, b"")

    def set_mode(self, hil: bool):
        self._send(T_SET_MODE, bytes([1 if hil else 0]))

    def send_hil_frame(self, seq: int, w: int, h: int, rgb: bytes):
        self._send(T_HIL_FRAME, struct.pack("<IHH", seq, w, h) + rgb)

    def pop_results(self):
        with self.lock:
            r, self.results = self.results, []
            return r

    def frame_for(self, seq):
        with self.lock:
            return self.frames.get(seq)

    def alive(self):
        return not self._stop

    def _send(self, ptype, payload):
        try:
            self.ser.write(build_packet(ptype, payload))
        except Exception as e:
            print(f"[esp32] write failed: {e}")

    def close(self):
        self._stop = True
        try:
            self.ser.close()
        except Exception:
            pass


def list_ports():
    try:
        from serial.tools import list_ports as lp
        return [(p.device, p.description, p.vid, p.pid) for p in lp.comports()]
    except Exception:
        return []


def autodetect_port():
    """Pick the most ESP32-looking serial port (Espressif native USB, CH340, CP210x)."""
    best = None
    for dev, desc, vid, pid in list_ports():
        score = 0
        d = (desc or "").lower()
        if vid == 0x303A:            # Espressif native USB-CDC / JTAG
            score = 3
        elif vid in (0x1A86, 0x10C4):  # CH340/CH343, CP210x bridges
            score = 2
        elif "usb" in d or "acm" in dev.lower() or "usbmodem" in dev.lower():
            score = 1
        if score and (best is None or score > best[0]):
            best = (score, dev)
    return best[1] if best else None
