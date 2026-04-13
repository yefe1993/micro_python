"""
MicroPython 子集 CBOR（RFC 8949）编解码，供 MQTT 业务遥测载荷使用。

支持：None / bool / int / float / str / bytes / bytearray / tuple / list / dict（键为 str）。
"""

try:
    import ustruct as struct
except ImportError:
    import struct


def _write_uint_major(major, n, buf):
    mt = major << 5
    if n < 24:
        buf.append(mt | n)
    elif n < 256:
        buf.append(mt | 24)
        buf.append(n & 0xFF)
    elif n < 65536:
        buf.append(mt | 25)
        buf.append((n >> 8) & 0xFF)
        buf.append(n & 0xFF)
    elif n < 4294967296:
        buf.append(mt | 26)
        buf.append((n >> 24) & 0xFF)
        buf.append((n >> 16) & 0xFF)
        buf.append((n >> 8) & 0xFF)
        buf.append(n & 0xFF)
    else:
        buf.append(mt | 27)
        nn = int(n)
        for i in range(7, -1, -1):
            buf.append((nn >> (i * 8)) & 0xFF)


def _encode_positive(n, buf):
    n = int(n)
    if n < 0:
        raise ValueError("expected non-negative")
    _write_uint_major(0, n, buf)


def _encode_negative(n, buf):
    n = int(n)
    u = (-1) - n
    if u < 0:
        raise ValueError("bad negative int")
    _write_uint_major(1, u, buf)


def _encode_length(major, length, buf):
    _write_uint_major(major, int(length), buf)


def dumps(obj):
    buf = []
    _encode(obj, buf)
    return bytes(buf)


def _encode(obj, buf):
    if obj is None:
        buf.append(0xF6)
        return
    if obj is True:
        buf.append(0xF5)
        return
    if obj is False:
        buf.append(0xF4)
        return
    if isinstance(obj, float):
        buf.append(0xFB)
        buf.extend(struct.pack(">d", float(obj)))
        return
    if isinstance(obj, int):
        if obj >= 0:
            _encode_positive(obj, buf)
        else:
            _encode_negative(obj, buf)
        return
    if isinstance(obj, (bytes, bytearray)):
        b = bytes(obj)
        _encode_length(2, len(b), buf)
        buf.extend(b)
        return
    if isinstance(obj, str):
        b = obj.encode("utf-8")
        _encode_length(3, len(b), buf)
        buf.extend(b)
        return
    if isinstance(obj, (list, tuple)):
        _encode_length(4, len(obj), buf)
        for x in obj:
            _encode(x, buf)
        return
    if isinstance(obj, dict):
        _encode_length(5, len(obj), buf)
        for k, v in obj.items():
            if not isinstance(k, str):
                k = str(k)
            _encode(k, buf)
            _encode(v, buf)
        return
    raise TypeError("cbor_min.dumps unsupported type: " + str(type(obj)))


class _Decoder:
    def __init__(self, data):
        self.d = data
        self.i = 0
        self.n = len(data)

    def _need(self, k):
        if self.i + k > self.n:
            raise ValueError("cbor truncated")

    def _read_u8(self):
        self._need(1)
        x = self.d[self.i]
        self.i += 1
        return x

    def _read_ai_value(self, ai):
        if ai < 24:
            return ai
        if ai == 24:
            self._need(1)
            v = self.d[self.i]
            self.i += 1
            return v
        if ai == 25:
            self._need(2)
            v = (self.d[self.i] << 8) | self.d[self.i + 1]
            self.i += 2
            return v
        if ai == 26:
            self._need(4)
            v = (
                (self.d[self.i] << 24)
                | (self.d[self.i + 1] << 16)
                | (self.d[self.i + 2] << 8)
                | self.d[self.i + 3]
            )
            self.i += 4
            return v
        if ai == 27:
            self._need(8)
            v = 0
            for j in range(8):
                v = (v << 8) | self.d[self.i + j]
            self.i += 8
            return v
        raise ValueError("cbor bad additional info")

    def decode(self):
        self._need(1)
        ib = self.d[self.i]
        self.i += 1
        mt = ib >> 5
        ai = ib & 0x1F

        if mt == 6:
            self._read_ai_value(ai)
            return self.decode()

        if mt == 7:
            if ai == 20:
                return False
            if ai == 21:
                return True
            if ai == 22:
                return None
            if ai == 23:
                return None
            if ai == 25:
                self._need(2)
                raise ValueError("cbor half float not supported")
            if ai == 26:
                self._need(4)
                v = struct.unpack(">f", self.d[self.i : self.i + 4])[0]
                self.i += 4
                return v
            if ai == 27:
                self._need(8)
                v = struct.unpack(">d", self.d[self.i : self.i + 8])[0]
                self.i += 8
                return v
            raise ValueError("cbor unknown simple")

        if mt == 0:
            return self._read_ai_value(ai)
        if mt == 1:
            u = self._read_ai_value(ai)
            return (-1) - int(u)

        ln = self._read_ai_value(ai)
        if mt == 2:
            self._need(ln)
            out = bytes(self.d[self.i : self.i + ln])
            self.i += ln
            return out
        if mt == 3:
            self._need(ln)
            s = bytes(self.d[self.i : self.i + ln]).decode("utf-8")
            self.i += ln
            return s
        if mt == 4:
            arr = []
            for _ in range(ln):
                arr.append(self.decode())
            return arr
        if mt == 5:
            d = {}
            for _ in range(ln):
                k = self.decode()
                v = self.decode()
                if not isinstance(k, str):
                    k = str(k)
                d[k] = v
            return d

        raise ValueError("cbor unknown type")


def loads(data):
    if not isinstance(data, (bytes, bytearray)):
        raise TypeError("cbor_min.loads expects bytes")
    dec = _Decoder(bytes(data))
    v = dec.decode()
    if dec.i != dec.n:
        raise ValueError("cbor trailing data")
    return v
