"""Explicit CDR1 interchange. The typed data path does not pass through here."""
from dataclasses import dataclass
from struct import Struct, error

from .schema import BUDGET, admit_set

FORMATS = dict(bool="B", byte="B", char="B", int8="b", uint8="B", int16="h",
               uint16="H", int32="i", uint32="I", int64="q", uint64="Q",
               float32="f", float64="d")
MAX_ITEMS = 65536


@dataclass(frozen=True)
class Serialized:
    key: str
    identity: str
    part: str
    encoding: str
    data: bytes


class Package:
    """Bindings share the same validated snapshot until the next load."""
    def __init__(self, directory, identities):
        self._records = admit_set(directory, identities)

    def bind(self, key, part=""):
        return Binding(self, key, part)


class Binding:
    def __init__(self, package, key, part=""):
        self.records = package._records
        if key not in self.records:
            raise ValueError("unknown-type")
        if part not in self.records[key]["parts"]:
            raise ValueError("wrong-part")
        self.key, self.part, self.identity = key, part, self.records[key]["identity"]

    def encode(self, fields):
        writer = _Stream(self.records)
        writer.record(self.key, self.part, fields)
        return Serialized(self.key, self.identity, self.part, "cdr-le", bytes(writer.data))

    def decode(self, packet):
        if not isinstance(packet, Serialized) or not isinstance(packet.data, bytes):
            raise ValueError("wrong-representation")
        if (packet.key, packet.identity, packet.part) != (self.key, self.identity, self.part):
            raise ValueError("wrong-type")
        if packet.encoding != "cdr-le" or packet.data[:4] != b"\x00\x01\x00\x00":
            raise ValueError("wrong-encoding")
        stream = _Stream(self.records, packet.data)
        value = stream.record(self.key, self.part, None)
        # Fast DDS rounds the final buffer to a 4-byte boundary. Padding
        # bytes are unspecified and are not part of any field.
        if len(packet.data) not in (stream.pos, (stream.pos + 3) & ~3):
            raise ValueError("trailing-data")
        return value


class _Stream:
    def __init__(self, records, data=None):
        self.records = records
        self.reading = data is not None
        self.data = data if self.reading else bytearray(b"\x00\x01\x00\x00")
        self.pos = 4
        self.remaining = MAX_ITEMS
        if len(self.data) > BUDGET:
            raise ValueError("resource-limit")

    def span(self, count, alignment=1):
        start = self.pos + (4 - self.pos) % alignment
        self.pos = start + count
        if self.pos > BUDGET:
            raise ValueError("resource-limit")
        if self.reading:
            if self.pos > len(self.data):
                raise ValueError("truncated")
        else:
            self.data.extend(bytes(self.pos - len(self.data)))
        return start

    def number(self, typ, value):
        fmt = Struct("<" + FORMATS[typ])
        start = self.span(fmt.size, fmt.size)
        if self.reading:
            result = fmt.unpack_from(self.data, start)[0]
            if typ == "bool":
                if result > 1:
                    raise ValueError("invalid-bool")
                return bool(result)
            return result
        if (typ == "bool") != isinstance(value, bool):
            raise ValueError("wrong-scalar")
        try:
            fmt.pack_into(self.data, start, value)
        except (TypeError, error, OverflowError) as exc:
            raise ValueError("scalar-range") from exc

    def text(self, value, bound):
        if self.reading:
            n = self.number("uint32", None)
            if n == 0 or n > (bound or MAX_ITEMS) + 1:
                raise ValueError("string-bound")
            start = self.span(n)
            if self.data[self.pos - 1] != 0:
                raise ValueError("unterminated")
            value = self.data[start:self.pos - 1].decode()
        if not isinstance(value, str) or "\x00" in value or len(value) > (bound or MAX_ITEMS):
            raise ValueError("invalid-string")
        if not self.reading:
            encoded = value.encode()
            if len(encoded) > (bound or MAX_ITEMS):
                raise ValueError("string-bound")
            self.number("uint32", len(encoded) + 1)
            start = self.span(len(encoded) + 1)
            self.data[start:-1] = encoded
        return value

    def element(self, f, value):
        typ = f["type"]
        if "/" in typ:
            return self.record(typ, "", value)
        if typ == "string":
            return self.text(value, f["bound"])
        return self.number(typ, value)

    def field(self, f, value):
        if f["shape"] == "value":
            return self.element(f, value)
        n = f["size"]
        if not self.reading and f["representation"] == "view":
            if isinstance(value, memoryview):
                if not (value.readonly and value.c_contiguous and value.format == "B" and value.ndim == 1):
                    raise ValueError("expected-readonly-byte-view")
            elif not isinstance(value, bytes):
                raise ValueError("expected-bytes")
            width = Struct("<" + FORMATS[f["type"]]).size
            if len(value) % width:
                raise ValueError("array-length")
            length = len(value) // width
        elif not self.reading and isinstance(value, (bytes, list, tuple)):
            length = len(value)
        elif not self.reading:
            raise ValueError("expected-array")
        if f["shape"] == "sequence":
            if self.reading:
                n = self.number("uint32", None)
            else:
                n = length
                self.number("uint32", n)
            if f["size"] is not None and n > f["size"]:
                raise ValueError("sequence-bound")
        if not self.reading and length != n:
            raise ValueError("array-length")
        if f["representation"] == "view":
            width = Struct("<" + FORMATS[f["type"]]).size
            start = self.span(n * width, width)
            if self.reading:
                return memoryview(self.data)[start:self.pos]
            if len(value) != n * width:
                raise ValueError("expected-bytes")
            self.data[start:self.pos] = value
            return
        if n > self.remaining:
            raise ValueError("resource-limit")
        self.remaining -= n
        if self.reading:
            return [self.element(f, None) for _ in range(n)]
        for item in value:
            self.element(f, item)

    def record(self, key, part, fields):
        spec = self.records[key]["parts"][part]["fields"]
        if not self.reading:
            if not isinstance(fields, dict) or set(fields) - {f["name"] for f in spec}:
                raise ValueError("unknown-field")
        if not spec:
            self.number("uint8", 0)
        result = {}
        for f in spec:
            value = None if self.reading else fields.get(f["name"], f["default"])
            if not self.reading and value is None:
                raise ValueError("missing-field: " + f["name"])
            result[f["name"]] = self.field(f, value)
        return result
