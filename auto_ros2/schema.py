"""Generate deterministic, per-interface contracts from installed ROSIDL packages."""
import argparse
import hashlib
import json
import os
import platform
import re
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from rosidl_adapter import parser
from rosidl_parser import definition as idl_types
from rosidl_parser.parser import parse_idl_string

TARGET = "x86_64-unknown-linux-gnu"
RULES = "humble/typed-v1"
BUDGET = 64 << 20
SEGMENTS = {"msg": ("",), "srv": ("Request", "Response"),
            "action": ("Goal", "Result", "Feedback")}
PARSERS = {"msg": parser.parse_message_string, "srv": parser.parse_service_string,
           "action": parser.parse_action_string}
SCALAR = {"bool": "bool", "byte": "u8", "char": "u8", "string": "Str",
          "float32": "f32", "float64": "f64",
          **{s + str(n): s[0] + str(n) for s in ("int", "uint") for n in (8, 16, 32, 64)}}
# ACE currently lacks 16-bit scalar types. Keep both bytes and signedness.
AUTO = {**SCALAR, "int16": "RosI16", "uint16": "RosU16"}
PAYLOAD = {"sensor_msgs/msg/Image": "Image", "sensor_msgs/msg/PointCloud2": "Cloud"}


def digest(data):
    return hashlib.sha256(data).hexdigest()


def canonical(obj):
    return json.dumps(obj, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()


def read(path, limit=1 << 20):
    try:
        with path.open("rb") as stream:
            data = stream.read(limit + 1)
    except OSError as exc:
        raise ValueError(f"missing-dependency: {path}") from exc
    if len(data) > limit:
        raise ValueError(f"resource-limit: {path}")
    return data


def field(f):
    t = f.type
    if t.pkg_name:
        name = f"{t.pkg_name}/msg/{t.type}"
    elif t.type in SCALAR:
        name = t.type
    else:
        raise ValueError(f"unsupported-type: {t}")
    shape = "value"
    if t.is_array:
        shape = "sequence" if t.array_size is None or t.is_upper_bound else "fixed"
    if (t.array_size or 0) > BUDGET or (t.string_upper_bound or 0) > BUDGET:
        raise ValueError("resource-limit")
    return dict(name=f.name, type=name, shape=shape, size=t.array_size,
                bound=t.string_upper_bound, default=f.default_value)


def verify_fields(key, suffix, definition, fields, constants):
    kind = key.split("/")[1]
    part = suffix.lower() + ("_message" if kind == "srv" else "")
    message = getattr(definition, part) if part else definition
    structure = message.structure
    qualified = "/".join(structure.namespaced_type.namespaced_name())
    if qualified != key + ("_" + suffix if suffix else ""):
        raise ValueError("idl-name-mismatch")
    actual = []
    for member in structure.members:
        t = member.type
        shape, size = "value", None
        if isinstance(t, idl_types.Array):
            shape, size, t = "fixed", t.size, t.value_type
        elif isinstance(t, idl_types.AbstractSequence):
            shape, size, t = "sequence", getattr(t, "maximum_size", None), t.value_type
        if isinstance(t, idl_types.NamespacedType):
            name = "/".join(t.namespaced_name())
        elif isinstance(t, idl_types.AbstractString):
            name = "string"
        elif isinstance(t, idl_types.BasicType):
            name = {"float": "float32", "double": "float64", "boolean": "bool",
                    "octet": "byte"}.get(t.typename, t.typename)
        else:
            raise ValueError("unsupported-idl")
        actual.append((member.name, name, shape, size, getattr(t, "maximum_size", None)))
    expected = [(f["name"], f["type"], f["shape"], f["size"], f["bound"]) for f in fields]
    if not expected:
        expected = [("structure_needs_at_least_one_member", "uint8", "value", None, None)]
    if actual != expected:
        raise ValueError(f"idl-field-mismatch: {key} {actual} != {expected}")

    for member, f in zip(structure.members, fields):
        default = f["default"]
        if isinstance(default, list):
            # rosidl_adapter emits arrays as the repr of a tuple.
            default = repr(tuple(default))
        actual = (member.get_annotation_value("default")["value"]
                  if member.has_annotation("default") else None)
        if canonical(actual) != canonical(default):
            raise ValueError(f"idl-default-mismatch: {key}.{member.name}")
    values = []
    for c in message.constants:
        if isinstance(c.type, idl_types.AbstractString):
            name = "string"
        else:
            name = {"float": "float32", "double": "float64", "boolean": "bool",
                    "octet": "byte"}.get(c.type.typename, c.type.typename)
        values.append((c.name, name, c.value))
    if canonical(values) != canonical([(c.name, str(c.type), c.value) for c in constants]):
        raise ValueError(f"idl-constant-mismatch: {key}")


def auto_name(key):
    return "Ros_" + key.replace("/", "_")


def literal(typ, value):
    ty = AUTO[typ]
    if ty in ("RosI16", "RosU16"):
        high = "i8" if ty == "RosI16" else "u8"
        return f"{ty}({value & 255}u8, {value >> 8}{high})"
    text = json.dumps(value, ensure_ascii=False, allow_nan=False)
    return text if ty in ("bool", "Str") else text + ty


def default_value(f):
    typ = f["type"]
    if typ not in SCALAR:
        return f"{auto_name(typ)}_default()"
    value = f["default"]
    if value is None:
        value = {"bool": False, "string": "", "float32": 0.0, "float64": 0.0}.get(typ, 0)
    return literal(typ, value)


def defaults(key, suffix, spec):
    name = auto_name(key) + ("_" + suffix if suffix else "")
    args, lines = [], [f"fn {name}_default() {name} {{"]
    for i, f in enumerate(spec["fields"]):
        if f["representation"] == "view":
            ty = "Ros" + PAYLOAD.get(key, "Numeric") + "View"
            args.append(f"{ty}(0u64, 0u64, 0u64, 0u64)")
            continue
        if f["shape"] == "value":
            args.append(default_value(f))
            continue
        ty = AUTO.get(f["type"], auto_name(f["type"]))
        lines.append(f"    var a{i} = List<{ty}>.new()")
        if f["default"] is not None:
            for value in f["default"]:
                lines.append(f"    a{i}.push({literal(f['type'], value)})")
        elif f["shape"] == "fixed":
            if f["size"] > 65536:
                raise ValueError(f"{key}.{f['name']}: fixed size exceeds 65536")
            lines.extend([f"    var i{i} = 0", f"    for (i{i} < {f['size']}) {{",
                          f"        a{i}.push({default_value(f)})", f"        i{i} = i{i} + 1", "    }"])
        args.append(f"a{i}")
    lines.extend([f"    return {name}({', '.join(args) or '0u8'})", "}", ""])
    return "\n".join(lines)


def declarations(key, parts):
    lines = []
    for suffix, spec in parts.items():
        name = auto_name(key) + ("_" + suffix if suffix else "")
        for c in spec["constants"]:
            ty = AUTO[c["type"]]
            value = literal(c["type"], c["value"])
            # The ACE aggregate profile exposes constants via typed accessors.
            lines.append(f"fn {name}_{c['name']}() {ty} {{ return {value} }}")
        lines.append("type " + name + " {")
        for f in spec["fields"]:
            ty = AUTO.get(f["type"], auto_name(f["type"]))
            if f["representation"] == "view":
                ty = "Ros" + PAYLOAD.get(key, "Numeric") + "View"
            elif f["shape"] != "value":
                ty = f"List<{ty}>"
            lines.append(f"    {f['name']} {ty}")
        # Empty ROS messages have a hidden uint8 in their native IDL.
        if not spec["fields"]:
            lines.append("    ros_empty u8")
        lines.append("}")
    return "\n".join(lines) + "\n"


def resolve(roots):
    if (platform.system(), platform.machine(), os.getenv("ROS_DISTRO")) != (
            "Linux", "x86_64", "humble"):
        raise ValueError("unsupported-target")
    records, visiting, packages = {}, set(), {}
    generator = digest(Path(__file__).read_bytes() + Path(parser.__file__).read_bytes())

    def visit(key):
        if key in records:
            return records[key]["identity"]
        if key in visiting or len(visiting) >= 32 or len(records) >= 512:
            raise ValueError("dependency-cycle-or-limit")
        if not re.fullmatch(r"[a-z][a-z0-9_]*/(msg|srv|action)/[A-Z][A-Za-z0-9]*", key):
            raise ValueError(f"invalid-interface: {key}")
        visiting.add(key)
        pkg, kind, name = key.split("/")
        if pkg not in packages:
            try:
                prefix = Path(get_package_prefix(pkg))
            except LookupError as exc:
                raise ValueError(f"missing-package: {pkg}") from exc
            lib = prefix / "lib" / f"lib{pkg}__rosidl_typesupport_c.so"
            packages[pkg] = (prefix, digest(read(lib, BUDGET)),
                             digest(read(prefix / "share" / pkg / "package.xml")))
        prefix, support, package = packages[pkg]
        base = prefix / "share" / key
        raw = read(base.with_suffix("." + kind))
        idl = read(base.with_suffix(".idl"))
        definition = parse_idl_string(idl.decode("utf-8")).elements[-1]
        parsed = PARSERS[kind](pkg, name, raw.decode("utf-8"))
        parts, deps = {}, {}
        for suffix in SEGMENTS[kind]:
            msg = getattr(parsed, suffix.lower()) if suffix else parsed
            fields = [field(f) for f in msg.fields]
            verify_fields(key, suffix, definition, fields, msg.constants)
            for f in fields:
                typ = f["type"]
                if "/" in typ:
                    deps[typ] = visit(typ)
                # Stable per declaration, never inferred from the received size.
                payload = key in PAYLOAD and f["name"] == "data"
                large = (typ in SCALAR and typ not in ("string", "bool")
                         and (f["size"] or 0) >= 65536)
                f["representation"] = "view" if payload or large else "value"
            parts[suffix] = dict(fields=fields, constants=[
                dict(name=c.name, type=str(c.type), value=c.value) for c in msg.constants])
        record = dict(key=key, package=package, source=digest(raw), idl=digest(idl),
                      dependencies=deps, generator=generator, rules=RULES, target=TARGET,
                      type_support=support, abi="rosidl_typesupport_c", parts=parts,
                      auto=declarations(key, parts), rust="ros_env::" + key.replace("/", "::"))
        record["identity"] = digest(canonical(record))
        records[key] = record
        visiting.remove(key)
        return record["identity"]

    for key in sorted(set(roots)):
        visit(key)
    if not records:
        raise ValueError("empty-interface-set")
    return dict(sorted(records.items()))


def auto_source(records):
    layouts = ["type RosI16 { lo u8; hi i8 }", "type RosU16 { lo u8; hi u8 }",
               "fn ros_i16(v RosI16) int { return v.hi.as(int) * 256 + v.lo.as(int) }",
               "fn ros_u16(v RosU16) int { return v.hi.as(int) * 256 + v.lo.as(int) }"]
    for view in ("Image", "Cloud", "Numeric"):
        layouts.append(f"type Ros{view}View {{ owner u64; generation u64; offset u64; length u64 }}")
    return "\n".join(layouts) + "\n" + "".join(r["auto"] for r in records.values())


def rust_source(records):
    aliases = "".join(f"pub use {r['rust']} as {auto_name(key)};\n"
                   f"pub const {auto_name(key).upper()}_ID: &str = \"{r['identity']}\";\n"
                   for key, r in records.items())
    for key, kind in PAYLOAD.items():
        if key not in records:
            continue
        name = key.split("/")[-1]
        aliases += f"""
pub fn view_{kind.lower()}(owner: auto_ros2::layout::Owner,
    msg: &ros_env::sensor_msgs::msg::rmw::{name})
    -> Result<auto_ros2::layout::View<'_>, auto_ros2::layout::Error> {{
    auto_ros2::native::{kind.lower()}(owner, msg)
}}
"""
    for key, record in records.items():
        for suffix, spec in record["parts"].items():
            record_type = record["rust"].rsplit("::", 1)
            native = "::rmw::".join(record_type) + ("_" + suffix if suffix else "")
            for f in spec["fields"]:
                if f["representation"] != "view" or key in PAYLOAD:
                    continue
                element = SCALAR[f["type"]]
                function = "_".join(filter(None, [auto_name(key), suffix, f["name"]])).lower()
                aliases += f"""
pub fn {function}(owner: auto_ros2::layout::Owner, msg: &{native})
    -> Result<auto_ros2::layout::NumericView<'_, {element}>, auto_ros2::layout::Error> {{
    auto_ros2::layout::NumericView::checked(owner, &msg.{f['name']}, {f['size']})
}}
"""
    return aliases


def generate(roots, out):
    records = resolve(roots)
    contents = {"interfaces.at": auto_source(records).encode(),
                "bindings.rs": rust_source(records).encode(), "schema.json": canonical(records)}
    out.mkdir(exist_ok=True, parents=True)
    # Publish an immutable directory keyed by the complete output, last step only.
    dest = out / digest(contents["schema.json"])
    if dest.exists():
        if any(read(dest / k, BUDGET) != v for k, v in contents.items()):
            raise ValueError("stale-artifact")
        return dest
    with tempfile.TemporaryDirectory(dir=out) as work:
        staging = Path(work) / "unit"
        staging.mkdir()
        for k, v in contents.items():
            (staging / k).write_bytes(v)
        staging.rename(dest)
    return dest


def admit(directory, key, expected):
    return admit_set(directory, {key: expected})


def admit_set(directory, identities):
    """Verify all requested roots and their common closure in one snapshot."""
    current = resolve(identities)
    cached = json.loads(read(directory / "schema.json", BUDGET))
    for key, expected in identities.items():
        if current[key]["identity"] != expected:
            raise ValueError(f"stale-identity: {key}")
    for key, record in current.items():
        if cached.get(key) != record:
            raise ValueError(f"stale-identity: {key}")
    # The on-disk bundle is a compilation unit. Consumers using one
    # interface need only that current closure, even in a larger cache.
    if (digest(canonical(cached)) != directory.name
            or read(directory / "interfaces.at", BUDGET) != auto_source(cached).encode()
            or read(directory / "bindings.rs", BUDGET) != rust_source(cached).encode()):
        raise ValueError("stale-artifact")
    return current


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("-o", "--output", type=Path, required=True)
    cli.add_argument("types", nargs="+")
    args = cli.parse_args()
    print(generate(args.types, args.output))


if __name__ == "__main__":
    main()
