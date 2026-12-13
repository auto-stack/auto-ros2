"""Project-selected bindings. The data model is shared with auto_ros2.schema."""
import argparse
import difflib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

from . import schema as model, actions, services, topics, payloads

SDK = Path(__file__).resolve().parents[1]
ROLES = {"msg": ("publisher", "subscription"),
         "srv": ("client", "server"), "action": ("client", "server")}
# ACE source/lexer.rs: RESERVED_KEYWORDS and keyword_of, plus SDK names.
RESERVED = set("""
    alias as await catch const copy dep enum ext go has hold impl in is link mod move nil
    null outlet pac reply routes shared spawn spec super super2 super3 super4 tag take task
    to try union use view with yield fn let var if else while loop break continue return
    true false for int i32 bool type static mut Str main
""".split())
MANIFEST = "ros2.bindings.json"
LOCK = "ros2.bindings.lock"
ABI = "ros2-humble.v2"


class Pairs(list):
    """Preserve duplicate object keys and report their JSON paths."""


def fields(obj, path, allowed):
    if type(obj) is not Pairs:
        raise ValueError(f"{path}: expected object")
    result = {}
    for key, value in obj:
        if key not in allowed:
            raise ValueError(f"{path}.{key}: unknown field")
        if key in result:
            raise ValueError(f"{path}.{key}: duplicate key")
        result[key] = value
    return result


def generated_names(alias, roles, key):
    for role in roles:
        for suffix in ("", "_Endpoint", "_with_depth"):
            yield f"{alias}_{role}{suffix}"
        if "/action/" in key:
            for suffix in actions.names(role):
                yield f"{alias}_{suffix}"
            continue
        if role == "client":
            for suffix in ("begin", "wait", "call", "submit", "Answer", "Pending"):
                yield f"{alias}_{suffix}"
        if role == "server":
            for suffix in ("Right", "Incoming", "take", "reply", "abandon"):
                yield f"{alias}_{suffix}"
        if role == "publisher":
            yield alias + "_publish"
            yield alias + "_wait_match"
        if role == "subscription":
            yield alias + "_Received"
            yield alias + "_receive"
            yield alias + "_dropped"


def selection(project, locations=None):
    raw = json.loads(model.read(project / MANIFEST), object_pairs_hook=Pairs)
    cfg = fields(raw, "$", {"version", "interfaces"})
    if type(cfg.get("version")) is not int or cfg["version"] != 1:
        raise ValueError("$.version: expected 1")
    entries = cfg.get("interfaces")
    if type(entries) is not list or not entries:
        raise ValueError("$.interfaces: expected nonempty array")
    package = ET.fromstring(model.read(project / "package.xml"))
    deps = {(e.text or "").strip() for e in package if e.tag in ("depend", "exec_depend")}
    roots, names = {}, {}
    for index, entry in enumerate(entries):
        loc = f"$.interfaces[{index}]"
        if type(entry) is Pairs:
            loc += " " + str(next((v for k, v in entry if k == "type"), "<missing>"))
        item = fields(entry, loc, {"type", "as", "roles"})
        key = item.get("type")
        if not isinstance(key, str) or not re.fullmatch(
                r"[a-z][a-z0-9_]*/(msg|srv|action)/[A-Z][A-Za-z0-9]*", key):
            raise ValueError(f"{loc}.type: invalid interface")
        pkg, kind, _ = key.split("/")
        if pkg not in deps:
            raise ValueError(f"{loc}: missing direct dependency {pkg} in package.xml")
        alias = item.get("as", model.auto_name(key))
        if (not isinstance(alias, str) or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", alias)
                or alias in RESERVED or alias.startswith(("ros_", "ace_"))):
            raise ValueError(f"$.interfaces[{index}].as {key}: invalid or reserved name {alias}")
        roles = item.get("roles")
        if (type(roles) is not list or not roles or any(r not in ROLES[kind] for r in roles)
                or len(set(roles)) != len(roles)):
            raise ValueError(f"{loc}.roles: invalid or repeated role")
        for name in [key, alias, *generated_names(alias, roles, key)]:
            if name in names:
                raise ValueError(f"{loc}: conflicting name {name} with {names[name]}")
            names[name] = loc
        if locations is not None:
            locations[key] = f"$.interfaces[{index}].as"
        roots[key] = {"type": key, "as": alias, "roles": sorted(roles)}
    return [roots[key] for key in sorted(roots)]


def native_inputs(records):
    # ros-env takes the first share/<pkg>/rust/Cargo.toml in AMENT order.
    # Its generated module can include packages outside our data closure.
    paths = os.environ["AMENT_PREFIX_PATH"].split(os.pathsep)
    found = {}
    for index, prefix in enumerate(paths):
        if not prefix:
            continue
        for cargo in sorted(Path(prefix).glob("share/*/rust/Cargo.toml")):
            pkg = cargo.parents[1].name
            if pkg in found:
                continue
            root = cargo.parent
            files = {str(p.relative_to(root)): model.digest(model.read(p, model.BUDGET))
                     for p in sorted(root.rglob("*")) if p.is_file()}
            found[pkg] = {"prefix": index, "hash": model.digest(model.canonical(files))}
    for pkg in sorted({key.split("/")[0] for key in records}):
        actual = found.get(pkg)
        if not actual or Path(paths[actual["prefix"]]).resolve() != Path(
                model.get_package_prefix(pkg)).resolve():
            raise ValueError(f"missing-or-shadowed-rust-interface: {pkg}")
        source = Path(paths[actual["prefix"]]) / "share" / pkg / "rust/src/lib.rs"
        if not source.is_file():
            raise ValueError(f"missing-rust-source: {pkg}")
    return {"prefixes": paths, "rust": found}


def describe(project):
    locations = {}
    roots = selection(project, locations)
    records = model.resolve([r["type"] for r in roots])
    declared = {}
    for key, record in records.items():
        for symbol in re.findall(r"^(?:type|fn) (\w+)", record["auto"], re.M):
            if symbol in declared:
                raise ValueError(f"duplicate declaration {symbol}: {key}, {declared[symbol]}")
            declared[symbol] = key
    for key, record in records.items():
        for suffix in record["parts"]:
            symbol = model.auto_name(key) + ("_" + suffix if suffix else "") + "_default"
            if symbol in declared:
                raise ValueError(f"duplicate declaration {symbol}: {key}, {declared[symbol]}")
            declared[symbol] = key
    names = set(declared) | {"RosI16", "RosU16", "RosNumericView", "RosCloudView", "RosImageView"}
    for root in roots:
        key, alias = root["type"], root["as"]
        for name in [alias, *generated_names(alias, root["roles"], root["type"])]:
            if name in names and name != model.auto_name(key):
                raise ValueError(f"{locations[key]} {key}: {name} conflicts with {declared.get(name, 'SDK')}")
    native = native_inputs(records)
    deps = {k: v["identity"] for k, v in records.items()}
    selected = {k.split("/")[0] for k in deps}
    lock = dict(abi=ABI, version=1, interfaces=roots, identities=deps,
                native={pkg: native["rust"][pkg]["hash"] for pkg in sorted(selected)})
    return lock, records, native


def check_lock(project, lock, mode):
    path = project / LOCK
    expected = json.dumps(lock, sort_keys=True, indent=2) + "\n"
    old = model.read(path, model.BUDGET).decode("utf8") if path.exists() else ""
    if mode == "init" and path.exists():
        raise ValueError("lock-exists: use update")
    if mode != "init" and not path.exists():
        raise ValueError("missing-lock: use init")
    if old == expected:
        return
    diff = difflib.unified_diff(old.splitlines(), expected.splitlines(), LOCK, "resolved",
                                lineterm="")
    print("\n".join(diff), file=sys.stderr)
    if mode == "check":
        raise ValueError("stale-project-lock: review then update")
    with tempfile.TemporaryDirectory(dir=project) as tmp:
        draft = Path(tmp) / LOCK
        draft.write_text(expected, encoding="utf8")
        if mode == "init":
            # Publish without replacing a lock initialized by another process.
            os.link(draft, path)
        else:
            draft.replace(path)


def operations(lock, records):
    rows, arms, functions = [], [], []
    kinds = set()
    def check(key, spec, nested=False):
        for f in spec["fields"]:
            # Inline arrays cannot move from a field owner into a new
            # native record without moving the actual payload bytes.
            if f["representation"] == "view" and f.get("shape") == "fixed":
                raise ValueError(f"unsupported-operation: {key}.{f['name']} inline fixed view")
            if f["representation"] == "view" and (nested or f.get("type") not in model.SCALAR):
                raise ValueError(f"unsupported-operation: {key}.{f['name']} view in repeated records")
            if "/" in f["type"]:
                check(key + "." + f["name"], records[f["type"]]["parts"][""],
                      nested or f["shape"] != "value")
    for k, r in records.items():
        for part, spec in r["parts"].items():
            check(k + "." + (part or "msg"), spec)
    auto = [model.defaults(k, suffix, spec) for k, r in records.items()
            for suffix, spec in r["parts"].items()]
    for root in lock["interfaces"]:
        key, alias = root["type"], root["as"]
        record = records[key]
        for role in root["roles"]:
            slot = len(rows)
            helpers, payload_rust, types, methods = payloads.adapters(
                records, record, alias, role, slot, topics.leaves, topics.native, topics.ffi, topics.PAIR)
            auto.append(helpers)
            functions.append(payload_rust)
            kinds.update(types)
            if key.split("/")[1] == "action":
                arm, body, shim = actions.emit(alias, slot, record, records, role)
                ops = actions.OPS[role]
            elif key.split("/")[1] == "srv":
                emit, ops = ((services.client, ["begin", "wait", "call"]) if role == "client"
                             else (services.server, ["take", "reply", "abandon"]))
                arm, body, shim = emit(alias, slot, record, records)
            if "/msg/" not in key:
                rows.append(dict(slot=slot, type=key, role=role, alias=alias,
                                 operations=["bind", *ops, *methods],
                                 identity=record["identity"], parts=record["parts"]))
                auto.append(body)
                functions.append(shim)
                arms.append(f"            {slot} => {arm},")
                continue
            if key.split("/")[1] != "msg":
                raise ValueError(f"unsupported-operation: {key} {role}")
            ops = ["bind", *methods]
            rows.append(dict(slot=slot, type=key, role=role, alias=alias, operations=ops,
                             identity=record["identity"], parts=record["parts"]))
            ty = topics.native(record)
            name = f"{alias}_{role}"
            auto.append(f"""type {name}_Endpoint {{ node int; key int }}
fn {name}_with_depth(node int, topic Str, flags int, depth int) {name}_Endpoint {{
    let k = ros_bind_depth(node, topic, {slot}, flags, depth)
    return {name}_Endpoint(node, k)
}}
fn {name}(node int, topic Str, flags int) {name}_Endpoint {{
    return {name}_with_depth(node, topic, flags, 3)
}}
""")
            if role == "publisher":
                arm = f"s.put(s.session.publisher::<{ty}>(name, q)?)"
                body, shim = topics.publisher(alias, slot, record, records)
                ops.extend(["publish", "wait_match"])
            else:
                arm, body, shim = topics.subscription(alias, slot, record, records)
                ops.extend(["receive", "dropped"])
            auto.append(body)
            functions.append(shim)
            arms.append(f"            {slot} => {arm},")
    rust = """
// auto-ffi fn ros_bind symbol=ros2.bind.v2 form=pure ret=i32
pub fn ros_bind(node: i32, name: &str, slot: i32, flags: i32) -> i32 {
    ros_bind_depth(node, name, slot, flags, 3)
}
// auto-ffi fn ros_bind_depth symbol=ros2.bind_depth.v2 form=pure ret=i32
pub fn ros_bind_depth(node: i32, name: &str, slot: i32, flags: i32, depth: i32) -> i32 {
    code(with(node, |s| {
        let q = profile(flags, depth)?;
        let _ = q;
        if s.items.len() >= 256 { return Err(Failure::ResourceLimit); }
        match slot {
""" + "\n".join(arms) + """
            _ => Err(Failure::InvalidLayout),
        }
    }))
}
"""
    if kinds:
        common, shims = payloads.common(kinds, topics.ffi)
        auto.insert(0, common)
        functions.append(shims)
    names = set()
    for symbol in re.findall(r"^(?:type|fn) (\w+)", "".join(auto), re.M):
        if symbol in names:
            raise ValueError(f"conflicting name {symbol}")
        names.add(symbol)
    return rows, "".join(auto), rust + "".join(functions)


def generate(project, out):
    lock, records, native = describe(project)
    check_lock(project, lock, "check")
    rows, auto, rust = operations(lock, records)
    schema = model.generate(records.keys(), out / "schema")
    if model.canonical(records) != (schema / "schema.json").read_bytes():
        raise ValueError("interface-changed-during-generation")
    tools = ["Cargo.toml", "provider/Cargo.lock", "tools/host/Cargo.lock",
             "tools/build-runtime", "tools/AutoRos2.cmake"]
    for folder in ("src", "provider", "auto_ros2", "tools/host/src"):
        tools.extend(str(p.relative_to(SDK)) for p in (SDK / folder).rglob("*")
                     if p.suffix in (".rs", ".py"))
    inputs = {p: model.digest(model.read(SDK / p)) for p in tools}
    contract = dict(abi=ABI, rows=rows, schema=schema.name, native=native,
                    inputs=inputs, target=model.TARGET, lock=model.digest(model.read(project / LOCK)),
                    host=model.digest(model.read(Path(os.environ["CARGO_TARGET_DIR"]) /
                                                "debug/ros-host", 512 << 20)),
                    compiler=subprocess.check_output(["rustc", "-Vv"], text=True))
    files = {"endpoints.json": model.canonical(contract), "endpoints.at": auto.encode(),
             "endpoints.rs": rust.encode(), LOCK: model.read(project / LOCK)}
    for name in ("interfaces.at", "bindings.rs", "schema.json"):
        files[name] = (schema / name).read_bytes()
    bundle = out / model.digest(files["endpoints.json"])
    if bundle.exists():
        if any((bundle / k).read_bytes() != v for k, v in files.items()):
            raise ValueError("stale-project-bundle")
    else:
        with tempfile.TemporaryDirectory(dir=out) as tmp:
            stage = Path(tmp) / "unit"
            stage.mkdir()
            for k, v in files.items():
                (stage / k).write_bytes(v)
            stage.rename(bundle)
    return bundle


def build(project, src, dest, package):
    from . import application
    if ET.parse(project / "package.xml").findtext("name") != package:
        raise ValueError("project-package-name")
    # CMake does not pass the Make jobserver descriptors to this driver.
    for var in ("MAKEFLAGS", "MFLAGS", "CARGO_MAKEFLAGS"):
        os.environ.pop(var, None)
    env = dict(os.environ)
    target = Path(env.get("CARGO_TARGET_DIR", str(dest.parent / "cargo")))
    if not target.is_absolute():
        raise ValueError("expected absolute CARGO_TARGET_DIR")
    os.environ["CARGO_TARGET_DIR"] = env["CARGO_TARGET_DIR"] = str(target)
    subprocess.run(["cargo", "build", "--offline", "--locked", "--manifest-path",
                    SDK / "tools/host/Cargo.toml"], env=env, check=True)
    bindings = generate(project, dest.parent / "generated")
    env["ROS_BINDINGS"] = str(bindings / "bindings.rs")
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        runtime = Path(tmp) / "runtime"
        subprocess.run(["bash", SDK / "tools/build-runtime", runtime], env=env, check=True)
        application.build(runtime, src, dest, package)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=("init", "update", "check", "build"))
    parser.add_argument("project", type=Path)
    parser.add_argument("args", nargs="*")
    opts = parser.parse_args()
    project = opts.project.resolve()
    if opts.command == "build" and len(opts.args) == 3:
        src, dest, package = opts.args
        build(project, Path(src).resolve(), Path(dest).absolute(), package)
    elif opts.command != "build" and not opts.args:
        lock, _, _ = describe(project)
        check_lock(project, lock, opts.command)
    else:
        parser.error("build requires source-dir destination package")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, ET.ParseError, subprocess.SubprocessError) as exc:
        sys.exit(f"auto-ros2: {exc}")
