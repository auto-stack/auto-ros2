"""Build and run a relocatable, version-locked Auto package on ROS 2 Humble."""
from collections import Counter
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import tempfile

ABI = "ros2-humble.v1"
LIB = "libauto_ros_provider.so"
HOST = "ros-host"
CORE = [LIB, HOST, "provider.rs", "rustc-id", "interfaces.at", "bindings.rs",
        "schema.json", "application.py", "provider.lock", "host.lock"]
LOCK = "runtime.json"
PROJECT_ABI = "ros2-humble.v2"
EXTRA = ["endpoints.json", "endpoints.rs", "endpoints.at", "ros2.bindings.lock"]


def sha(path):
    if not path.is_file():
        raise ValueError(f"missing-file: {path.name}")
    return hashlib.sha256(path.read_bytes()).hexdigest()


def dump(path, value):
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n")


def target():
    if (platform.system(), platform.machine(), platform.libc_ver()[0],
            os.getenv("ROS_DISTRO"), os.getenv("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")) != (
            "Linux", "x86_64", "glibc", "humble", "rmw_fastrtps_cpp"):
        raise ValueError("unsupported-target: Humble x86_64 glibc rmw_fastrtps_cpp required")


def interfaces(root):
    from ament_index_python.packages import get_package_prefix, PackageNotFoundError
    prefixes = {}
    for key, record in json.loads((root / "schema.json").read_bytes()).items():
        pkg, kind, _ = key.split("/")
        if pkg not in prefixes:
            try:
                prefix = Path(get_package_prefix(pkg))
            except PackageNotFoundError as exc:
                raise ValueError(f"missing-package: {pkg}") from exc
            prefixes[pkg] = prefix
            name = f"lib{pkg}__rosidl_typesupport_c.so"
            support = prefix / "lib" / name
            if not support.is_file() or sha(support) != record["type_support"]:
                raise ValueError(f"type-support: {pkg}")
            if sha(prefix / "share" / pkg / "package.xml") != record["package"]:
                raise ValueError(f"package-version: {pkg}")
        base = prefixes[pkg] / "share" / key
        if (sha(base.with_suffix("." + kind)) != record["source"]
                or sha(base.with_suffix(".idl")) != record["idl"]):
            raise ValueError(f"stale-interface: {key}")


def linked(binary):
    proc = subprocess.run(["ldd", str(binary)], capture_output=True, text=True,
                          env=dict(os.environ, LC_ALL="C"), timeout=5)
    if proc.returncode or "not found" in proc.stdout:
        raise ValueError(f"missing-library: {binary.name} {proc.stdout} {proc.stderr}")
    return {name: sha(Path(path)) for name, path in
            re.findall(r"^\s*(\S+) => (/.*?) \(0x", proc.stdout, re.MULTILINE)}


def dynamic_support(provider, root):
    from ament_index_python.packages import get_package_prefix
    libs = {}
    # A small message may only reference typesupport_c directly. Fast DDS
    # loads the concrete implementation at first use, after ELF inspection.
    packages = {key.split("/")[0] for key in json.loads((root / "schema.json").read_bytes())}
    for file in provider:
        for suffix in ("__rosidl_generator_c.so", "__rosidl_typesupport_c.so"):
            if file.startswith("lib") and file.endswith(suffix):
                packages.add(file[3:-len(suffix)])
    search = [Path(d) for d in os.getenv("LD_LIBRARY_PATH", "").split(":") if d]
    for pkg in sorted(packages):
        name = "lib" + pkg + "__rosidl_typesupport_fastrtps_c.so"
        lib = Path(get_package_prefix(pkg)) / "lib" / name
        selected = next((d / name for d in search if (d / name).is_file()), None)
        if not lib.is_file() or selected is None or sha(selected) != sha(lib):
            raise ValueError(f"missing-or-shadowed-type-support: {name}")
        libs[name] = sha(lib)
    return libs


def middleware():
    from ament_index_python.packages import get_package_prefix
    prefix = Path(get_package_prefix("rmw_fastrtps_cpp"))
    library = prefix / "lib/librmw_fastrtps_cpp.so"
    search = [Path(d) / library.name for d in os.getenv("LD_LIBRARY_PATH", "").split(":") if d]
    selected = next((p for p in search if p.is_file()), None)
    if selected is None or sha(selected) != sha(library):
        raise ValueError("missing-or-shadowed-rmw")
    return dict(rmw=sha(library), linked=linked(library))


def seal(sdk, root, schema):
    target()
    from auto_ros2.schema import admit_set
    records = json.loads((schema / "schema.json").read_bytes())
    abi, files = ABI, CORE
    identity = schema.name
    if (schema / "endpoints.json").is_file():
        from auto_ros2 import endpoints
        from auto_ros2.schema import auto_source, rust_source, canonical, resolve
        abi, files = PROJECT_ABI, CORE + EXTRA
        contract = json.loads((schema / "endpoints.json").read_bytes())
        lock = json.loads((schema / endpoints.LOCK).read_bytes())
        current = resolve([r["type"] for r in lock["interfaces"]])
        rows, auto, rust = endpoints.operations(lock, current)
        identity = sha(schema / "schema.json")
        if (sha(schema / "endpoints.json") != schema.name or contract["abi"] != abi
                or contract["schema"] != identity or sha(schema / endpoints.LOCK) != contract["lock"]
                or lock["abi"] != abi or lock["identities"] != {k: v["identity"] for k, v in current.items()}
                or canonical(current) != (schema / "schema.json").read_bytes()
                or auto_source(current).encode() != (root / "interfaces.at").read_bytes()
                or rust_source(current).encode() != (schema / "bindings.rs").read_bytes()
                or rows != contract["rows"] or auto.encode() != (schema / "endpoints.at").read_bytes()
                or rust.encode() != (schema / "endpoints.rs").read_bytes()
                or endpoints.native_inputs(current) != contract["native"]
                or sha(root / HOST) != contract["host"]
                or (root / "rustc-id").read_text() != contract["compiler"]
                or any(sha(sdk / p) != h for p, h in contract["inputs"].items())):
            raise ValueError("stale-project-inputs")
        for name in EXTRA:
            shutil.copyfile(schema / name, root / name)
    else:
        admit_set(schema, {k: v["identity"] for k, v in records.items()})
    for name in ("bindings.rs", "schema.json"):
        shutil.copyfile(schema / name, root / name)
    shutil.copyfile(__file__, root / "application.py")
    shutil.copyfile(sdk / "provider/Cargo.lock", root / "provider.lock")
    shutil.copyfile(sdk / "tools/host/Cargo.lock", root / "host.lock")
    deps = linked(root / LIB)
    if "librcl.so" not in deps:
        raise ValueError("missing-rcl")
    dump(root / LOCK, dict(abi=abi, schema=identity,
                           files={f: sha(root / f) for f in files},
                           provider=deps, host=linked(root / HOST), middleware=middleware(),
                           fastdds=dynamic_support(deps, root)))
    verify(root)


def verify(root):
    target()
    lock = json.loads((root / LOCK).read_bytes())
    if lock.get("abi") not in (ABI, PROJECT_ABI):
        raise ValueError("wrong-abi")
    files = CORE + EXTRA if lock["abi"] == PROJECT_ABI else CORE
    if set(lock["files"]) != set(files):
        raise ValueError("incomplete-runtime")
    for name in files:
        if not (root / name).is_file() or sha(root / name) != lock["files"][name]:
            raise ValueError(f"missing-or-stale-artifact: {name}")
    if sha(root / "schema.json") != lock["schema"]:
        raise ValueError("stale-schema")
    interfaces(root)
    if dynamic_support(lock["provider"], root) != lock["fastdds"]:
        raise ValueError("fastdds-type-support-version")
    if middleware() != lock["middleware"]:
        raise ValueError("middleware-version")
    for file, key in [(LIB, "provider"), (HOST, "host")]:
        if linked(root / file) != lock[key]:
            raise ValueError(f"library-version: {file}")


    return files


def host(root, mode, source):
    return [str(root / HOST), mode, str(root / "provider.rs"),
            (root / "rustc-id").read_text().strip(), str(root / LIB), str(source)]


def compile_program(out, generated, binary):
    # The generated language runtime emits whole modules, including unused
    # APIs. Report upstream lint totals separately from application errors.
    env = {k: v for k, v in os.environ.items() if k not in ("MAKEFLAGS", "MFLAGS", "CARGO_MAKEFLAGS")}
    proc = subprocess.run(["rustc", "--edition=2021", "--error-format=json", "main.rs",
                           "-o", binary, "-L", f"native={out}", "-l", "dylib=auto_ros_provider",
                           "-C", "link-arg=-Wl,-rpath,$ORIGIN",
                           "-C", "link-arg=-Wl,-rpath-link,/opt/ros/humble/lib"],
                          cwd=generated, env=env, text=True, stderr=subprocess.PIPE, timeout=120)
    counts = Counter()
    for line in proc.stderr.splitlines():
        diagnostic = json.loads(line)
        code = (diagnostic.get("code") or {}).get("code")
        spans = diagnostic.get("spans", [])
        if diagnostic["level"] == "warning" and code and spans and all(
                span["file_name"] in ("generated.rs", "a2x_runtime.rs") for span in spans):
            counts[code] += 1
        elif diagnostic["level"] != "warning" or spans:
            print(diagnostic.get("rendered", line), file=sys.stderr)
    if counts:
        print(f"{binary.name} ACE generated diagnostics {dict(counts)}")
    proc.check_returncode()


def build(root, src, dest, package):
    files = verify(root)
    if not re.fullmatch("[a-z][a-z0-9_]*", package):
        raise ValueError("invalid-package-name")
    if subprocess.check_output(["rustc", "-Vv"]) != (root / "rustc-id").read_bytes():
        raise ValueError("compiler-version")
    inputs = sorted(src.glob("*.at"))
    if not inputs:
        raise ValueError("no-auto-sources")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as temp:
        base = Path(temp) / "package"
        out = base / "share" / package / "auto"
        scripts = base / "lib" / package
        out.mkdir(parents=True)
        scripts.mkdir(parents=True)
        for file in files + [LOCK]:
            shutil.copy2(root / file, out / file)
        manifest = dict(runtime=sha(out / LOCK), applications={})
        for source in inputs:
            name = source.stem
            if source.name in files or not re.fullmatch("[a-z][a-z0-9_]*", name):
                raise ValueError(f"invalid-application: {name}")
            app = out / source.name
            preamble = (out / "interfaces.at").read_bytes()
            if "endpoints.at" in files:
                preamble += (out / "endpoints.at").read_bytes()
            app.write_bytes(preamble + source.read_bytes())
            generated = Path(temp) / "generated" / name
            subprocess.run(host(out, "a2r", app) + [generated], check=True, timeout=90)
            binary = out / (name + ".bin")
            compile_program(out, generated, binary)
            libs = linked(binary)
            if libs.get(LIB) != sha(out / LIB):
                raise ValueError("provider-resolution")
            manifest["applications"][name] = dict(source=sha(app), binary=sha(binary), libraries=libs)
            for backend in ("av", "a2r"):
                launcher = scripts / f"{name}_{backend}"
                launcher.write_text(f"""#!/usr/bin/env python3
from pathlib import Path
import os, sys
root = Path(__file__).resolve().parents[2] / "share" / "{package}" / "auto"
os.execv(sys.executable, [sys.executable, "-B", str(root / "application.py"), "run", "{name}", "{backend}", *sys.argv[1:]])
""")
                launcher.chmod(0o755)
        dump(out / "apps.json", manifest)
        publish(base, dest, package)


def publish(base, dest, package):
    """Move only fully linked bundles into the managed staging destination."""
    # A new build directory is populated only after every app has linked.
    if dest.exists():
        if dest.is_symlink() or not (dest / "share" / package / "auto/apps.json").is_file():
            raise ValueError("unmanaged-destination")
        previous = base.parent / "previous"
        dest.rename(previous)
        try:
            base.rename(dest)
        except OSError:
            previous.rename(dest)
            raise
    else:
        base.rename(dest)


def managed_commands(root):
    names = json.loads((root / "apps.json").read_bytes())["applications"]
    if not names or any(not re.fullmatch("[a-z][a-z0-9_]*", n) for n in names):
        raise ValueError("invalid-installed-manifest")
    return {f"{name}_{backend}" for name in names for backend in ("av", "a2r")}


def install(bundle, prefix, package):
    """Commit the runtime and its launchers together. Preserve ament and other tools."""
    if not re.fullmatch("[a-z][a-z0-9_]*", package):
        raise ValueError("invalid-package-name")
    runtime = Path("share") / package / "auto"
    scripts = Path("lib") / package
    for relative in (Path("share"), runtime.parent, runtime, Path("lib"), scripts):
        if (prefix / relative).is_symlink():
            raise ValueError(f"unmanaged-destination: {relative}")
    old = managed_commands(prefix / runtime) if (prefix / runtime).exists() else set()
    new = managed_commands(bundle / runtime)
    for name in old | new:
        path = prefix / scripts / name
        if path.is_symlink() or (path.exists() and (name not in old or not path.is_file())):
            raise ValueError(f"unmanaged-destination: {name}")
    prefix.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix=".auto-install-", dir=prefix))
    stage, backup = work / "stage", work / "previous"
    moved, placed = [], []
    cleanup = True
    try:
        shutil.copytree(bundle / runtime, stage / runtime)
        verify(stage / runtime)
        (stage / scripts).mkdir(parents=True)
        for name in new:
            shutil.copy2(bundle / scripts / name, stage / scripts / name)
        # Stage on the destination volume. Nothing above changes the old package.
        try:
            for rel in [runtime] + [scripts / n for n in sorted(old | new)]:
                live = prefix / rel
                live.parent.mkdir(parents=True, exist_ok=True)
                if live.exists():
                    (backup / rel).parent.mkdir(parents=True, exist_ok=True)
                    live.rename(backup / rel)
                    moved.append(rel)
                if (stage / rel).exists():
                    (stage / rel).rename(live)
                    placed.append(rel)
        except BaseException:
            cleanup = False
            try:
                for rel in reversed(placed):
                    (prefix / rel).rename(stage / rel)
                for rel in reversed(moved):
                    (backup / rel).rename(prefix / rel)
            except OSError as error:
                raise OSError(f"rollback-incomplete: retained {work}") from error
            cleanup = True
            raise
    finally:
        if cleanup:
            shutil.rmtree(work)


def run(root, name, backend, args):
    manifest = json.loads((root / "apps.json").read_bytes())
    verify(root)
    if sha(root / LOCK) != manifest["runtime"]:
        raise ValueError("stale-runtime-lock")
    item = manifest["applications"][name]
    app = root / (name + ".at")
    binary = root / (name + ".bin")
    if sha(app) != item["source"] or sha(binary) != item["binary"]:
        raise ValueError("stale-application")
    if linked(binary) != item["libraries"]:
        raise ValueError("application-library-version")
    if backend == "av":
        cmd = host(root, "av", app)
    elif backend == "a2r":
        cmd = [str(binary)]
    else:
        raise ValueError("unsupported-backend")
    os.execv(cmd[0], cmd + args)


def main():
    if sys.argv[1:2] == ["run"] and len(sys.argv) >= 4:
        return run(Path(__file__).resolve().parent, sys.argv[2], sys.argv[3], sys.argv[4:])
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=["seal", "build", "verify", "install"])
    parser.add_argument("root", type=Path)
    parser.add_argument("params", type=Path, nargs="*")
    par = parser.parse_args()
    root = par.root.resolve()
    if par.command == "seal":
        seal(par.params[0], root, par.params[1])
    elif par.command == "install":
        prefix, package = par.params
        install(root, prefix.absolute(), str(package))
    elif par.command == "build":
        src, dest, package = par.params
        build(root, src.resolve(), dest.absolute(), str(package))
    else:
        verify(root)
        print(json.loads((root / LOCK).read_bytes())["abi"], sha(root / LOCK))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, KeyError, subprocess.SubprocessError) as exc:
        sys.exit(f"auto-ros2: {exc}")
