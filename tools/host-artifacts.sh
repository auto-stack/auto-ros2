# The explicit CDR oracle can leave a second feature set in debug/deps.
cargo build --locked --offline --manifest-path tools/host/Cargo.toml --message-format=json > "$out/host.jsonl"
host_rlib() {
  python3 - "$1" "$out/host.jsonl" <<'PY'
import json, sys
with open(sys.argv[2]) as lines:
    paths = [f for m in map(json.loads, lines) if m.get("reason") == "compiler-artifact"
             and m["target"]["name"] == sys.argv[1] for f in m["filenames"] if f.endswith(".rlib")]
if len(paths) != 1:
    sys.exit(f"expected a unique host rlib for {sys.argv[1]}")
print(paths[0])
PY
}
