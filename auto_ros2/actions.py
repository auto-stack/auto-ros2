"""Generate the same role adapters for every action record."""
from . import schema, topics
from .services import endpoint
from .topics import PAIR, ffi

OPS = {"client": ["start", "uuid", "feedback", "dropped", "cancel", "result", "release"],
       "server": ["take", "accept", "reject", "publish_feedback", "succeed", "abort",
                  "cancelling", "cancelled"]}
EXTRA = {"client": ["GoalHandle", "submit", "Update", "Outcome"],
         "server": ["Incoming", "Right"]}


def names(role):
    return OPS[role] + EXTRA[role]


def event(op, params, body, record=False):
    kind = "Record(node)" if record else "Scalar"
    return ffi(op, PAIR + params,
               f"event(Completion::{kind}, ctx, port, move || {body})", None)


def emit(alias, slot, record, records, role):
    client = role == "client"
    ty, raw, key = record["rust"], topics.native(record), record["key"]
    if any(f["representation"] == "view" for spec in record["parts"].values()
           for f in topics.leaves(records, spec)):
        ty = "auto_ros2::shared::Native<" + ty + ">"
    msg = schema.auto_name(key)
    ep = f"{alias}_{role}_Endpoint"
    op = f"ros_a{slot}"
    kind = "Remote" if client else "Right"
    right = alias + ("_GoalHandle" if client else "_Right")
    auto = endpoint(alias, role, slot) + f"type {right} {{ node int; endpoint int; key int }}\n"
    rust = ffi(op + "_claim", PAIR + ", target: i32",
               f"actions::claim::<actions::{kind}<{ty}>>(node, key, target)")
    checks = {}
    for part, suffix, fn in ([("Feedback", "Update", "feedback"), ("Result", "Outcome", "result")]
                             if client else [("Goal", "Incoming", "take")]):
        code = op + "_" + fn
        result = alias + "_" + suffix
        blank = f"{msg}_{part}_default()"
        more = ""
        args = f"ep {ep}, ms int"
        call = "ep.node, ep.key, ms"
        setup = ""
        if client:
            args = f"ep {right}, ms int"
            call = "ep.node, ep.key, ep.endpoint, ms"
        if part == "Goal":
            more = f"; right {right}"
            blank += f", {right}(0, 0, 0)"
            setup = f"""    let issued = {op}_claim(ep.node, key, ep.key)
    if issued < 1 {{
        view_close(ticket)
        return {result}(issued, {blank})
    }}
"""
            extra = f", {right}(ep.node, ep.key, issued)"
        elif part == "Result":
            more = "; terminal int"
            blank += ", 0"
            rust += ffi(op + "_status", PAIR, "actions::status(node, key)")
            setup = f"    let terminal = {op}_status(ep.node, key)\n"
            extra = ", terminal"
        else:
            extra = ""
        measure, values, reads, getters = topics.reader(
            records, key + "." + part, msg + "_" + part, record["parts"][part],
            code, raw + "_" + part, result, blank)
        checks[part] = measure
        params = ", target: i32" if client else ""
        target = ", target" if client else ""
        check = ", " + measure if part == "Result" else ""
        rust += getters + event(code + "_wait", params + ", ms: i32",
                                f"actions::{fn}::<{ty}>(node, key{target}, ms{check})", True)
        auto += f"""type {result} {{ status int; value {msg}_{part}{more} }}
fn {alias}_{fn}({args}) {result} {{
    let ticket = {code}_wait({call}).wait
{topics.decode(result, blank)}{reads}    let msg = {values}
    let rc = {code}_check(ep.node, key)
    if rc != 0 {{
        view_close(ticket)
        return {result}(rc, {blank})
    }}
{setup}    view_close(ticket)
    return {result}(0, msg{extra})
}}
"""
    for part in (["Goal"] if client else ["Feedback", "Result"]):
        code = op + "_" + part.lower()
        spec = record["parts"][part]
        n = len(list(topics.leaves(records, spec)))
        writes, setters = topics.writer(records, key + "." + part, spec, code, raw + "_" + part)
        owner = "Caller" if client else "Host"
        rust += setters + ffi(code + "_start", PAIR,
                              f"start::<{raw}_{part}, actions::{owner}<{ty}>>(node, key)")
        if client:
            rust += event(op + "_begin", ", target: i32, ms: i32",
                          f"actions::begin::<{ty}>(node, key, target, {n}, ms, {checks['Feedback']})", True)
            auto += f"""fn {alias}_submit(ep {ep}, msg {msg}_Goal, ms int) int {{
{writes}    let ticket = {op}_begin(ep.node, draft, ep.key, ms).wait
    let key = view_at(ticket, 0) + view_at(ticket, 1) * 256 + view_at(ticket, 2) * 65536 + view_at(ticket, 3) * 16777216
    if view_at(ticket, 4) != 0 {{
        view_close(ticket)
        let freed = ros_release(ep.node, draft)
        return 0 - key
    }}
    let goal = {op}_claim(ep.node, key, ep.key)
    view_close(ticket)
    return goal
}}
fn {alias}_start(ep {ep}, msg {msg}_Goal, ms int) {right} {{
    let goal = {alias}_submit(ep, msg, ms)
    return {right}(ep.node, ep.key, goal)
}}
fn {alias}_cancel(g {right}, ms int) int {{
    return {op}_cancel(g.node, g.key, g.endpoint, ms).wait
}}
"""
            rust += event(op + "_cancel", ", target: i32, ms: i32",
                          f"actions::cancel::<{ty}>(node, key, target, ms)")
            for fn in ("uuid", "dropped", "release"):
                ret = "Str" if fn == "uuid" else "i32"
                rust += ffi(op + "_" + fn, PAIR + ", target: i32",
                            f"actions::{fn}::<{ty}>(node, key, target)", ret)
                auto += f"""fn {alias}_{fn}(g {right}) {"int" if ret == "i32" else ret} {{
    return {op}_{fn}(g.node, g.key, g.endpoint)
}}
"""
            continue
        result = part == "Result"
        terminals = [("succeed", 4), ("cancelled", 5), ("abort", 6)]
        for fn, status in terminals if result else [("publish_feedback", 0)]:
            rust += event(code + "_" + fn, ", target: i32, right: i32",
                          f"actions::send::<{ty}>(node, key, target, right, {n}, {status})")
            auto += f"""fn {alias}_{fn}(ep {ep}, right {right}, msg {msg}_{part}) int {{
    if ep.node != right.node || ep.key != right.endpoint {{ return -12 }}
{writes}    let rc = {code}_{fn}(ep.node, draft, ep.key, right.key).wait
    if rc != 0 {{
        let freed = ros_release(ep.node, draft)
    }}
    return rc
}}
"""
    if client:
        arm = f"s.put(Arc::new(s.session.action::<{ty}>(name)?))"
    else:
        arm = f"actions::serve::<{ty}>(s, name, {checks['Goal']})"
        for fn in ["accept", "reject", "cancelling"]:
            call = f"{op}_{fn}(r.node, r.key, r.endpoint)"
            if fn == "cancelling":
                rust += ffi(op + "_" + fn, PAIR + ", target: i32",
                            f"actions::cancelling::<{ty}>(node, key, target)")
            else:
                rust += event(op + "_" + fn, ", target: i32",
                              f"actions::decide::<{ty}>(node, key, target, {str(fn == 'accept').lower()})")
                call += ".wait"
            auto += f"""fn {alias}_{fn}(r {right}) int {{
    return {call}
}}
"""
    return arm, auto, rust
