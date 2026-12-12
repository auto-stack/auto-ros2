"""Emit source and checked shim input from the very same typed field list."""
from . import schema


def ffi(name, args, body, ret="i32"):
    kind = "complete_event" if ret is None else f"pure ret={ret}"
    ty = {"Str": "String", None: "i32"}.get(ret, ret)
    if ret is None:
        args = "ctx: i64, port: u64, " + args
    return (f"// auto-ffi fn {name} symbol=ros2.{name}.v2 form={kind}\n"
            f"pub fn {name}({args}) -> {ty} {{\n    {body}\n}}\n")


def native(record):
    return "::rmw::".join(record["rust"].rsplit("::", 1))


def limit(f):
    return min(f["bound"] or 65536, 65536)


def lane(f):
    scalar = schema.SCALAR[f["type"]]
    return {"Str": "&str", "i16": "i32", "u16": "i32", "u8": "i32", "i8": "i32"}.get(
        scalar, scalar)


def assign(f, path):
    ty, name = schema.SCALAR[f["type"]], f["name"]
    dest = f"msg.{name}"
    if ty == "Str":
        return (f'text_check(value.as_bytes(), {limit(f)}, "{path}")?; '
                'hold.grow(value.len() + 1)?; '
                f'{dest} = value.try_into().map_err(|_| Failure::InvalidLayout)?;')
    if ty != lane(f):
        return f"{dest} = value.try_into().map_err(|_| Failure::InvalidLayout)?;"
    return f"{dest} = value;"


def operand(f):
    ty = schema.SCALAR[f["type"]]
    arg = "msg." + f["name"]
    if ty in ("i16", "u16"):
        return f"ros_{ty}({arg})"
    if ty in ("i8", "u8"):
        return f"{arg}.as(int)"
    return arg


PAIR = "node: i32, key: i32"


def publisher(alias, slot, record):
    key = record["key"]
    ty = native(record)
    message = schema.auto_name(key)
    fields = record["parts"][""]["fields"]
    op = f"ros_p{slot}"
    ep = alias + "_publisher_Endpoint"
    rust = ffi(op + "_start", PAIR, f"begin_write::<{ty}>(node, key)")
    rust += ffi(op + "_send", PAIR + ", target: i32",
                f"commit::<{ty}>(node, key, target, {len(fields)})")
    rust += ffi(op + "_ready", PAIR + ", ms: i32",
                f"event(Completion::Scalar, ctx, port, move || match_output::<{ty}>(node, key, ms))",
                None)
    auto = f"""fn {alias}_wait_match(ep {ep}, ms int) int {{
    let result = {op}_ready(ep.node, ep.key, ms).wait
    return result
}}
fn {alias}_publish(ep {ep}, msg {message}) int {{
"""
    steps = []
    for index, f in enumerate(fields):
        path = key + "." + f["name"]
        if f["type"] == "string":
            auto += f'    if msg.{f["name"]}.len_bytes() > {limit(f)} {{ return -34 }}\n'
        setter = f"{op}_field{index}"
        hold = "hold" if f["type"] == "string" else "_hold"
        rust += ffi(setter, PAIR + ", value: " + lane(f),
                    f"field::<{ty}>(node, key, {index}, |msg, {hold}| "
                    f"{{ {assign(f, path)} Ok(()) }})")
        steps.append(f"""    let status{index} = {setter}(ep.node, draft, {operand(f)})
    if status{index} != 0 {{
        let released{index} = ros_release(ep.node, draft)
        return status{index}
    }}
""")
    auto += f"""    let draft = {op}_start(ep.node, ep.key)
    if draft < 1 {{ return draft }}
""" + "".join(steps) + f"""    return {op}_send(ep.node, draft, ep.key)
}}
"""
    return auto, rust
