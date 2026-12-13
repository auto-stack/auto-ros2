"""Emit source and checked shim input from the very same typed field list."""
from . import schema, payloads
from .columns import Collection, join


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


def leaves(records, spec, prefix="", owner=""):
    """One stable order for both halves of a part, with qualified field paths."""
    for f in spec["fields"]:
        path = prefix + f["name"]
        if f["shape"] != "value" or f["type"] in schema.SCALAR:
            yield dict(f, name=path, owner=owner)
        else:
            yield from leaves(records, records[f["type"]]["parts"][""], path + ".", f["type"])


def construct(records, name, spec, values):
    args = []
    for f in spec["fields"]:
        if f["shape"] != "value" or f["type"] in schema.SCALAR:
            args.append(next(values))
        else:
            args.append(construct(records, schema.auto_name(f["type"]),
                                  records[f["type"]]["parts"][""], values))
    return f"{name}({', '.join(args) or '0u8'})"


def publisher(alias, slot, record, records):
    key = record["key"]
    ty = native(record)
    message = schema.auto_name(key)
    spec = record["parts"][""]
    fields = list(leaves(records, spec, owner=key.split(".")[0]))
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
    writes, shim = writer(records, key, spec, op, ty)
    return auto + writes + f"""    return {op}_send(ep.node, draft, ep.key)
}}
""", rust + shim


def writer(records, key, spec, op, ty):
    fields = list(leaves(records, spec, owner=key.split(".")[0]))
    auto, rust = "", ""
    steps = []
    if any(f["shape"] != "value" and f["representation"] != "view" for f in fields):
        auto += "    var used = 0\n"
    for index, f in enumerate(fields):
        path = key + "." + f["name"]
        setter = f"{op}_field{index}"
        if f["representation"] == "view":
            view = "msg." + f["name"]
            op_view = "ros_" + payloads.kind(f).lower()
            auto += f"""    if {view}.generation != ep.node.as(u64) || {op_view}_valid({view}) != 0 {{ return -12 }}
"""
            call = f"{setter}(ep.node, draft, {view}.owner.as(int))"
            rust += ffi(setter, PAIR + ", owner: i32", payloads.setter(ty, index, key, f))
        elif f["shape"] != "value":
            col = Collection(records, key, f, index)
            pre, writes, call, shim = col.writer(op, ty, ffi, PAIR)
            auto += pre
            steps.append(writes)
            rust += shim
        else:
            if f["type"] == "string":
                auto += f'    if msg.{f["name"]}.len_bytes() > {limit(f)} {{ return -34 }}\n'
            hold = "hold" if f["type"] == "string" else "_hold"
            rust += ffi(setter, PAIR + ", value: " + lane(f),
                        f"field::<{ty}>(node, key, {index}, |msg, {hold}| "
                        f"{{ {assign(f, path)} Ok(()) }})")
            call = f"{setter}(ep.node, draft, {operand(f)})"
        steps.append(f"""    let status{index} = {call}
    if status{index} != 0 {{
        let released{index} = ros_release(ep.node, draft)
        return status{index}
    }}
""")
    auto += f"""    let draft = {op}_start(ep.node, ep.key)
    if draft < 1 {{ return draft }}
""" + "".join(steps)
    return auto, rust


def getter(op, index, ty, f):
    name = f"{op}_get{index}"
    scalar = schema.SCALAR[f["type"]]
    arg = "msg." + f["name"]
    ret = lane(f)
    expr = f"{name}(ep.node, key)"
    if scalar == "Str":
        arg = f"String::from_utf8(raw_text(&{arg}).to_owned()).expect(\"validated text\")"
        ret = "Str"
    elif scalar in ("i16", "u16"):
        high = f"{name}_hi"
        rust = ffi(name, PAIR, f"read::<{ty}, _>(node, key, |msg| i32::from({arg} as u8)).unwrap_or_default()")
        rust += ffi(high, PAIR, f"read::<{ty}, _>(node, key, |msg| i32::from({arg} >> 8)).unwrap_or_default()")
        return (f'{schema.AUTO[f["type"]]}({expr}.as(u8), {high}(ep.node, key).as({scalar[0]}8))', rust)
    elif scalar in ("i8", "u8"):
        arg = f"i32::from({arg})"
        expr += f".as({scalar})"
    return expr, ffi(name, PAIR, f"read::<{ty}, _>(node, key, |msg| {arg}).unwrap_or_default()", ret)


def subscription(alias, slot, record, records):
    key = record["key"]
    ty = native(record)
    message = schema.auto_name(key)
    spec = record["parts"][""]
    op = f"ros_s{slot}"
    ep = alias + "_subscription_Endpoint"
    rust = ffi(op + "_wait", PAIR + ", ms: i32",
               f"event(Completion::Record(node), ctx, port, move || receive::<{ty}>(node, key, ms))",
               None)
    rust += ffi(op + "_drops", PAIR, f"refused::<{ty}>(node, key)")
    result = alias + "_Received"
    blank = message + "_default()"
    measure, args, reads, shim = reader(records, key, message, spec, op, ty, result, blank)
    arm = f"subscribe::<{ty}>(s, name, q, {measure})"
    rust += shim
    auto = f"""type {result} {{ status int; value {message} }}
fn {alias}_dropped(ep {ep}) int {{
    return {op}_drops(ep.node, ep.key)
}}
fn {alias}_receive(ep {ep}, ms int) {result} {{
    let ticket = {op}_wait(ep.node, ep.key, ms).wait
{decode(result, blank)}{reads}    let msg = {args}
    let status = {op}_check(ep.node, key)
    view_close(ticket)
    if status != 0 {{ return {result}(status, {blank}) }}
    return {result}(0, msg)
}}
"""
    return arm, auto, rust


def reader(records, key, message, spec, op, ty, result, blank):
    fields = list(leaves(records, spec, owner=key.split(".")[0]))
    rust = ffi(op + "_check", PAIR, f"code(read::<{ty}, _>(node, key, |_| 0))")
    if any(f["representation"] == "view" for f in fields):
        rust = ffi(op + "_check", PAIR, f"payload::checked::<{ty}>(node, key)")
    measure, values, reads = [], [], ""
    if any(f["shape"] != "value" and f["representation"] != "view" for f in fields):
        measure.append("let mut used = 0;")
    for i, f in enumerate(fields):
        if f["representation"] == "view":
            name = f"{op}_get{i}"
            rust += ffi(name, PAIR, payloads.getter(ty, key, f, fields))
            reads += f"""    let v{i} = {name}(ep.node, key)
    if v{i} < 1 {{
        view_close(ticket)
        return {result}(v{i}, {blank})
    }}
"""
            values.append(f"ros_{payloads.kind(f).lower()}_view(ep.node, v{i})")
            data = "msg." + f["name"]
            measure.append(payloads.validate(key, f, data))
            if f["shape"] != "fixed":
                measure.append(f"size = size.checked_add(std::mem::size_of_val(&{data}[..])).ok_or(Failure::ResourceLimit)?;")
            continue
        if f["shape"] != "value":
            col = Collection(records, key, f, i)
            code, shim = col.reader(op, ty, ffi, PAIR, result, blank)
            reads += code
            rust += shim
            values.append(col.result)
            measure.append(join(col.measure))
            continue
        expr, shim = getter(op, i, ty, f)
        values.append(expr)
        rust += shim
        if f["type"] == "string":
            name = f["name"]
            measure.append(f"""let text = raw_text(&msg.{name});
            text_check(text, {limit(f)}, "{key}.{name}")?;
            size = size.checked_add(text.len() + 1).ok_or(Failure::ResourceLimit)?;""")
    var = "msg" if measure else "_msg"
    measure_fn = f"""|{var}| {{
            #[allow(unused_mut)]
            let mut size = std::mem::size_of::<{ty}>();
            {" ".join(measure)}
            Ok(size)
        }}"""
    args = construct(records, message, spec, iter(values))
    return measure_fn, args, reads, rust


def decode(result, blank):
    return f"""    let key = view_at(ticket, 0) + view_at(ticket, 1) * 256 + view_at(ticket, 2) * 65536 + view_at(ticket, 3) * 16777216
    if view_at(ticket, 4) != 0 {{
        view_close(ticket)
        return {result}(0 - key, {blank})
    }}
"""
