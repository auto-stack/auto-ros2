"""Static payload accessors. A view never passes through list lowering."""
from . import schema

KINDS = {"Image": 1, "Cloud": 2, "Numeric": 3}


def kind(f):
    return schema.PAYLOAD.get(f["owner"], "Numeric")


def tag(f):
    return KINDS[kind(f)]


def path_key(key, f):
    return key + "." + f["name"]


def access(ty, f):
    path = f["name"]
    lane = schema.SCALAR[f["type"]]
    return (f'|v| bytes_of::<{lane}>(&v.downcast_ref::<{ty}>().unwrap().{path}), '
            f'|v| bytes_of_mut::<{lane}>(&mut v.downcast_mut::<{ty}>().unwrap().{path})')


def validate(key, f, data):
    path = f["name"]
    parent = "msg" + ("." + path.rsplit(".", 1)[0] if "." in path else "")
    name = kind(f)
    if name == "Numeric":
        check = f"auto_ros2::layout::NumericView::checked(id, &{data}, {f['size']})"
    else:
        check = f"auto_ros2::native::{name.lower()}_data(id, &{parent}, &{data})"
    return f"""let id = auto_ros2::layout::Owner {{ id: 1, generation: 1 }};
            {check}.map_err(|e| {{
                eprintln!("{key}.{path}: {{e:?}}");
                match e {{
                    auto_ros2::layout::Error::Budget => Failure::ResourceLimit,
                    _ => Failure::InvalidLayout
                }}
            }})?;"""


def allocate(ty, key, f):
    path = f["name"]
    if f["shape"] == "fixed":
        guard = f"len != {f['size']}"
        extra, init = "0", "|_, _| {}"
    else:
        guard = f'len < 0 || len > {f["size"] or 67108864}'
        extra = f"len as usize * std::mem::size_of::<{schema.SCALAR[f['type']]}>()"
        seq = ("Sequence" if not f["size"] else "BoundedSequence")
        init = f"|m,n| m.{path} = rclrs::rosidl_runtime_rs::{seq}::new(n)"
    return (f'if {guard} {{ return -34; }}\n    '
            f'payload::create::<{ty}>(node, len, "{key}.{path}", {tag(f)}, {extra}, '
            f'{init}, {access(ty, f)})')


def setter(ty, index, key, f):
    path = f["name"]
    check = validate(key, f, "src." + path)
    return f"""payload::stage::<{ty}>(node, key, owner, {index}, "{key}.{path}",
        |msg,src| {{ let _ = msg; {check} Ok(()) }},
        |msg,src| std::mem::swap(&mut msg.{path}, &mut src.{path}))"""


def getter(ty, key, f, fields):
    # Retained owners copy the entire native record, including sibling views.
    size = " + ".join(f"std::mem::size_of_val(&m.{v['name']}[..])"
                      for v in fields if v["representation"] == "view")
    return f'payload::expose::<{ty}>(node, key, "{key}.{f["name"]}", {tag(f)}, |m| {size}, {access(ty, f)})'


def common(kinds, ffi):
    pair = "node: i32, key: i32"
    rust = ffi("ros_v_len", pair + ", kind: i32", "payload::len(node, key, kind)")
    rust += ffi("ros_v_release", pair, "payload::release(node, key, None)")
    rust += ffi("ros_v_drop", pair + ", kind: i32, len: u64", "payload::release(node,key,Some((kind,len)))")
    rust += ffi("ros_v_retain", pair + ", mode: i32", "payload::retain(node, key, mode)")
    rust += ffi("ros_v_write", pair + ", start: i32, data: &[i32]",
                "payload::write_block(node, key, start, data)")
    rust += ffi("ros_v_read", pair + ", start: i32, dst: &mut [i32]",
                "payload::read_block(node, key, start, dst)")
    rust += ffi("ros_v_copies", "node: i32",
                "code(with(node, |s| Ok(s.payload.copies.load(Acquire) as i32)))")
    rust += ffi("ros_v_same", pair + ", other: i32", "payload::same(node, key, other)")
    rust += ffi("ros_v_retention", "node: i32, enabled: i32",
                "code(with(node, |s| {s.retain_enabled=enabled!=0;Ok(0)}))")
    for stat in ("copied_bytes", "encodes", "encoded_bytes"):
        rust += ffi("ros_v_" + stat, "node: i32",
                    f"code(with(node, |s| Ok(s.payload.{stat}.load(Acquire) as i32)))")
    if "Image" in kinds:
        rust += ffi("ros_v_encode_image", pair,
                    """code(payload::inspect(node,key,|m:&ros_env::sensor_msgs::msg::rmw::Image,metrics,account|{
        let _space=account.reserve(m.data.len()+m.encoding.len()+m.header.frame_id.len()+50)?;
        Ok(image_cdr(m,metrics)?.len() as i32)
    }))""")
        rust += ffi("ros_v_row", pair + ", y: i32, dst: &mut [i32]", """
    code(payload::inspect(node,key,|m,_,_|{
        let id=auto_ros2::layout::Owner{id:key as u64,generation:node as u64};
        let view=auto_ros2::native::image(id,m).map_err(|_|Failure::InvalidLayout)?;
        let row=view.row(id,y as usize).map_err(|_|Failure::InvalidLayout)?;
        if row.len()!=dst.len(){return Err(Failure::InvalidLayout)}
        for (x,y) in dst.iter_mut().zip(row){*x=i32::from(*y);}
        Ok(0)
    }))""")
    if "Cloud" in kinds:
        rust += ffi("ros_v_column", pair + ", name: &str, dst: &mut [f64]", """
    code(payload::inspect(node,key,|m,_,_|{
        let id=auto_ros2::layout::Owner{id:key as u64,generation:node as u64};
        let view=auto_ros2::native::cloud(id,m).map_err(|_|Failure::InvalidLayout)?;
        view.column(id,name,0,0..view.shape().height,dst).map_err(|_|Failure::InvalidLayout)?;
        Ok(0)
    }))""")
    rust += "#[allow(dead_code)]\nmod meter;\n"
    rust += ffi("ros_v_reset", "node: i32", "code(with(node,|_|{meter::reset();Ok(0)}))")
    for stat in ("allocs", "large", "bytes"):
        rust += ffi("ros_v_" + stat, "node: i32",
                    f"code(with(node,|_|Ok(meter::{stat.upper()}.load(Acquire) as i32)))")
    auto = ""
    for name in sorted(kinds):
        ty = "Ros" + name + "View"
        op = "ros_" + name.lower()
        auto += f"""fn {op}_view(node int, key int) {ty} {{
    if key < 1 {{ return {ty}(0u64, node.as(u64), 0u64, 0u64) }}
    let length = ros_v_len(node, key, {KINDS[name]})
    return {ty}(key.as(u64), node.as(u64), 0u64, length.as(u64))
}}
fn {op}_valid(v {ty}) int {{
    if v.offset != 0u64 || v.owner > 2147483647u64 || v.generation > 2147483647u64 {{ return -12 }}
    let length = ros_v_len(v.generation.as(int), v.owner.as(int), {KINDS[name]})
    if length < 0 {{ return length }}
    if length.as(u64) != v.length {{ return -74 }}
    return 0
}}
fn {op}_retain(v {ty}, mode int) int {{
    let rc = {op}_valid(v)
    if rc != 0 {{ return rc }}
    return ros_v_retain(v.generation.as(int), v.owner.as(int), mode)
}}
fn {op}_release(v {ty}) int {{
    if v.offset != 0u64 || v.owner > 2147483647u64 || v.generation > 2147483647u64 {{ return -12 }}
    return ros_v_drop(v.generation.as(int), v.owner.as(int), {KINDS[name]}, v.length)
}}
"""
    return auto, rust


def adapters(records, record, alias, role, slot, leaves, native, ffi, pair):
    auto, rust, kinds, methods = "", "", set(), []
    for part, spec in record["parts"].items():
        writing = ((role == "publisher") or (role == "client" and part in ("Request", "Goal"))
                   or (role == "server" and part in ("Response", "Feedback", "Result")))
        key = record["key"]
        ty = native(record)
        if part:
            key += "." + part
            ty += "_" + part
        for i, f in enumerate(leaves(records, spec, owner=record["key"])):
            if f["representation"] != "view":
                continue
            kinds.add(kind(f))
            if not writing:
                continue
            method = "new_" + (part.lower() + "_" if part else "") + f["name"].replace(".", "_")
            methods.append(method)
            op = f"ros_v{slot}_{part.lower() or 'msg'}_new{i}"
            rust += ffi(op, "node: i32, len: i32", allocate(ty, key, f))
            auto += f"""fn {alias}_{method}(node int, len int) int {{
    return {op}(node, len)
}}
"""
    if role == "publisher" and kinds:
        op = f"ros_v{slot}_forward"
        methods.append("forward")
        rust += ffi(op, pair + ", owner: i32",
                    f"payload::forward::<{ty}>(node, key, owner)")
        auto += f"""fn {alias}_forward(ep {alias}_publisher_Endpoint, owner int) int {{
    return {op}(ep.node, ep.key, owner)
}}
"""
    return auto, rust, kinds, methods
