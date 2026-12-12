"""Generate the two traversals of one collection from the same field tree.

Each repeated node contributes offsets. Its leaves contribute typed columns.
Nested offsets index the flattened parent order, including empty parents.
"""
from . import schema


def join(lines):
    return "\n".join(lines) + "\n"


def copy_loop(index, end, push, large=True):
    """Hoist the count and amortize interpreter loop control per eight pushes."""
    if not large:
        return f"""        for ({index} < {end}) {{
            {push.format(at=index)}
            {index} = {index} + 1
        }}"""
    stop = "stop" + index
    body = "\n".join("            " + push.format(at=index + (" + " + str(j) if j else ""))
                     for j in range(8))
    return f"""        let {stop} = {end}
        for ({index} + 8 <= {stop}) {{
{body}
            {index} = {index} + 8
        }}
        for ({index} < {stop}) {{
            {push.format(at=index)}
            {index} = {index} + 1
        }}"""


def limits(f):
    return str(f["shape"] == "fixed").lower(), f["size"] or 65536


class Collection:
    def __init__(self, records, key, f, index):
        self.preflight = []
        self.text = set()
        self.small = set()
        self.records, self.index = records, index
        self.columns, self.validate, self.initial = [], [], []
        self.pack, self.fill, self.unpack, self.measure = [], [], [], []
        name = f["name"]
        self.result = self.visit(f, f"{key}.{name}", "msg." + name,
                                 "msg." + name, f"std::iter::once(&msg.{name})", "1", "0")

    def column(self, rust, path, it, offsets=False):
        n = len(self.columns)
        var = f"c{self.index}_{n}"
        auto = "int" if rust == "i32" else rust
        self.columns.append((var, rust, auto, path, it))
        self.initial.append(f"    var {var} = List<{auto}>.new()")
        if offsets:
            self.initial.append(f"    {var}.push(0)")
        return var, n

    def owns_text(self, typ):
        if typ in schema.SCALAR:
            return typ == "string"
        return any(f["shape"] == "value" and self.owns_text(f["type"])
                   for f in self.records[typ]["parts"][""]["fields"])

    def visit(self, f, path, src, dest, it, parents, parent, check=None):
        if check is None:
            check = src
        typ = f["type"]
        if f["shape"] != "value":
            exact, limit = limits(f)
            name, n = self.column("i32", path, f"columns::boundaries({it}.map(|v| v.len()))", True)
            if parents == "1":
                self.small.add(name)
            i, size, result = "i" + name, "n" + name, "a" + name
            self.validate += [
                f'let {name} = cols.get::<i32>("{path}", {n}, None)?;',
                f'let {size} = columns::offsets("{path}", {name}, {parents}, {exact}, {limit}, Some(used))?;',
                f'let mut {name} = columns::lengths({name});']
            # Check cumulative sizes before temporarily extracting any owned
            # values. List handles may be shared with the caller in AV.
            self.preflight += [
                f"    let pre{size} = {check}.len()",
                f"    if pre{size} > 65536 - used {{ return {name}_limit(ep.node, pre{size}, used) }}",
                f"    used = used + pre{size}"]
            split = len(self.preflight)
            # Bind once: repeating a path through a parent list in each
            # element expression retains deep aggregate temporaries in AV.
            self.pack.append(f"    var local{name} = {src}")
            src = "local" + name
            self.pack += [
                f"    let {size} = {src}.len()",
                f"    {name}.push({name}.get({name}.len() - 1) + {size})",
                f"    var {i} = 0", f"    for ({i} < {size}) {{"]
            item = f"{src}.get({i})"
            atype = schema.AUTO.get(typ, schema.auto_name(typ))
            owned = self.owns_text(typ)
            if owned:
                # A whole owned element cannot escape a List.get view.
                # Pop from the end and restore in order, in linear time.
                self.pack[-2:-2] = [
                    f"    var tmp{name} = List<{atype}>.new()",
                    f"    for (local{name}.len() > 0) {{",
                    f"        let tail{name} = local{name}.remove(local{name}.len() - 1)",
                    f"        tmp{name}.push(tail{name}.move)",
                    "    }"]
                self.pack.append(f"        let v{name} = tmp{name}.remove(tmp{name}.len() - 1)")
                item = "v" + name
            self.unpack += [f"    var {result} = List<{atype}>.new()",
                            f"    var {i} = {name}.get({parent})",
                            f"    for ({i} < {name}.get({parent} + 1)) {{"]
            self.measure.append(f'columns::count("{path}", {dest}.len(), {exact}, {limit}, &mut used)?;')
            self.fill.append(f'let len = {name}.next().ok_or(Failure::InvalidLayout)?;')
            if f["shape"] == "sequence":
                self.measure.append(f'size = size.checked_add(std::mem::size_of_val(&{dest}[..])).ok_or(Failure::ResourceLimit)?;')
                self.fill.append(f'columns::resize(&mut {dest}, len, hold, "{path}")?;')
            else:
                self.fill.append(f'if {dest}.len() != len {{ return Err(Failure::InvalidLayout); }}')
            first = len(self.columns)
            pos = f"p{name}"
            loop = f"for {pos} in 0..{dest}.len() {{"
            self.measure.append(loop)
            self.fill.append(loop)
            m = len(self.measure)
            expr = self.visit(dict(f, shape="value"), path + "[]", item, f"{dest}[{pos}]",
                              it + ".flat_map(|v| v.iter())", size, i, f"{check}.get(pre{i})")
            if len(self.preflight) != split:
                self.preflight[split:split] = [
                    f"    var pre{i} = 0", f"    for (pre{i} < pre{size}) {{"]
                self.preflight += [f"        pre{i} = pre{i} + 1", "    }"]
            if owned:
                self.pack.append(f"        local{name}.push(v{name}.move)")
            small = limit <= 8 and parents == "1"
            if small and typ in schema.SCALAR and typ != "string":
                self.small.add(self.columns[first][0])
            if not small and typ in schema.SCALAR and schema.SCALAR[typ] in ("i32", "i64", "u32", "u64", "f32", "f64", "bool"):
                push = self.pack.pop().strip()
                self.pack.pop()  # replace the scalar loop
                self.pack.append(copy_loop(i, size, push.replace(f"get({i})", "get({at})")))
                self.unpack.pop()
                self.unpack.append(copy_loop(i, f"{name}.get({parent} + 1)",
                                             f"{result}.push({expr})".replace(f"get({i})", "get({at})")))
                self.fill.append("}")
                self.measure.pop()
                return result
            self.pack += [f"        {i} = {i} + 1", "    }"]
            if typ == "string":
                expr += ".move"
            self.unpack += [f"        {result}.push({expr})", f"        {i} = {i} + 1", "    }"]
            if len(self.measure) == m:
                self.measure.pop()
            else:
                self.measure.append("}")
            self.fill.append("}")
            return result

        if typ not in schema.SCALAR:
            args = []
            for child in self.records[typ]["parts"][""]["fields"]:
                suffix = "." + child["name"]
                args.append(self.visit(child, path + suffix, src + suffix, dest + suffix,
                                       it + f".map(|v| &v{suffix})", parents, parent, check + suffix))
            return f"{schema.auto_name(typ)}({', '.join(args) or '0u8'})"

        scalar = schema.SCALAR[typ]
        if scalar == "Str":
            limit = min(f["bound"] or 65536, 65536)
            text = f'{it}.map(|v| std::str::from_utf8(raw_text(v)).expect("validated text"))'
            offsets, n = self.column("i32", path, f"columns::boundaries({text}.map(|v| v.chars().count()))", True)
            name, data = self.column("i32", path, text + ".flat_map(|s| s.chars().map(|v| v as i32))")
            self.measure += [f'let bytes = raw_text(&{dest});',
                             f'text_check(bytes, {limit}, "{path}")?;',
                             'size = size.checked_add(bytes.len() + 1).ok_or(Failure::ResourceLimit)?;']
            self.validate += [
                f'let {offsets} = cols.get::<i32>("{path}", {n}, None)?;',
                f'let n = columns::offsets("{path}", {offsets}, {parents}, false, {limit}, None)?;',
                f'let mut {offsets} = columns::lengths({offsets});',
                f'let mut {name} = cols.get::<i32>("{path}", {data}, Some(n))?.iter().copied();']
            self.fill += [
                f'let n = {offsets}.next().ok_or(Failure::InvalidLayout)?;',
                f'hold.grow(columns::checked("{path}", n, 8)? + 1)?;',
                f'let text = {name}.by_ref().take(n).map(|c| char::from_u32(c as u32))',
                f'    .collect::<Option<String>>().ok_or_else(|| columns::invalid("{path}", "invalid scalar"))?;',
                f'text_check(text.as_bytes(), {limit}, "{path}")?;',
                f'{dest} = text.as_str().try_into().map_err(|_| Failure::InvalidLayout)?;']
            self.pack += [f"    var j{name} = 0", f"    for (j{name} < {src}.len()) {{",
                          f"        {name}.push({src}.char_at(j{name}).to_codepoint())",
                          f"        j{name} = j{name} + 1", "    }",
                          f"    {offsets}.push({name}.len())"]
            self.unpack += [
                f'    let t{name} = {name}.slice({offsets}.get({parent}), {offsets}.get({parent} + 1)) + ""']
            self.text.add(name)
            return "t" + name

        narrow = scalar in ("u8", "i8", "u16", "i16")
        rust = "i32" if narrow else scalar
        values = it + (".map(|v| i32::from(*v))" if narrow else ".copied()")
        name, n = self.column(rust, path, values)
        self.validate.append(f'let mut {name} = cols.get::<{rust}>("{path}", {n}, Some({parents}))?.iter().copied();')
        rhs = f"{name}.next().ok_or(Failure::InvalidLayout)?"
        if narrow:
            rhs += f'.try_into().map_err(|_| columns::invalid("{path}", "out of range"))?'
        self.fill.append(f"{dest} = {rhs};")
        expr = f"{name}.get({parent})"
        if scalar in ("u16", "i16"):
            src = f"ros_{scalar}({src})"
            shift = " + 32768" if scalar == "i16" else ""
            high = " - 128" if shift else ""
            self.unpack.append(f"    let x{name} = {expr}{shift}")
            expr = f"{schema.AUTO[typ]}((x{name} % 256).as(u8), (x{name} / 256{high}).as({scalar[0]}8))"
        elif narrow:
            src += ".as(int)"
            expr += f".as({scalar})"
        self.pack.append(f"    {name}.push({src})")
        return expr

    def writer(self, op, ty, ffi, pair):
        setter = f"{op}_field{self.index}"
        rust, body = "", ""
        for var, _, _, path, _ in self.columns:
            if f"{var}_limit(" in join(self.preflight):
                rust += ffi(op + "_" + var + "_limit", "node: i32, n: i32, used: i32",
                            f'let _ = node; eprintln!("{path}: cumulative {{used}} + {{n}} > 65536"); -34')
        before = join(self.preflight).replace("return c", f"return {op}_c") + join(self.initial + self.pack)
        for n, (var, lane, auto, path, _) in enumerate(self.columns):
            name = f"{setter}_block{n}"
            rust += ffi(name, pair + f", start: i32, total: i32, data: &[{lane}]",
                        f'block::<{ty}, {lane}>(node, key, {self.index}, {n}, "{path}", start, total, data)')
            copy = copy_loop("k" + var, "end" + var, f"chunk{var}.push({var}.get({{at}}))", var not in self.small)
            body += f"""    var pos{var} = 0
    for (pos{var} == 0 || pos{var} < {var}.len()) {{
        var chunk{var} = List<{auto}>.new()
        var k{var} = pos{var}
        var end{var} = pos{var} + 8192
        if end{var} > {var}.len() {{ end{var} = {var}.len() }}
{copy}
        let rc{var} = {name}(ep.node, draft, pos{var}, {var}.len(), chunk{var})
        if rc{var} != 0 {{
            let free{var} = ros_release(ep.node, draft)
            return rc{var}
        }}
        pos{var} = pos{var} + chunk{var}.len()
        if pos{var} == 0 {{ pos{var} = 1 }}
    }}
"""
        code = join(self.validate + self.fill)
        rust += ffi(setter, pair, f"""finish_columns::<{ty}>(node, key, {self.index}, |msg, cols, hold, used| {{
            let _ = &hold;
            {code}
            Ok(())
        }})""")
        return before, body, f"{setter}(ep.node, draft)", rust

    def reader(self, op, ty, ffi, pair, result, blank):
        body, rust = "", ""
        for n, (var, lane, auto, _, it) in enumerate(self.columns):
            name = f"{op}_get{self.index}_block{n}"
            rust += ffi(name + "_size", pair,
                        f"code(read::<{ty}, _>(node, key, |msg| {it}.count() as i32))")
            if var in self.text:
                rust += ffi(name, pair + ", start: i32",
                            f"read::<{ty}, _>(node, key, |msg| {it}.skip(start as usize).take(16384)"
                            ".filter_map(|v| char::from_u32(v as u32)).collect::<String>()).unwrap_or_default()", "Str")
                body += f"""    let len{var} = {name}_size(ep.node, key)
    var {var} = ""
    for ({var}.len() < len{var}) {{
        let chunk{var} = {name}(ep.node, key, {var}.len())
        if chunk{var}.len() == 0 {{
            view_close(ticket)
            return {result}(-74, {blank})
        }}
        {var} = {var} + chunk{var}
    }}
"""
                continue
            rust += ffi(name, pair + f", start: i32, dst: &mut [{lane}]",
                        f"code(read::<{ty}, _>(node, key, |msg| columns::extract({it}, start, dst)).and_then(|r| r))")
            zero = {"i32": "0", "f32": "0.0f32", "f64": "0.0f64", "bool": "false"}.get(lane, "0" + lane)
            copy = copy_loop("j" + var, "chunk" + var + ".len()", f"{var}.push(chunk{var}.get({{at}}))", var not in self.small)
            fill = copy_loop("k" + var, "end" + var, f"chunk{var}.push({zero})", var not in self.small)
            body += f"""    let len{var} = {name}_size(ep.node, key)
    if len{var} < 0 {{
        view_close(ticket)
        return {result}(len{var}, {blank})
    }}
    var {var} = List<{auto}>.new()
    for ({var}.len() < len{var}) {{
        var chunk{var} = List<{auto}>.new()
        var end{var} = len{var} - {var}.len()
        if end{var} > 8192 {{ end{var} = 8192 }}
        var k{var} = 0
{fill}
        let rc{var} = {name}(ep.node, key, {var}.len(), chunk{var}.mut)
        if rc{var} != 0 {{
            view_close(ticket)
            return {result}(rc{var}, {blank})
        }}
        var j{var} = 0
{copy}
    }}
"""
        return body + join(self.unpack), rust
