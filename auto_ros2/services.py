"""Generate typed service roles over ordinary record transactions."""
from . import schema, topics
from .topics import PAIR, ffi


def endpoint(alias, role, slot):
    name = alias + "_" + role
    return f"""type {name}_Endpoint {{ node int; key int }}
fn {name}(node int, path Str) {name}_Endpoint {{
    let k = ros_bind(node, path, {slot}, 1)
    return {name}_Endpoint(node, k)
}}
"""


def client(alias, slot, record, records):
    ty = topics.native(record)
    key = record["key"]
    msg = schema.auto_name(key)
    req, res = record["parts"]["Request"], record["parts"]["Response"]
    op, ep = f"ros_c{slot}", alias + "_client_Endpoint"
    n = len(list(topics.leaves(records, req)))
    writes, setters = topics.writer(records, key + ".Request", req, op, ty + "_Request")
    result = alias + "_Answer"
    blank = msg + "_Response_default()"
    measure, args, reads, getters = topics.reader(
        records, key + ".Response", msg + "_Response", res, op, ty + "_Response", result, blank)
    rust = ffi(op + "_start", PAIR, f"start::<{ty}_Request, services::Client<{ty}>>(node, key)")
    rust += ffi(op + "_submit", PAIR + ", target: i32, ms: i32",
                f"services::submit::<{ty}>(node, key, target, {n}, ms, {measure})")
    rust += ffi(op + "_wait", PAIR + ", pending: i32",
                f"services::wait::<{ty}>(ctx, port, node, key, pending)",
                None)
    auto = endpoint(alias, "client", slot) + f"""type {result} {{ status int; value {msg}_Response }}
type {alias}_Pending {{ node int; endpoint int; key int }}
fn {alias}_submit(ep {ep}, msg {msg}_Request, ms int) int {{
{writes}    let submitted = {op}_submit(ep.node, draft, ep.key, ms)
    if submitted < 1 {{
        let freed = ros_release(ep.node, draft)
    }}
    return submitted
}}
fn {alias}_begin(ep {ep}, msg {msg}_Request, ms int) {alias}_Pending {{
    let request = {alias}_submit(ep, msg, ms)
    return {alias}_Pending(ep.node, ep.key, request)
}}
fn {alias}_wait(ep {ep}, pending {alias}_Pending) {result} {{
    if pending.node != ep.node || pending.endpoint != ep.key {{ return {result}(-12, {blank}) }}
    if pending.key < 1 {{ return {result}(pending.key, {blank}) }}
    let ticket = {op}_wait(ep.node, ep.key, pending.key).wait
{topics.decode(result, blank)}{reads}    let msg = {args}
    let status = {op}_check(ep.node, key)
    view_close(ticket)
    if status != 0 {{ return {result}(status, {blank}) }}
    return {result}(0, msg)
}}
fn {alias}_call(ep {ep}, msg {msg}_Request, ms int) {result} {{
    let pending = {alias}_begin(ep, msg, ms)
    return {alias}_wait(ep, pending)
}}
"""
    return f"services::client::<{ty}>(s, name)", auto, rust + setters + getters

def server(alias, slot, record, records):
    ty = topics.native(record)
    key = record["key"]
    msg = schema.auto_name(key)
    req, res = record["parts"]["Request"], record["parts"]["Response"]
    op, ep = f"ros_h{slot}", alias + "_server_Endpoint"
    n = len(list(topics.leaves(records, res)))
    writes, setters = topics.writer(records, key + ".Response", res, op, ty + "_Response")
    result, right = alias + "_Incoming", alias + "_Right"
    blank = f"{msg}_Request_default(), {right}(0, 0, 0)"
    measure, args, reads, getters = topics.reader(
        records, key + ".Request", msg + "_Request", req, op, ty + "_Request", result, blank)
    rust = ffi(op + "_wait", PAIR + ", ms: i32",
               f"event(Completion::Record(node), ctx, port, move || services::take::<{ty}>(node, key, ms))",
               None)
    rust += ffi(op + "_abandon", PAIR + ", right: i32",
                f"services::abandon::<{ty}>(node, key, right)")
    rust += ffi(op + "_claim", PAIR + ", target: i32",
                f"services::claim::<{ty}>(node, key, target)")
    rust += ffi(op + "_start", PAIR, f"start::<{ty}_Response, services::Host<{ty}>>(node, key)")
    rust += ffi(op + "_send", PAIR + ", target: i32, right: i32",
                f"services::respond::<{ty}>(node, key, target, right, {n})")
    auto = endpoint(alias, "server", slot) + f"""type {right} {{ node int; endpoint int; key int }}
type {result} {{ status int; value {msg}_Request; right {right} }}
fn {alias}_take(ep {ep}, ms int) {result} {{
    let ticket = {op}_wait(ep.node, ep.key, ms).wait
{topics.decode(result, blank)}{reads}    let msg = {args}
    let status = {op}_check(ep.node, key)
    if status != 0 {{
        view_close(ticket)
        return {result}(status, {blank})
    }}
    let key2 = {op}_claim(ep.node, key, ep.key)
    view_close(ticket)
    if key2 < 1 {{ return {result}(key2, {blank}) }}
    return {result}(0, msg, {right}(ep.node, ep.key, key2))
}}
fn {alias}_abandon(right {right}) int {{
    return {op}_abandon(right.node, right.endpoint, right.key)
}}
fn {alias}_reply(ep {ep}, right {right}, msg {msg}_Response) int {{
    if right.node != ep.node || right.endpoint != ep.key {{ return -12 }}
{writes}    let sent = {op}_send(ep.node, draft, ep.key, right.key)
    if sent != 0 {{
        let freed = ros_release(ep.node, draft)
    }}
    return sent
}}
"""
    return f"services::serve::<{ty}>(s, name, {measure})", auto, rust + setters + getters
