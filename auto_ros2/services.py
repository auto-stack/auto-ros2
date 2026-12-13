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
    result = alias + "_Response"
    blank = msg + "_Response_default()"
    measure, args, reads, getters = topics.reader(
        records, key + ".Response", msg + "_Response", res, op, ty + "_Response", result, blank)
    rust = ffi(op + "_start", PAIR, f"start::<{ty}_Request, services::Client<{ty}>>(node, key)")
    rust += ffi(op + "_submit", PAIR + ", target: i32, ms: i32",
                f"services::submit::<{ty}>(node, key, target, {n}, ms, {measure})")
    rust += ffi(op + "_wait", PAIR + ", pending: i32",
                f"event(Completion::Record(node), ctx, port, move || services::wait::<{ty}>(node, key, pending))",
                None)
    auto = endpoint(alias, "client", slot) + f"""type {result} {{ status int; value {msg}_Response }}
type {alias}_Pending {{ node int; endpoint int; key int }}
fn {alias}_submit(ep {ep}, msg {msg}_Request, ms int) int {{
{writes}    return {op}_submit(ep.node, draft, ep.key, ms)
}}
fn {alias}_begin(ep {ep}, msg {msg}_Request, ms int) {alias}_Pending {{
    let request = {alias}_submit(ep, msg, ms)
    return {alias}_Pending(ep.node, ep.key, request)
}}
fn {alias}_wait(ep {ep}, pending {alias}_Pending) {result} {{
    if pending.node != ep.node || pending.endpoint != ep.key {{ return {result}(-12, {blank}) }}
    if pending.key < 1 {{ return {result}(pending.key, {blank}) }}
    let ticket = {op}_wait(ep.node, ep.key, pending.key).wait
{topics.decode(op, result, blank)}{reads}    let msg = {args}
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
