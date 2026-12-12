#[path = "shim.rs"]
mod probe;
fn main() {
    let host = ace_av_core::foreign_exec::ForeignStubTable::new(1);
    let ports = host.completion_ports();
    let key = ports.register_event("controlled");
    assert_eq!(probe::probe_wait(host.event_host_ctx(), key, 1), 0);
    assert!(ports.cancel(key));
    probe::release_gate();
    let start = std::time::Instant::now();
    while probe::probe_drops(0) == 0 {
        assert!(start.elapsed().as_secs() < 2);
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    assert_eq!(probe::probe_drops(0), 1);
    assert!(ports.take_event(key).is_none());
}
