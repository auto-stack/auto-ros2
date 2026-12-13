//! Native action state transitions on the executor thread.
use async_std::channel::{Receiver, Sender};
use rclrs::{ActionIDL, BeginAcceptedGoal, TerminatedGoal};
use std::sync::{
    atomic::{AtomicBool, Ordering::Release},
    Arc,
};
// One outstanding goal per server. Only the native callback holds and
// transitions the rclrs goal. Business tasks exchange bounded commands.
pub enum Command<A: ActionIDL> {
    Decide(bool),
    Feedback(A::Feedback),
    Finish(i32, A::Result),
}
pub type Exchange<A> = (Command<A>, Sender<i32>);
pub struct Admission(pub Arc<AtomicBool>);
impl Drop for Admission {
    fn drop(&mut self) {
        self.0.store(false, Release);
    }
}
pub async fn run<A: ActionIDL>(
    req: rclrs::RequestedGoal<A>,
    rx: Receiver<Exchange<A>>,
    flag: Arc<AtomicBool>,
    _busy: Admission,
) -> TerminatedGoal {
    let Ok((Command::Decide(accept), ack)) = rx.recv().await else {
        return req.reject();
    };
    if !accept {
        let end = req.reject();
        let _ = ack.try_send(0);
        return end;
    }
    let first = req.accept().begin();
    let _ = ack.try_send(0);
    let c = match first {
        BeginAcceptedGoal::Cancel(c) => c,
        BeginAcceptedGoal::Execute(g) => loop {
            match g.unless_cancel_requested(rx.recv()).await {
                Err(()) => break g.begin_cancelling(),
                Ok(Err(_)) => return g.aborted_with(Default::default()),
                Ok(Ok((cmd, ack))) => {
                    let status = match cmd {
                        Command::Feedback(v) => {
                            g.publish_feedback(v);
                            0
                        }
                        Command::Finish(4, v) => {
                            let end = g.succeeded_with(v);
                            let _ = ack.try_send(0);
                            return end;
                        }
                        Command::Finish(6, v) => {
                            let end = g.aborted_with(v);
                            let _ = ack.try_send(0);
                            return end;
                        }
                        _ => -12,
                    };
                    let _ = ack.try_send(status);
                }
            }
        },
    };
    flag.store(true, Release);
    while let Ok((cmd, ack)) = rx.recv().await {
        if let Command::Finish(5, v) = cmd {
            let end = c.cancelled_with(v);
            let _ = ack.try_send(0);
            return end;
        }
        let _ = ack.try_send(-12);
    }
    c.aborted_with(Default::default())
}
