async fn respond(tx: Sender<Request>, a: i64, b: i64) -> i64 {
    let (commands, rx) = bounded(1);
    if tx
        .send(Request {
            a,
            b,
            commands,
            accepted: false,
            action: false,
        })
        .await
        .is_ok()
    {
        if let Ok((_, v)) = rx.recv().await {
            return v;
        }
    }
    // No response value exists after shutdown. The executor drops the future.
    std::future::pending().await
}
async fn handle_goal(
    tx: Sender<Request>,
    req: RequestedGoal<MeasureType>,
) -> rclrs::TerminatedGoal {
    let (commands, rx) = bounded(8);
    if tx
        .try_send(Request {
            a: req.goal().count.into(),
            b: 0,
            commands,
            accepted: false,
            action: true,
        })
        .is_err()
    {
        return req.reject();
    }
    if !matches!(rx.recv().await, Ok((1, _))) {
        return req.reject();
    }
    let goal = match req.accept().begin() {
        BeginAcceptedGoal::Execute(g) => g,
        BeginAcceptedGoal::Cancel(c) => return c.cancelled_with(Default::default()),
    };
    loop {
        match goal.unless_cancel_requested(rx.recv()).await {
            Err(()) => return goal.begin_cancelling().cancelled_with(Default::default()),
            Ok(Ok((2, value))) => goal.publish_feedback(Measure_Feedback {
                current: value as i32,
            }),
            Ok(Ok((3, total))) => return goal.succeeded_with(Measure_Result { total }),
            Ok(Ok((4, total))) => return goal.aborted_with(Measure_Result { total }),
            _ => return goal.aborted_with(Default::default()),
        }
    }
}
