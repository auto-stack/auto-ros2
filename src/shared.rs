//! Actions with payload fields retain the native record across rclrs' Arc and
//! Shared clones. The upstream action still owns all protocol envelopes.
use rclrs::rosidl_runtime_rs::*;
use std::{borrow::Cow, marker::PhantomData, sync::Arc};

#[derive(Default, Clone, Debug)]
pub struct Shared<M: RmwMessage>(pub Arc<M>);

impl<M: RmwMessage> Message for Shared<M> {
    type RmwMsg = M;
    fn from_rmw_message(msg: M) -> Self {
        Self(Arc::new(msg))
    }
    fn into_rmw_message(msg: Cow<'_, Self>) -> Cow<'_, M> {
        match msg {
            Cow::Borrowed(m) => Cow::Borrowed(m.0.as_ref()),
            // The executor moves the outgoing value. Retained native readers
            // use the inner Arc directly and never call into_rmw_message.
            Cow::Owned(m) => Cow::Owned(Arc::unwrap_or_clone(m.0)),
        }
    }
}
pub struct Native<A: Action>(PhantomData<fn() -> A>);
impl<A: Action> Action for Native<A> {
    type Goal = Shared<RmwGoalData<A>>;
    type Result = Shared<RmwResultData<A>>;
    type Feedback = Shared<RmwFeedbackData<A>>;
    type FeedbackMessage = A::FeedbackMessage;
    type SendGoalService = A::SendGoalService;
    type CancelGoalService = A::CancelGoalService;
    type GetResultService = A::GetResultService;
    fn get_type_support() -> *const std::ffi::c_void {
        A::get_type_support()
    }
    fn create_goal_request(id: &[u8; 16], goal: RmwGoalData<Self>) -> RmwGoalRequest<Self> {
        A::create_goal_request(id, goal)
    }
    fn split_goal_request(req: RmwGoalRequest<Self>) -> ([u8; 16], RmwGoalData<Self>) {
        A::split_goal_request(req)
    }
    fn create_goal_response(ok: bool, stamp: (i32, u32)) -> RmwGoalResponse<Self> {
        A::create_goal_response(ok, stamp)
    }
    fn get_goal_response_accepted(r: &RmwGoalResponse<Self>) -> bool {
        A::get_goal_response_accepted(r)
    }
    fn get_goal_response_stamp(r: &RmwGoalResponse<Self>) -> (i32, u32) {
        A::get_goal_response_stamp(r)
    }
    fn create_feedback_message(
        id: &[u8; 16],
        m: RmwFeedbackData<Self>,
    ) -> RmwFeedbackMessage<Self> {
        A::create_feedback_message(id, m)
    }
    fn split_feedback_message(m: RmwFeedbackMessage<Self>) -> ([u8; 16], RmwFeedbackData<Self>) {
        A::split_feedback_message(m)
    }
    fn create_result_request(id: &[u8; 16]) -> RmwResultRequest<Self> {
        A::create_result_request(id)
    }
    fn get_result_request_uuid(r: &RmwResultRequest<Self>) -> &[u8; 16] {
        A::get_result_request_uuid(r)
    }
    fn create_result_response(status: i8, r: RmwResultData<Self>) -> RmwResultResponse<Self> {
        A::create_result_response(status, r)
    }
    fn split_result_response(r: RmwResultResponse<Self>) -> (i8, RmwResultData<Self>) {
        A::split_result_response(r)
    }
}

pub fn packet<M: Message>(msg: M) -> Arc<M::RmwMsg> {
    if let Some(shared) = (&msg as &dyn std::any::Any).downcast_ref::<Shared<M::RmwMsg>>() {
        shared.0.clone()
    } else {
        Arc::new(M::into_rmw_message(Cow::Owned(msg)).into_owned())
    }
}
