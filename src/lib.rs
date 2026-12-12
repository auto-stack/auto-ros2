//! Checked typed access to borrowed native ROS messages.
pub mod frame;
pub mod layout;
#[cfg(feature = "sensors")]
pub mod native;
pub mod session;
