
#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "g1_animation_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_Goal() -> *const std::ffi::c_void;
}

#[link(name = "g1_animation_interfaces__rosidl_generator_c")]
extern "C" {
    fn g1_animation_interfaces__action__Animate_Goal__init(msg: *mut Animate_Goal) -> bool;
    fn g1_animation_interfaces__action__Animate_Goal__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Animate_Goal>, size: usize) -> bool;
    fn g1_animation_interfaces__action__Animate_Goal__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Animate_Goal>);
    fn g1_animation_interfaces__action__Animate_Goal__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Animate_Goal>, out_seq: *mut rosidl_runtime_rs::Sequence<Animate_Goal>) -> bool;
}

// Corresponds to g1_animation_interfaces__action__Animate_Goal
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Animate_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub name: rosidl_runtime_rs::String,

    /// playback speed multiplier, 0 -> 1.0
    pub speed: f32,

    /// seconds; only used by looping animations (talking, laughing, crying, angry), 0 -> default
    pub duration: f32,

}



impl Default for Animate_Goal {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !g1_animation_interfaces__action__Animate_Goal__init(&mut msg as *mut _) {
        panic!("Call to g1_animation_interfaces__action__Animate_Goal__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Animate_Goal {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_Goal__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_Goal__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_Goal__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Animate_Goal {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Animate_Goal where Self: Sized {
  const TYPE_NAME: &'static str = "g1_animation_interfaces/action/Animate_Goal";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_Goal() }
  }
}


#[link(name = "g1_animation_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_Result() -> *const std::ffi::c_void;
}

#[link(name = "g1_animation_interfaces__rosidl_generator_c")]
extern "C" {
    fn g1_animation_interfaces__action__Animate_Result__init(msg: *mut Animate_Result) -> bool;
    fn g1_animation_interfaces__action__Animate_Result__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Animate_Result>, size: usize) -> bool;
    fn g1_animation_interfaces__action__Animate_Result__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Animate_Result>);
    fn g1_animation_interfaces__action__Animate_Result__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Animate_Result>, out_seq: *mut rosidl_runtime_rs::Sequence<Animate_Result>) -> bool;
}

// Corresponds to g1_animation_interfaces__action__Animate_Result
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Animate_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub success: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub message: rosidl_runtime_rs::String,

}



impl Default for Animate_Result {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !g1_animation_interfaces__action__Animate_Result__init(&mut msg as *mut _) {
        panic!("Call to g1_animation_interfaces__action__Animate_Result__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Animate_Result {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_Result__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_Result__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_Result__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Animate_Result {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Animate_Result where Self: Sized {
  const TYPE_NAME: &'static str = "g1_animation_interfaces/action/Animate_Result";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_Result() }
  }
}


#[link(name = "g1_animation_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_Feedback() -> *const std::ffi::c_void;
}

#[link(name = "g1_animation_interfaces__rosidl_generator_c")]
extern "C" {
    fn g1_animation_interfaces__action__Animate_Feedback__init(msg: *mut Animate_Feedback) -> bool;
    fn g1_animation_interfaces__action__Animate_Feedback__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Animate_Feedback>, size: usize) -> bool;
    fn g1_animation_interfaces__action__Animate_Feedback__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Animate_Feedback>);
    fn g1_animation_interfaces__action__Animate_Feedback__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Animate_Feedback>, out_seq: *mut rosidl_runtime_rs::Sequence<Animate_Feedback>) -> bool;
}

// Corresponds to g1_animation_interfaces__action__Animate_Feedback
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Animate_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub name: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub progress: f32,

}



impl Default for Animate_Feedback {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !g1_animation_interfaces__action__Animate_Feedback__init(&mut msg as *mut _) {
        panic!("Call to g1_animation_interfaces__action__Animate_Feedback__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Animate_Feedback {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_Feedback__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_Feedback__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_Feedback__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Animate_Feedback {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Animate_Feedback where Self: Sized {
  const TYPE_NAME: &'static str = "g1_animation_interfaces/action/Animate_Feedback";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_Feedback() }
  }
}


#[link(name = "g1_animation_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_FeedbackMessage() -> *const std::ffi::c_void;
}

#[link(name = "g1_animation_interfaces__rosidl_generator_c")]
extern "C" {
    fn g1_animation_interfaces__action__Animate_FeedbackMessage__init(msg: *mut Animate_FeedbackMessage) -> bool;
    fn g1_animation_interfaces__action__Animate_FeedbackMessage__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Animate_FeedbackMessage>, size: usize) -> bool;
    fn g1_animation_interfaces__action__Animate_FeedbackMessage__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Animate_FeedbackMessage>);
    fn g1_animation_interfaces__action__Animate_FeedbackMessage__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Animate_FeedbackMessage>, out_seq: *mut rosidl_runtime_rs::Sequence<Animate_FeedbackMessage>) -> bool;
}

// Corresponds to g1_animation_interfaces__action__Animate_FeedbackMessage
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Animate_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::super::action::rmw::Animate_Feedback,

}



impl Default for Animate_FeedbackMessage {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !g1_animation_interfaces__action__Animate_FeedbackMessage__init(&mut msg as *mut _) {
        panic!("Call to g1_animation_interfaces__action__Animate_FeedbackMessage__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Animate_FeedbackMessage {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_FeedbackMessage__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_FeedbackMessage__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_FeedbackMessage__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Animate_FeedbackMessage {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Animate_FeedbackMessage where Self: Sized {
  const TYPE_NAME: &'static str = "g1_animation_interfaces/action/Animate_FeedbackMessage";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_FeedbackMessage() }
  }
}




#[link(name = "g1_animation_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_SendGoal_Request() -> *const std::ffi::c_void;
}

#[link(name = "g1_animation_interfaces__rosidl_generator_c")]
extern "C" {
    fn g1_animation_interfaces__action__Animate_SendGoal_Request__init(msg: *mut Animate_SendGoal_Request) -> bool;
    fn g1_animation_interfaces__action__Animate_SendGoal_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Animate_SendGoal_Request>, size: usize) -> bool;
    fn g1_animation_interfaces__action__Animate_SendGoal_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Animate_SendGoal_Request>);
    fn g1_animation_interfaces__action__Animate_SendGoal_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Animate_SendGoal_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<Animate_SendGoal_Request>) -> bool;
}

// Corresponds to g1_animation_interfaces__action__Animate_SendGoal_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Animate_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::super::action::rmw::Animate_Goal,

}



impl Default for Animate_SendGoal_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !g1_animation_interfaces__action__Animate_SendGoal_Request__init(&mut msg as *mut _) {
        panic!("Call to g1_animation_interfaces__action__Animate_SendGoal_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Animate_SendGoal_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_SendGoal_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_SendGoal_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_SendGoal_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Animate_SendGoal_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Animate_SendGoal_Request where Self: Sized {
  const TYPE_NAME: &'static str = "g1_animation_interfaces/action/Animate_SendGoal_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_SendGoal_Request() }
  }
}


#[link(name = "g1_animation_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_SendGoal_Response() -> *const std::ffi::c_void;
}

#[link(name = "g1_animation_interfaces__rosidl_generator_c")]
extern "C" {
    fn g1_animation_interfaces__action__Animate_SendGoal_Response__init(msg: *mut Animate_SendGoal_Response) -> bool;
    fn g1_animation_interfaces__action__Animate_SendGoal_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Animate_SendGoal_Response>, size: usize) -> bool;
    fn g1_animation_interfaces__action__Animate_SendGoal_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Animate_SendGoal_Response>);
    fn g1_animation_interfaces__action__Animate_SendGoal_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Animate_SendGoal_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<Animate_SendGoal_Response>) -> bool;
}

// Corresponds to g1_animation_interfaces__action__Animate_SendGoal_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Animate_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::rmw::Time,

}



impl Default for Animate_SendGoal_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !g1_animation_interfaces__action__Animate_SendGoal_Response__init(&mut msg as *mut _) {
        panic!("Call to g1_animation_interfaces__action__Animate_SendGoal_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Animate_SendGoal_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_SendGoal_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_SendGoal_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_SendGoal_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Animate_SendGoal_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Animate_SendGoal_Response where Self: Sized {
  const TYPE_NAME: &'static str = "g1_animation_interfaces/action/Animate_SendGoal_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_SendGoal_Response() }
  }
}


#[link(name = "g1_animation_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_GetResult_Request() -> *const std::ffi::c_void;
}

#[link(name = "g1_animation_interfaces__rosidl_generator_c")]
extern "C" {
    fn g1_animation_interfaces__action__Animate_GetResult_Request__init(msg: *mut Animate_GetResult_Request) -> bool;
    fn g1_animation_interfaces__action__Animate_GetResult_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Animate_GetResult_Request>, size: usize) -> bool;
    fn g1_animation_interfaces__action__Animate_GetResult_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Animate_GetResult_Request>);
    fn g1_animation_interfaces__action__Animate_GetResult_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Animate_GetResult_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<Animate_GetResult_Request>) -> bool;
}

// Corresponds to g1_animation_interfaces__action__Animate_GetResult_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Animate_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,

}



impl Default for Animate_GetResult_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !g1_animation_interfaces__action__Animate_GetResult_Request__init(&mut msg as *mut _) {
        panic!("Call to g1_animation_interfaces__action__Animate_GetResult_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Animate_GetResult_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_GetResult_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_GetResult_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_GetResult_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Animate_GetResult_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Animate_GetResult_Request where Self: Sized {
  const TYPE_NAME: &'static str = "g1_animation_interfaces/action/Animate_GetResult_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_GetResult_Request() }
  }
}


#[link(name = "g1_animation_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_GetResult_Response() -> *const std::ffi::c_void;
}

#[link(name = "g1_animation_interfaces__rosidl_generator_c")]
extern "C" {
    fn g1_animation_interfaces__action__Animate_GetResult_Response__init(msg: *mut Animate_GetResult_Response) -> bool;
    fn g1_animation_interfaces__action__Animate_GetResult_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Animate_GetResult_Response>, size: usize) -> bool;
    fn g1_animation_interfaces__action__Animate_GetResult_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Animate_GetResult_Response>);
    fn g1_animation_interfaces__action__Animate_GetResult_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Animate_GetResult_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<Animate_GetResult_Response>) -> bool;
}

// Corresponds to g1_animation_interfaces__action__Animate_GetResult_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Animate_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::super::action::rmw::Animate_Result,

}



impl Default for Animate_GetResult_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !g1_animation_interfaces__action__Animate_GetResult_Response__init(&mut msg as *mut _) {
        panic!("Call to g1_animation_interfaces__action__Animate_GetResult_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Animate_GetResult_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_GetResult_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_GetResult_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { g1_animation_interfaces__action__Animate_GetResult_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Animate_GetResult_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Animate_GetResult_Response where Self: Sized {
  const TYPE_NAME: &'static str = "g1_animation_interfaces/action/Animate_GetResult_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__g1_animation_interfaces__action__Animate_GetResult_Response() }
  }
}






#[link(name = "g1_animation_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__g1_animation_interfaces__action__Animate_SendGoal() -> *const std::ffi::c_void;
}

// Corresponds to g1_animation_interfaces__action__Animate_SendGoal
#[allow(missing_docs, non_camel_case_types)]
pub struct Animate_SendGoal;

impl rosidl_runtime_rs::Service for Animate_SendGoal {
    type Request = Animate_SendGoal_Request;
    type Response = Animate_SendGoal_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__g1_animation_interfaces__action__Animate_SendGoal() }
    }
}




#[link(name = "g1_animation_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__g1_animation_interfaces__action__Animate_GetResult() -> *const std::ffi::c_void;
}

// Corresponds to g1_animation_interfaces__action__Animate_GetResult
#[allow(missing_docs, non_camel_case_types)]
pub struct Animate_GetResult;

impl rosidl_runtime_rs::Service for Animate_GetResult {
    type Request = Animate_GetResult_Request;
    type Response = Animate_GetResult_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__g1_animation_interfaces__action__Animate_GetResult() }
    }
}


