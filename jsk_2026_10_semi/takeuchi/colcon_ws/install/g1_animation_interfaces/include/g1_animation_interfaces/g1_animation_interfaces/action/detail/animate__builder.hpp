// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from g1_animation_interfaces:action/Animate.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "g1_animation_interfaces/action/animate.hpp"


#ifndef G1_ANIMATION_INTERFACES__ACTION__DETAIL__ANIMATE__BUILDER_HPP_
#define G1_ANIMATION_INTERFACES__ACTION__DETAIL__ANIMATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "g1_animation_interfaces/action/detail/animate__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace g1_animation_interfaces
{

namespace action
{

namespace builder
{

class Init_Animate_Goal_duration
{
public:
  explicit Init_Animate_Goal_duration(::g1_animation_interfaces::action::Animate_Goal & msg)
  : msg_(msg)
  {}
  ::g1_animation_interfaces::action::Animate_Goal duration(::g1_animation_interfaces::action::Animate_Goal::_duration_type arg)
  {
    msg_.duration = std::move(arg);
    return std::move(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_Goal msg_;
};

class Init_Animate_Goal_speed
{
public:
  explicit Init_Animate_Goal_speed(::g1_animation_interfaces::action::Animate_Goal & msg)
  : msg_(msg)
  {}
  Init_Animate_Goal_duration speed(::g1_animation_interfaces::action::Animate_Goal::_speed_type arg)
  {
    msg_.speed = std::move(arg);
    return Init_Animate_Goal_duration(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_Goal msg_;
};

class Init_Animate_Goal_name
{
public:
  Init_Animate_Goal_name()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Animate_Goal_speed name(::g1_animation_interfaces::action::Animate_Goal::_name_type arg)
  {
    msg_.name = std::move(arg);
    return Init_Animate_Goal_speed(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_Goal msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::g1_animation_interfaces::action::Animate_Goal>()
{
  return g1_animation_interfaces::action::builder::Init_Animate_Goal_name();
}

}  // namespace g1_animation_interfaces


namespace g1_animation_interfaces
{

namespace action
{

namespace builder
{

class Init_Animate_Result_message
{
public:
  explicit Init_Animate_Result_message(::g1_animation_interfaces::action::Animate_Result & msg)
  : msg_(msg)
  {}
  ::g1_animation_interfaces::action::Animate_Result message(::g1_animation_interfaces::action::Animate_Result::_message_type arg)
  {
    msg_.message = std::move(arg);
    return std::move(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_Result msg_;
};

class Init_Animate_Result_success
{
public:
  Init_Animate_Result_success()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Animate_Result_message success(::g1_animation_interfaces::action::Animate_Result::_success_type arg)
  {
    msg_.success = std::move(arg);
    return Init_Animate_Result_message(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_Result msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::g1_animation_interfaces::action::Animate_Result>()
{
  return g1_animation_interfaces::action::builder::Init_Animate_Result_success();
}

}  // namespace g1_animation_interfaces


namespace g1_animation_interfaces
{

namespace action
{

namespace builder
{

class Init_Animate_Feedback_progress
{
public:
  explicit Init_Animate_Feedback_progress(::g1_animation_interfaces::action::Animate_Feedback & msg)
  : msg_(msg)
  {}
  ::g1_animation_interfaces::action::Animate_Feedback progress(::g1_animation_interfaces::action::Animate_Feedback::_progress_type arg)
  {
    msg_.progress = std::move(arg);
    return std::move(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_Feedback msg_;
};

class Init_Animate_Feedback_name
{
public:
  Init_Animate_Feedback_name()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Animate_Feedback_progress name(::g1_animation_interfaces::action::Animate_Feedback::_name_type arg)
  {
    msg_.name = std::move(arg);
    return Init_Animate_Feedback_progress(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_Feedback msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::g1_animation_interfaces::action::Animate_Feedback>()
{
  return g1_animation_interfaces::action::builder::Init_Animate_Feedback_name();
}

}  // namespace g1_animation_interfaces


namespace g1_animation_interfaces
{

namespace action
{

namespace builder
{

class Init_Animate_SendGoal_Request_goal
{
public:
  explicit Init_Animate_SendGoal_Request_goal(::g1_animation_interfaces::action::Animate_SendGoal_Request & msg)
  : msg_(msg)
  {}
  ::g1_animation_interfaces::action::Animate_SendGoal_Request goal(::g1_animation_interfaces::action::Animate_SendGoal_Request::_goal_type arg)
  {
    msg_.goal = std::move(arg);
    return std::move(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_SendGoal_Request msg_;
};

class Init_Animate_SendGoal_Request_goal_id
{
public:
  Init_Animate_SendGoal_Request_goal_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Animate_SendGoal_Request_goal goal_id(::g1_animation_interfaces::action::Animate_SendGoal_Request::_goal_id_type arg)
  {
    msg_.goal_id = std::move(arg);
    return Init_Animate_SendGoal_Request_goal(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_SendGoal_Request msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::g1_animation_interfaces::action::Animate_SendGoal_Request>()
{
  return g1_animation_interfaces::action::builder::Init_Animate_SendGoal_Request_goal_id();
}

}  // namespace g1_animation_interfaces


namespace g1_animation_interfaces
{

namespace action
{

namespace builder
{

class Init_Animate_SendGoal_Response_stamp
{
public:
  explicit Init_Animate_SendGoal_Response_stamp(::g1_animation_interfaces::action::Animate_SendGoal_Response & msg)
  : msg_(msg)
  {}
  ::g1_animation_interfaces::action::Animate_SendGoal_Response stamp(::g1_animation_interfaces::action::Animate_SendGoal_Response::_stamp_type arg)
  {
    msg_.stamp = std::move(arg);
    return std::move(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_SendGoal_Response msg_;
};

class Init_Animate_SendGoal_Response_accepted
{
public:
  Init_Animate_SendGoal_Response_accepted()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Animate_SendGoal_Response_stamp accepted(::g1_animation_interfaces::action::Animate_SendGoal_Response::_accepted_type arg)
  {
    msg_.accepted = std::move(arg);
    return Init_Animate_SendGoal_Response_stamp(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_SendGoal_Response msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::g1_animation_interfaces::action::Animate_SendGoal_Response>()
{
  return g1_animation_interfaces::action::builder::Init_Animate_SendGoal_Response_accepted();
}

}  // namespace g1_animation_interfaces


namespace g1_animation_interfaces
{

namespace action
{

namespace builder
{

class Init_Animate_SendGoal_Event_response
{
public:
  explicit Init_Animate_SendGoal_Event_response(::g1_animation_interfaces::action::Animate_SendGoal_Event & msg)
  : msg_(msg)
  {}
  ::g1_animation_interfaces::action::Animate_SendGoal_Event response(::g1_animation_interfaces::action::Animate_SendGoal_Event::_response_type arg)
  {
    msg_.response = std::move(arg);
    return std::move(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_SendGoal_Event msg_;
};

class Init_Animate_SendGoal_Event_request
{
public:
  explicit Init_Animate_SendGoal_Event_request(::g1_animation_interfaces::action::Animate_SendGoal_Event & msg)
  : msg_(msg)
  {}
  Init_Animate_SendGoal_Event_response request(::g1_animation_interfaces::action::Animate_SendGoal_Event::_request_type arg)
  {
    msg_.request = std::move(arg);
    return Init_Animate_SendGoal_Event_response(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_SendGoal_Event msg_;
};

class Init_Animate_SendGoal_Event_info
{
public:
  Init_Animate_SendGoal_Event_info()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Animate_SendGoal_Event_request info(::g1_animation_interfaces::action::Animate_SendGoal_Event::_info_type arg)
  {
    msg_.info = std::move(arg);
    return Init_Animate_SendGoal_Event_request(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_SendGoal_Event msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::g1_animation_interfaces::action::Animate_SendGoal_Event>()
{
  return g1_animation_interfaces::action::builder::Init_Animate_SendGoal_Event_info();
}

}  // namespace g1_animation_interfaces


namespace g1_animation_interfaces
{

namespace action
{

namespace builder
{

class Init_Animate_GetResult_Request_goal_id
{
public:
  Init_Animate_GetResult_Request_goal_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::g1_animation_interfaces::action::Animate_GetResult_Request goal_id(::g1_animation_interfaces::action::Animate_GetResult_Request::_goal_id_type arg)
  {
    msg_.goal_id = std::move(arg);
    return std::move(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_GetResult_Request msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::g1_animation_interfaces::action::Animate_GetResult_Request>()
{
  return g1_animation_interfaces::action::builder::Init_Animate_GetResult_Request_goal_id();
}

}  // namespace g1_animation_interfaces


namespace g1_animation_interfaces
{

namespace action
{

namespace builder
{

class Init_Animate_GetResult_Response_result
{
public:
  explicit Init_Animate_GetResult_Response_result(::g1_animation_interfaces::action::Animate_GetResult_Response & msg)
  : msg_(msg)
  {}
  ::g1_animation_interfaces::action::Animate_GetResult_Response result(::g1_animation_interfaces::action::Animate_GetResult_Response::_result_type arg)
  {
    msg_.result = std::move(arg);
    return std::move(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_GetResult_Response msg_;
};

class Init_Animate_GetResult_Response_status
{
public:
  Init_Animate_GetResult_Response_status()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Animate_GetResult_Response_result status(::g1_animation_interfaces::action::Animate_GetResult_Response::_status_type arg)
  {
    msg_.status = std::move(arg);
    return Init_Animate_GetResult_Response_result(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_GetResult_Response msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::g1_animation_interfaces::action::Animate_GetResult_Response>()
{
  return g1_animation_interfaces::action::builder::Init_Animate_GetResult_Response_status();
}

}  // namespace g1_animation_interfaces


namespace g1_animation_interfaces
{

namespace action
{

namespace builder
{

class Init_Animate_GetResult_Event_response
{
public:
  explicit Init_Animate_GetResult_Event_response(::g1_animation_interfaces::action::Animate_GetResult_Event & msg)
  : msg_(msg)
  {}
  ::g1_animation_interfaces::action::Animate_GetResult_Event response(::g1_animation_interfaces::action::Animate_GetResult_Event::_response_type arg)
  {
    msg_.response = std::move(arg);
    return std::move(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_GetResult_Event msg_;
};

class Init_Animate_GetResult_Event_request
{
public:
  explicit Init_Animate_GetResult_Event_request(::g1_animation_interfaces::action::Animate_GetResult_Event & msg)
  : msg_(msg)
  {}
  Init_Animate_GetResult_Event_response request(::g1_animation_interfaces::action::Animate_GetResult_Event::_request_type arg)
  {
    msg_.request = std::move(arg);
    return Init_Animate_GetResult_Event_response(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_GetResult_Event msg_;
};

class Init_Animate_GetResult_Event_info
{
public:
  Init_Animate_GetResult_Event_info()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Animate_GetResult_Event_request info(::g1_animation_interfaces::action::Animate_GetResult_Event::_info_type arg)
  {
    msg_.info = std::move(arg);
    return Init_Animate_GetResult_Event_request(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_GetResult_Event msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::g1_animation_interfaces::action::Animate_GetResult_Event>()
{
  return g1_animation_interfaces::action::builder::Init_Animate_GetResult_Event_info();
}

}  // namespace g1_animation_interfaces


namespace g1_animation_interfaces
{

namespace action
{

namespace builder
{

class Init_Animate_FeedbackMessage_feedback
{
public:
  explicit Init_Animate_FeedbackMessage_feedback(::g1_animation_interfaces::action::Animate_FeedbackMessage & msg)
  : msg_(msg)
  {}
  ::g1_animation_interfaces::action::Animate_FeedbackMessage feedback(::g1_animation_interfaces::action::Animate_FeedbackMessage::_feedback_type arg)
  {
    msg_.feedback = std::move(arg);
    return std::move(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_FeedbackMessage msg_;
};

class Init_Animate_FeedbackMessage_goal_id
{
public:
  Init_Animate_FeedbackMessage_goal_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Animate_FeedbackMessage_feedback goal_id(::g1_animation_interfaces::action::Animate_FeedbackMessage::_goal_id_type arg)
  {
    msg_.goal_id = std::move(arg);
    return Init_Animate_FeedbackMessage_feedback(msg_);
  }

private:
  ::g1_animation_interfaces::action::Animate_FeedbackMessage msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::g1_animation_interfaces::action::Animate_FeedbackMessage>()
{
  return g1_animation_interfaces::action::builder::Init_Animate_FeedbackMessage_goal_id();
}

}  // namespace g1_animation_interfaces

#endif  // G1_ANIMATION_INTERFACES__ACTION__DETAIL__ANIMATE__BUILDER_HPP_
