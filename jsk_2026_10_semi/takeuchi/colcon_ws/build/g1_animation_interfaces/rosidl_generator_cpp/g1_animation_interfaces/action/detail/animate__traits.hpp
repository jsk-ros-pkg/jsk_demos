// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from g1_animation_interfaces:action/Animate.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "g1_animation_interfaces/action/animate.hpp"


#ifndef G1_ANIMATION_INTERFACES__ACTION__DETAIL__ANIMATE__TRAITS_HPP_
#define G1_ANIMATION_INTERFACES__ACTION__DETAIL__ANIMATE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "g1_animation_interfaces/action/detail/animate__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace g1_animation_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const Animate_Goal & msg,
  std::ostream & out)
{
  out << "{";
  // member: name
  {
    out << "name: ";
    rosidl_generator_traits::value_to_yaml(msg.name, out);
    out << ", ";
  }

  // member: speed
  {
    out << "speed: ";
    rosidl_generator_traits::value_to_yaml(msg.speed, out);
    out << ", ";
  }

  // member: duration
  {
    out << "duration: ";
    rosidl_generator_traits::value_to_yaml(msg.duration, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Animate_Goal & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: name
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "name: ";
    rosidl_generator_traits::value_to_yaml(msg.name, out);
    out << "\n";
  }

  // member: speed
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "speed: ";
    rosidl_generator_traits::value_to_yaml(msg.speed, out);
    out << "\n";
  }

  // member: duration
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "duration: ";
    rosidl_generator_traits::value_to_yaml(msg.duration, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Animate_Goal & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace g1_animation_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use g1_animation_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const g1_animation_interfaces::action::Animate_Goal & msg,
  std::ostream & out, size_t indentation = 0)
{
  g1_animation_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use g1_animation_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const g1_animation_interfaces::action::Animate_Goal & msg)
{
  return g1_animation_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<g1_animation_interfaces::action::Animate_Goal>()
{
  return "g1_animation_interfaces::action::Animate_Goal";
}

template<>
inline const char * name<g1_animation_interfaces::action::Animate_Goal>()
{
  return "g1_animation_interfaces/action/Animate_Goal";
}

template<>
struct has_fixed_size<g1_animation_interfaces::action::Animate_Goal>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<g1_animation_interfaces::action::Animate_Goal>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<g1_animation_interfaces::action::Animate_Goal>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace g1_animation_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const Animate_Result & msg,
  std::ostream & out)
{
  out << "{";
  // member: success
  {
    out << "success: ";
    rosidl_generator_traits::value_to_yaml(msg.success, out);
    out << ", ";
  }

  // member: message
  {
    out << "message: ";
    rosidl_generator_traits::value_to_yaml(msg.message, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Animate_Result & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: success
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "success: ";
    rosidl_generator_traits::value_to_yaml(msg.success, out);
    out << "\n";
  }

  // member: message
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "message: ";
    rosidl_generator_traits::value_to_yaml(msg.message, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Animate_Result & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace g1_animation_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use g1_animation_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const g1_animation_interfaces::action::Animate_Result & msg,
  std::ostream & out, size_t indentation = 0)
{
  g1_animation_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use g1_animation_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const g1_animation_interfaces::action::Animate_Result & msg)
{
  return g1_animation_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<g1_animation_interfaces::action::Animate_Result>()
{
  return "g1_animation_interfaces::action::Animate_Result";
}

template<>
inline const char * name<g1_animation_interfaces::action::Animate_Result>()
{
  return "g1_animation_interfaces/action/Animate_Result";
}

template<>
struct has_fixed_size<g1_animation_interfaces::action::Animate_Result>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<g1_animation_interfaces::action::Animate_Result>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<g1_animation_interfaces::action::Animate_Result>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace g1_animation_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const Animate_Feedback & msg,
  std::ostream & out)
{
  out << "{";
  // member: name
  {
    out << "name: ";
    rosidl_generator_traits::value_to_yaml(msg.name, out);
    out << ", ";
  }

  // member: progress
  {
    out << "progress: ";
    rosidl_generator_traits::value_to_yaml(msg.progress, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Animate_Feedback & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: name
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "name: ";
    rosidl_generator_traits::value_to_yaml(msg.name, out);
    out << "\n";
  }

  // member: progress
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "progress: ";
    rosidl_generator_traits::value_to_yaml(msg.progress, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Animate_Feedback & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace g1_animation_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use g1_animation_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const g1_animation_interfaces::action::Animate_Feedback & msg,
  std::ostream & out, size_t indentation = 0)
{
  g1_animation_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use g1_animation_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const g1_animation_interfaces::action::Animate_Feedback & msg)
{
  return g1_animation_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<g1_animation_interfaces::action::Animate_Feedback>()
{
  return "g1_animation_interfaces::action::Animate_Feedback";
}

template<>
inline const char * name<g1_animation_interfaces::action::Animate_Feedback>()
{
  return "g1_animation_interfaces/action/Animate_Feedback";
}

template<>
struct has_fixed_size<g1_animation_interfaces::action::Animate_Feedback>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<g1_animation_interfaces::action::Animate_Feedback>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<g1_animation_interfaces::action::Animate_Feedback>
  : std::true_type {};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'goal_id'
#include "unique_identifier_msgs/msg/detail/uuid__traits.hpp"
// Member 'goal'
#include "g1_animation_interfaces/action/detail/animate__traits.hpp"

namespace g1_animation_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const Animate_SendGoal_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: goal_id
  {
    out << "goal_id: ";
    to_flow_style_yaml(msg.goal_id, out);
    out << ", ";
  }

  // member: goal
  {
    out << "goal: ";
    to_flow_style_yaml(msg.goal, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Animate_SendGoal_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: goal_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "goal_id:\n";
    to_block_style_yaml(msg.goal_id, out, indentation + 2);
  }

  // member: goal
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "goal:\n";
    to_block_style_yaml(msg.goal, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Animate_SendGoal_Request & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace g1_animation_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use g1_animation_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const g1_animation_interfaces::action::Animate_SendGoal_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  g1_animation_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use g1_animation_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const g1_animation_interfaces::action::Animate_SendGoal_Request & msg)
{
  return g1_animation_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<g1_animation_interfaces::action::Animate_SendGoal_Request>()
{
  return "g1_animation_interfaces::action::Animate_SendGoal_Request";
}

template<>
inline const char * name<g1_animation_interfaces::action::Animate_SendGoal_Request>()
{
  return "g1_animation_interfaces/action/Animate_SendGoal_Request";
}

template<>
struct has_fixed_size<g1_animation_interfaces::action::Animate_SendGoal_Request>
  : std::integral_constant<bool, has_fixed_size<g1_animation_interfaces::action::Animate_Goal>::value && has_fixed_size<unique_identifier_msgs::msg::UUID>::value> {};

template<>
struct has_bounded_size<g1_animation_interfaces::action::Animate_SendGoal_Request>
  : std::integral_constant<bool, has_bounded_size<g1_animation_interfaces::action::Animate_Goal>::value && has_bounded_size<unique_identifier_msgs::msg::UUID>::value> {};

template<>
struct is_message<g1_animation_interfaces::action::Animate_SendGoal_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__traits.hpp"

namespace g1_animation_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const Animate_SendGoal_Response & msg,
  std::ostream & out)
{
  out << "{";
  // member: accepted
  {
    out << "accepted: ";
    rosidl_generator_traits::value_to_yaml(msg.accepted, out);
    out << ", ";
  }

  // member: stamp
  {
    out << "stamp: ";
    to_flow_style_yaml(msg.stamp, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Animate_SendGoal_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: accepted
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "accepted: ";
    rosidl_generator_traits::value_to_yaml(msg.accepted, out);
    out << "\n";
  }

  // member: stamp
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "stamp:\n";
    to_block_style_yaml(msg.stamp, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Animate_SendGoal_Response & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace g1_animation_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use g1_animation_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const g1_animation_interfaces::action::Animate_SendGoal_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  g1_animation_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use g1_animation_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const g1_animation_interfaces::action::Animate_SendGoal_Response & msg)
{
  return g1_animation_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<g1_animation_interfaces::action::Animate_SendGoal_Response>()
{
  return "g1_animation_interfaces::action::Animate_SendGoal_Response";
}

template<>
inline const char * name<g1_animation_interfaces::action::Animate_SendGoal_Response>()
{
  return "g1_animation_interfaces/action/Animate_SendGoal_Response";
}

template<>
struct has_fixed_size<g1_animation_interfaces::action::Animate_SendGoal_Response>
  : std::integral_constant<bool, has_fixed_size<builtin_interfaces::msg::Time>::value> {};

template<>
struct has_bounded_size<g1_animation_interfaces::action::Animate_SendGoal_Response>
  : std::integral_constant<bool, has_bounded_size<builtin_interfaces::msg::Time>::value> {};

template<>
struct is_message<g1_animation_interfaces::action::Animate_SendGoal_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'info'
#include "service_msgs/msg/detail/service_event_info__traits.hpp"

namespace g1_animation_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const Animate_SendGoal_Event & msg,
  std::ostream & out)
{
  out << "{";
  // member: info
  {
    out << "info: ";
    to_flow_style_yaml(msg.info, out);
    out << ", ";
  }

  // member: request
  {
    if (msg.request.size() == 0) {
      out << "request: []";
    } else {
      out << "request: [";
      size_t pending_items = msg.request.size();
      for (auto item : msg.request) {
        to_flow_style_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: response
  {
    if (msg.response.size() == 0) {
      out << "response: []";
    } else {
      out << "response: [";
      size_t pending_items = msg.response.size();
      for (auto item : msg.response) {
        to_flow_style_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Animate_SendGoal_Event & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: info
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "info:\n";
    to_block_style_yaml(msg.info, out, indentation + 2);
  }

  // member: request
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.request.size() == 0) {
      out << "request: []\n";
    } else {
      out << "request:\n";
      for (auto item : msg.request) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "-\n";
        to_block_style_yaml(item, out, indentation + 2);
      }
    }
  }

  // member: response
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.response.size() == 0) {
      out << "response: []\n";
    } else {
      out << "response:\n";
      for (auto item : msg.response) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "-\n";
        to_block_style_yaml(item, out, indentation + 2);
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Animate_SendGoal_Event & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace g1_animation_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use g1_animation_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const g1_animation_interfaces::action::Animate_SendGoal_Event & msg,
  std::ostream & out, size_t indentation = 0)
{
  g1_animation_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use g1_animation_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const g1_animation_interfaces::action::Animate_SendGoal_Event & msg)
{
  return g1_animation_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<g1_animation_interfaces::action::Animate_SendGoal_Event>()
{
  return "g1_animation_interfaces::action::Animate_SendGoal_Event";
}

template<>
inline const char * name<g1_animation_interfaces::action::Animate_SendGoal_Event>()
{
  return "g1_animation_interfaces/action/Animate_SendGoal_Event";
}

template<>
struct has_fixed_size<g1_animation_interfaces::action::Animate_SendGoal_Event>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<g1_animation_interfaces::action::Animate_SendGoal_Event>
  : std::integral_constant<bool, has_bounded_size<g1_animation_interfaces::action::Animate_SendGoal_Request>::value && has_bounded_size<g1_animation_interfaces::action::Animate_SendGoal_Response>::value && has_bounded_size<service_msgs::msg::ServiceEventInfo>::value> {};

template<>
struct is_message<g1_animation_interfaces::action::Animate_SendGoal_Event>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<g1_animation_interfaces::action::Animate_SendGoal>()
{
  return "g1_animation_interfaces::action::Animate_SendGoal";
}

template<>
inline const char * name<g1_animation_interfaces::action::Animate_SendGoal>()
{
  return "g1_animation_interfaces/action/Animate_SendGoal";
}

template<>
struct has_fixed_size<g1_animation_interfaces::action::Animate_SendGoal>
  : std::integral_constant<
    bool,
    has_fixed_size<g1_animation_interfaces::action::Animate_SendGoal_Request>::value &&
    has_fixed_size<g1_animation_interfaces::action::Animate_SendGoal_Response>::value
  >
{
};

template<>
struct has_bounded_size<g1_animation_interfaces::action::Animate_SendGoal>
  : std::integral_constant<
    bool,
    has_bounded_size<g1_animation_interfaces::action::Animate_SendGoal_Request>::value &&
    has_bounded_size<g1_animation_interfaces::action::Animate_SendGoal_Response>::value
  >
{
};

template<>
struct is_service<g1_animation_interfaces::action::Animate_SendGoal>
  : std::true_type
{
};

template<>
struct is_service_request<g1_animation_interfaces::action::Animate_SendGoal_Request>
  : std::true_type
{
};

template<>
struct is_service_response<g1_animation_interfaces::action::Animate_SendGoal_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__traits.hpp"

namespace g1_animation_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const Animate_GetResult_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: goal_id
  {
    out << "goal_id: ";
    to_flow_style_yaml(msg.goal_id, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Animate_GetResult_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: goal_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "goal_id:\n";
    to_block_style_yaml(msg.goal_id, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Animate_GetResult_Request & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace g1_animation_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use g1_animation_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const g1_animation_interfaces::action::Animate_GetResult_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  g1_animation_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use g1_animation_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const g1_animation_interfaces::action::Animate_GetResult_Request & msg)
{
  return g1_animation_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<g1_animation_interfaces::action::Animate_GetResult_Request>()
{
  return "g1_animation_interfaces::action::Animate_GetResult_Request";
}

template<>
inline const char * name<g1_animation_interfaces::action::Animate_GetResult_Request>()
{
  return "g1_animation_interfaces/action/Animate_GetResult_Request";
}

template<>
struct has_fixed_size<g1_animation_interfaces::action::Animate_GetResult_Request>
  : std::integral_constant<bool, has_fixed_size<unique_identifier_msgs::msg::UUID>::value> {};

template<>
struct has_bounded_size<g1_animation_interfaces::action::Animate_GetResult_Request>
  : std::integral_constant<bool, has_bounded_size<unique_identifier_msgs::msg::UUID>::value> {};

template<>
struct is_message<g1_animation_interfaces::action::Animate_GetResult_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'result'
// already included above
// #include "g1_animation_interfaces/action/detail/animate__traits.hpp"

namespace g1_animation_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const Animate_GetResult_Response & msg,
  std::ostream & out)
{
  out << "{";
  // member: status
  {
    out << "status: ";
    rosidl_generator_traits::value_to_yaml(msg.status, out);
    out << ", ";
  }

  // member: result
  {
    out << "result: ";
    to_flow_style_yaml(msg.result, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Animate_GetResult_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: status
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "status: ";
    rosidl_generator_traits::value_to_yaml(msg.status, out);
    out << "\n";
  }

  // member: result
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "result:\n";
    to_block_style_yaml(msg.result, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Animate_GetResult_Response & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace g1_animation_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use g1_animation_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const g1_animation_interfaces::action::Animate_GetResult_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  g1_animation_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use g1_animation_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const g1_animation_interfaces::action::Animate_GetResult_Response & msg)
{
  return g1_animation_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<g1_animation_interfaces::action::Animate_GetResult_Response>()
{
  return "g1_animation_interfaces::action::Animate_GetResult_Response";
}

template<>
inline const char * name<g1_animation_interfaces::action::Animate_GetResult_Response>()
{
  return "g1_animation_interfaces/action/Animate_GetResult_Response";
}

template<>
struct has_fixed_size<g1_animation_interfaces::action::Animate_GetResult_Response>
  : std::integral_constant<bool, has_fixed_size<g1_animation_interfaces::action::Animate_Result>::value> {};

template<>
struct has_bounded_size<g1_animation_interfaces::action::Animate_GetResult_Response>
  : std::integral_constant<bool, has_bounded_size<g1_animation_interfaces::action::Animate_Result>::value> {};

template<>
struct is_message<g1_animation_interfaces::action::Animate_GetResult_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'info'
// already included above
// #include "service_msgs/msg/detail/service_event_info__traits.hpp"

namespace g1_animation_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const Animate_GetResult_Event & msg,
  std::ostream & out)
{
  out << "{";
  // member: info
  {
    out << "info: ";
    to_flow_style_yaml(msg.info, out);
    out << ", ";
  }

  // member: request
  {
    if (msg.request.size() == 0) {
      out << "request: []";
    } else {
      out << "request: [";
      size_t pending_items = msg.request.size();
      for (auto item : msg.request) {
        to_flow_style_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: response
  {
    if (msg.response.size() == 0) {
      out << "response: []";
    } else {
      out << "response: [";
      size_t pending_items = msg.response.size();
      for (auto item : msg.response) {
        to_flow_style_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Animate_GetResult_Event & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: info
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "info:\n";
    to_block_style_yaml(msg.info, out, indentation + 2);
  }

  // member: request
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.request.size() == 0) {
      out << "request: []\n";
    } else {
      out << "request:\n";
      for (auto item : msg.request) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "-\n";
        to_block_style_yaml(item, out, indentation + 2);
      }
    }
  }

  // member: response
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.response.size() == 0) {
      out << "response: []\n";
    } else {
      out << "response:\n";
      for (auto item : msg.response) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "-\n";
        to_block_style_yaml(item, out, indentation + 2);
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Animate_GetResult_Event & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace g1_animation_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use g1_animation_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const g1_animation_interfaces::action::Animate_GetResult_Event & msg,
  std::ostream & out, size_t indentation = 0)
{
  g1_animation_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use g1_animation_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const g1_animation_interfaces::action::Animate_GetResult_Event & msg)
{
  return g1_animation_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<g1_animation_interfaces::action::Animate_GetResult_Event>()
{
  return "g1_animation_interfaces::action::Animate_GetResult_Event";
}

template<>
inline const char * name<g1_animation_interfaces::action::Animate_GetResult_Event>()
{
  return "g1_animation_interfaces/action/Animate_GetResult_Event";
}

template<>
struct has_fixed_size<g1_animation_interfaces::action::Animate_GetResult_Event>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<g1_animation_interfaces::action::Animate_GetResult_Event>
  : std::integral_constant<bool, has_bounded_size<g1_animation_interfaces::action::Animate_GetResult_Request>::value && has_bounded_size<g1_animation_interfaces::action::Animate_GetResult_Response>::value && has_bounded_size<service_msgs::msg::ServiceEventInfo>::value> {};

template<>
struct is_message<g1_animation_interfaces::action::Animate_GetResult_Event>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<g1_animation_interfaces::action::Animate_GetResult>()
{
  return "g1_animation_interfaces::action::Animate_GetResult";
}

template<>
inline const char * name<g1_animation_interfaces::action::Animate_GetResult>()
{
  return "g1_animation_interfaces/action/Animate_GetResult";
}

template<>
struct has_fixed_size<g1_animation_interfaces::action::Animate_GetResult>
  : std::integral_constant<
    bool,
    has_fixed_size<g1_animation_interfaces::action::Animate_GetResult_Request>::value &&
    has_fixed_size<g1_animation_interfaces::action::Animate_GetResult_Response>::value
  >
{
};

template<>
struct has_bounded_size<g1_animation_interfaces::action::Animate_GetResult>
  : std::integral_constant<
    bool,
    has_bounded_size<g1_animation_interfaces::action::Animate_GetResult_Request>::value &&
    has_bounded_size<g1_animation_interfaces::action::Animate_GetResult_Response>::value
  >
{
};

template<>
struct is_service<g1_animation_interfaces::action::Animate_GetResult>
  : std::true_type
{
};

template<>
struct is_service_request<g1_animation_interfaces::action::Animate_GetResult_Request>
  : std::true_type
{
};

template<>
struct is_service_response<g1_animation_interfaces::action::Animate_GetResult_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__traits.hpp"
// Member 'feedback'
// already included above
// #include "g1_animation_interfaces/action/detail/animate__traits.hpp"

namespace g1_animation_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const Animate_FeedbackMessage & msg,
  std::ostream & out)
{
  out << "{";
  // member: goal_id
  {
    out << "goal_id: ";
    to_flow_style_yaml(msg.goal_id, out);
    out << ", ";
  }

  // member: feedback
  {
    out << "feedback: ";
    to_flow_style_yaml(msg.feedback, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Animate_FeedbackMessage & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: goal_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "goal_id:\n";
    to_block_style_yaml(msg.goal_id, out, indentation + 2);
  }

  // member: feedback
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "feedback:\n";
    to_block_style_yaml(msg.feedback, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Animate_FeedbackMessage & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace g1_animation_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use g1_animation_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const g1_animation_interfaces::action::Animate_FeedbackMessage & msg,
  std::ostream & out, size_t indentation = 0)
{
  g1_animation_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use g1_animation_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const g1_animation_interfaces::action::Animate_FeedbackMessage & msg)
{
  return g1_animation_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<g1_animation_interfaces::action::Animate_FeedbackMessage>()
{
  return "g1_animation_interfaces::action::Animate_FeedbackMessage";
}

template<>
inline const char * name<g1_animation_interfaces::action::Animate_FeedbackMessage>()
{
  return "g1_animation_interfaces/action/Animate_FeedbackMessage";
}

template<>
struct has_fixed_size<g1_animation_interfaces::action::Animate_FeedbackMessage>
  : std::integral_constant<bool, has_fixed_size<g1_animation_interfaces::action::Animate_Feedback>::value && has_fixed_size<unique_identifier_msgs::msg::UUID>::value> {};

template<>
struct has_bounded_size<g1_animation_interfaces::action::Animate_FeedbackMessage>
  : std::integral_constant<bool, has_bounded_size<g1_animation_interfaces::action::Animate_Feedback>::value && has_bounded_size<unique_identifier_msgs::msg::UUID>::value> {};

template<>
struct is_message<g1_animation_interfaces::action::Animate_FeedbackMessage>
  : std::true_type {};

}  // namespace rosidl_generator_traits


namespace rosidl_generator_traits
{

template<>
struct is_action<g1_animation_interfaces::action::Animate>
  : std::true_type
{
};

template<>
struct is_action_goal<g1_animation_interfaces::action::Animate_Goal>
  : std::true_type
{
};

template<>
struct is_action_result<g1_animation_interfaces::action::Animate_Result>
  : std::true_type
{
};

template<>
struct is_action_feedback<g1_animation_interfaces::action::Animate_Feedback>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits


#endif  // G1_ANIMATION_INTERFACES__ACTION__DETAIL__ANIMATE__TRAITS_HPP_
