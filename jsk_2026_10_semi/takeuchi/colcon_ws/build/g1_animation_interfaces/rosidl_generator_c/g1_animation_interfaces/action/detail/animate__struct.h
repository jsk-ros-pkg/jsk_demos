// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from g1_animation_interfaces:action/Animate.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "g1_animation_interfaces/action/animate.h"


#ifndef G1_ANIMATION_INTERFACES__ACTION__DETAIL__ANIMATE__STRUCT_H_
#define G1_ANIMATION_INTERFACES__ACTION__DETAIL__ANIMATE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'name'
#include "rosidl_runtime_c/string.h"

/// Struct defined in action/Animate in the package g1_animation_interfaces.
typedef struct g1_animation_interfaces__action__Animate_Goal
{
  rosidl_runtime_c__String name;
  /// playback speed multiplier, 0 -> 1.0
  float speed;
  /// seconds; only used by looping animations (talking, laughing, crying, angry), 0 -> default
  float duration;
} g1_animation_interfaces__action__Animate_Goal;

// Struct for a sequence of g1_animation_interfaces__action__Animate_Goal.
typedef struct g1_animation_interfaces__action__Animate_Goal__Sequence
{
  g1_animation_interfaces__action__Animate_Goal * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} g1_animation_interfaces__action__Animate_Goal__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'message'
// already included above
// #include "rosidl_runtime_c/string.h"

/// Struct defined in action/Animate in the package g1_animation_interfaces.
typedef struct g1_animation_interfaces__action__Animate_Result
{
  bool success;
  rosidl_runtime_c__String message;
} g1_animation_interfaces__action__Animate_Result;

// Struct for a sequence of g1_animation_interfaces__action__Animate_Result.
typedef struct g1_animation_interfaces__action__Animate_Result__Sequence
{
  g1_animation_interfaces__action__Animate_Result * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} g1_animation_interfaces__action__Animate_Result__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'name'
// already included above
// #include "rosidl_runtime_c/string.h"

/// Struct defined in action/Animate in the package g1_animation_interfaces.
typedef struct g1_animation_interfaces__action__Animate_Feedback
{
  rosidl_runtime_c__String name;
  float progress;
} g1_animation_interfaces__action__Animate_Feedback;

// Struct for a sequence of g1_animation_interfaces__action__Animate_Feedback.
typedef struct g1_animation_interfaces__action__Animate_Feedback__Sequence
{
  g1_animation_interfaces__action__Animate_Feedback * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} g1_animation_interfaces__action__Animate_Feedback__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'goal_id'
#include "unique_identifier_msgs/msg/detail/uuid__struct.h"
// Member 'goal'
#include "g1_animation_interfaces/action/detail/animate__struct.h"

/// Struct defined in action/Animate in the package g1_animation_interfaces.
typedef struct g1_animation_interfaces__action__Animate_SendGoal_Request
{
  unique_identifier_msgs__msg__UUID goal_id;
  g1_animation_interfaces__action__Animate_Goal goal;
} g1_animation_interfaces__action__Animate_SendGoal_Request;

// Struct for a sequence of g1_animation_interfaces__action__Animate_SendGoal_Request.
typedef struct g1_animation_interfaces__action__Animate_SendGoal_Request__Sequence
{
  g1_animation_interfaces__action__Animate_SendGoal_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} g1_animation_interfaces__action__Animate_SendGoal_Request__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__struct.h"

/// Struct defined in action/Animate in the package g1_animation_interfaces.
typedef struct g1_animation_interfaces__action__Animate_SendGoal_Response
{
  bool accepted;
  builtin_interfaces__msg__Time stamp;
} g1_animation_interfaces__action__Animate_SendGoal_Response;

// Struct for a sequence of g1_animation_interfaces__action__Animate_SendGoal_Response.
typedef struct g1_animation_interfaces__action__Animate_SendGoal_Response__Sequence
{
  g1_animation_interfaces__action__Animate_SendGoal_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} g1_animation_interfaces__action__Animate_SendGoal_Response__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'info'
#include "service_msgs/msg/detail/service_event_info__struct.h"

// constants for array fields with an upper bound
// request
enum
{
  g1_animation_interfaces__action__Animate_SendGoal_Event__request__MAX_SIZE = 1
};
// response
enum
{
  g1_animation_interfaces__action__Animate_SendGoal_Event__response__MAX_SIZE = 1
};

/// Struct defined in action/Animate in the package g1_animation_interfaces.
typedef struct g1_animation_interfaces__action__Animate_SendGoal_Event
{
  service_msgs__msg__ServiceEventInfo info;
  g1_animation_interfaces__action__Animate_SendGoal_Request__Sequence request;
  g1_animation_interfaces__action__Animate_SendGoal_Response__Sequence response;
} g1_animation_interfaces__action__Animate_SendGoal_Event;

// Struct for a sequence of g1_animation_interfaces__action__Animate_SendGoal_Event.
typedef struct g1_animation_interfaces__action__Animate_SendGoal_Event__Sequence
{
  g1_animation_interfaces__action__Animate_SendGoal_Event * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} g1_animation_interfaces__action__Animate_SendGoal_Event__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__struct.h"

/// Struct defined in action/Animate in the package g1_animation_interfaces.
typedef struct g1_animation_interfaces__action__Animate_GetResult_Request
{
  unique_identifier_msgs__msg__UUID goal_id;
} g1_animation_interfaces__action__Animate_GetResult_Request;

// Struct for a sequence of g1_animation_interfaces__action__Animate_GetResult_Request.
typedef struct g1_animation_interfaces__action__Animate_GetResult_Request__Sequence
{
  g1_animation_interfaces__action__Animate_GetResult_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} g1_animation_interfaces__action__Animate_GetResult_Request__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'result'
// already included above
// #include "g1_animation_interfaces/action/detail/animate__struct.h"

/// Struct defined in action/Animate in the package g1_animation_interfaces.
typedef struct g1_animation_interfaces__action__Animate_GetResult_Response
{
  int8_t status;
  g1_animation_interfaces__action__Animate_Result result;
} g1_animation_interfaces__action__Animate_GetResult_Response;

// Struct for a sequence of g1_animation_interfaces__action__Animate_GetResult_Response.
typedef struct g1_animation_interfaces__action__Animate_GetResult_Response__Sequence
{
  g1_animation_interfaces__action__Animate_GetResult_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} g1_animation_interfaces__action__Animate_GetResult_Response__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'info'
// already included above
// #include "service_msgs/msg/detail/service_event_info__struct.h"

// constants for array fields with an upper bound
// request
enum
{
  g1_animation_interfaces__action__Animate_GetResult_Event__request__MAX_SIZE = 1
};
// response
enum
{
  g1_animation_interfaces__action__Animate_GetResult_Event__response__MAX_SIZE = 1
};

/// Struct defined in action/Animate in the package g1_animation_interfaces.
typedef struct g1_animation_interfaces__action__Animate_GetResult_Event
{
  service_msgs__msg__ServiceEventInfo info;
  g1_animation_interfaces__action__Animate_GetResult_Request__Sequence request;
  g1_animation_interfaces__action__Animate_GetResult_Response__Sequence response;
} g1_animation_interfaces__action__Animate_GetResult_Event;

// Struct for a sequence of g1_animation_interfaces__action__Animate_GetResult_Event.
typedef struct g1_animation_interfaces__action__Animate_GetResult_Event__Sequence
{
  g1_animation_interfaces__action__Animate_GetResult_Event * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} g1_animation_interfaces__action__Animate_GetResult_Event__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__struct.h"
// Member 'feedback'
// already included above
// #include "g1_animation_interfaces/action/detail/animate__struct.h"

/// Struct defined in action/Animate in the package g1_animation_interfaces.
typedef struct g1_animation_interfaces__action__Animate_FeedbackMessage
{
  unique_identifier_msgs__msg__UUID goal_id;
  g1_animation_interfaces__action__Animate_Feedback feedback;
} g1_animation_interfaces__action__Animate_FeedbackMessage;

// Struct for a sequence of g1_animation_interfaces__action__Animate_FeedbackMessage.
typedef struct g1_animation_interfaces__action__Animate_FeedbackMessage__Sequence
{
  g1_animation_interfaces__action__Animate_FeedbackMessage * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} g1_animation_interfaces__action__Animate_FeedbackMessage__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // G1_ANIMATION_INTERFACES__ACTION__DETAIL__ANIMATE__STRUCT_H_
