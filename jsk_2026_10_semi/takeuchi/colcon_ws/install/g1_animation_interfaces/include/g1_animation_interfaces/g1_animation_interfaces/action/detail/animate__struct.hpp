// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from g1_animation_interfaces:action/Animate.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "g1_animation_interfaces/action/animate.hpp"


#ifndef G1_ANIMATION_INTERFACES__ACTION__DETAIL__ANIMATE__STRUCT_HPP_
#define G1_ANIMATION_INTERFACES__ACTION__DETAIL__ANIMATE__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__g1_animation_interfaces__action__Animate_Goal __attribute__((deprecated))
#else
# define DEPRECATED__g1_animation_interfaces__action__Animate_Goal __declspec(deprecated)
#endif

namespace g1_animation_interfaces
{

namespace action
{

// message struct
template<class ContainerAllocator>
struct Animate_Goal_
{
  using Type = Animate_Goal_<ContainerAllocator>;

  explicit Animate_Goal_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->name = "";
      this->speed = 0.0f;
      this->duration = 0.0f;
    }
  }

  explicit Animate_Goal_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : name(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->name = "";
      this->speed = 0.0f;
      this->duration = 0.0f;
    }
  }

  // field types and members
  using _name_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _name_type name;
  using _speed_type =
    float;
  _speed_type speed;
  using _duration_type =
    float;
  _duration_type duration;

  // setters for named parameter idiom
  Type & set__name(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->name = _arg;
    return *this;
  }
  Type & set__speed(
    const float & _arg)
  {
    this->speed = _arg;
    return *this;
  }
  Type & set__duration(
    const float & _arg)
  {
    this->duration = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator> *;
  using ConstRawPtr =
    const g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_Goal
    std::shared_ptr<g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_Goal
    std::shared_ptr<g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Animate_Goal_ & other) const
  {
    if (this->name != other.name) {
      return false;
    }
    if (this->speed != other.speed) {
      return false;
    }
    if (this->duration != other.duration) {
      return false;
    }
    return true;
  }
  bool operator!=(const Animate_Goal_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Animate_Goal_

// alias to use template instance with default allocator
using Animate_Goal =
  g1_animation_interfaces::action::Animate_Goal_<std::allocator<void>>;

// constant definitions

}  // namespace action

}  // namespace g1_animation_interfaces


#ifndef _WIN32
# define DEPRECATED__g1_animation_interfaces__action__Animate_Result __attribute__((deprecated))
#else
# define DEPRECATED__g1_animation_interfaces__action__Animate_Result __declspec(deprecated)
#endif

namespace g1_animation_interfaces
{

namespace action
{

// message struct
template<class ContainerAllocator>
struct Animate_Result_
{
  using Type = Animate_Result_<ContainerAllocator>;

  explicit Animate_Result_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->success = false;
      this->message = "";
    }
  }

  explicit Animate_Result_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : message(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->success = false;
      this->message = "";
    }
  }

  // field types and members
  using _success_type =
    bool;
  _success_type success;
  using _message_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _message_type message;

  // setters for named parameter idiom
  Type & set__success(
    const bool & _arg)
  {
    this->success = _arg;
    return *this;
  }
  Type & set__message(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->message = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    g1_animation_interfaces::action::Animate_Result_<ContainerAllocator> *;
  using ConstRawPtr =
    const g1_animation_interfaces::action::Animate_Result_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_Result_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_Result_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_Result_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_Result_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_Result_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_Result_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_Result_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_Result_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_Result
    std::shared_ptr<g1_animation_interfaces::action::Animate_Result_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_Result
    std::shared_ptr<g1_animation_interfaces::action::Animate_Result_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Animate_Result_ & other) const
  {
    if (this->success != other.success) {
      return false;
    }
    if (this->message != other.message) {
      return false;
    }
    return true;
  }
  bool operator!=(const Animate_Result_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Animate_Result_

// alias to use template instance with default allocator
using Animate_Result =
  g1_animation_interfaces::action::Animate_Result_<std::allocator<void>>;

// constant definitions

}  // namespace action

}  // namespace g1_animation_interfaces


#ifndef _WIN32
# define DEPRECATED__g1_animation_interfaces__action__Animate_Feedback __attribute__((deprecated))
#else
# define DEPRECATED__g1_animation_interfaces__action__Animate_Feedback __declspec(deprecated)
#endif

namespace g1_animation_interfaces
{

namespace action
{

// message struct
template<class ContainerAllocator>
struct Animate_Feedback_
{
  using Type = Animate_Feedback_<ContainerAllocator>;

  explicit Animate_Feedback_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->name = "";
      this->progress = 0.0f;
    }
  }

  explicit Animate_Feedback_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : name(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->name = "";
      this->progress = 0.0f;
    }
  }

  // field types and members
  using _name_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _name_type name;
  using _progress_type =
    float;
  _progress_type progress;

  // setters for named parameter idiom
  Type & set__name(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->name = _arg;
    return *this;
  }
  Type & set__progress(
    const float & _arg)
  {
    this->progress = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator> *;
  using ConstRawPtr =
    const g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_Feedback
    std::shared_ptr<g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_Feedback
    std::shared_ptr<g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Animate_Feedback_ & other) const
  {
    if (this->name != other.name) {
      return false;
    }
    if (this->progress != other.progress) {
      return false;
    }
    return true;
  }
  bool operator!=(const Animate_Feedback_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Animate_Feedback_

// alias to use template instance with default allocator
using Animate_Feedback =
  g1_animation_interfaces::action::Animate_Feedback_<std::allocator<void>>;

// constant definitions

}  // namespace action

}  // namespace g1_animation_interfaces


// Include directives for member types
// Member 'goal_id'
#include "unique_identifier_msgs/msg/detail/uuid__struct.hpp"
// Member 'goal'
#include "g1_animation_interfaces/action/detail/animate__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__g1_animation_interfaces__action__Animate_SendGoal_Request __attribute__((deprecated))
#else
# define DEPRECATED__g1_animation_interfaces__action__Animate_SendGoal_Request __declspec(deprecated)
#endif

namespace g1_animation_interfaces
{

namespace action
{

// message struct
template<class ContainerAllocator>
struct Animate_SendGoal_Request_
{
  using Type = Animate_SendGoal_Request_<ContainerAllocator>;

  explicit Animate_SendGoal_Request_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : goal_id(_init),
    goal(_init)
  {
    (void)_init;
  }

  explicit Animate_SendGoal_Request_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : goal_id(_alloc, _init),
    goal(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _goal_id_type =
    unique_identifier_msgs::msg::UUID_<ContainerAllocator>;
  _goal_id_type goal_id;
  using _goal_type =
    g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator>;
  _goal_type goal;

  // setters for named parameter idiom
  Type & set__goal_id(
    const unique_identifier_msgs::msg::UUID_<ContainerAllocator> & _arg)
  {
    this->goal_id = _arg;
    return *this;
  }
  Type & set__goal(
    const g1_animation_interfaces::action::Animate_Goal_<ContainerAllocator> & _arg)
  {
    this->goal = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator> *;
  using ConstRawPtr =
    const g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_SendGoal_Request
    std::shared_ptr<g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_SendGoal_Request
    std::shared_ptr<g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Animate_SendGoal_Request_ & other) const
  {
    if (this->goal_id != other.goal_id) {
      return false;
    }
    if (this->goal != other.goal) {
      return false;
    }
    return true;
  }
  bool operator!=(const Animate_SendGoal_Request_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Animate_SendGoal_Request_

// alias to use template instance with default allocator
using Animate_SendGoal_Request =
  g1_animation_interfaces::action::Animate_SendGoal_Request_<std::allocator<void>>;

// constant definitions

}  // namespace action

}  // namespace g1_animation_interfaces


// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__g1_animation_interfaces__action__Animate_SendGoal_Response __attribute__((deprecated))
#else
# define DEPRECATED__g1_animation_interfaces__action__Animate_SendGoal_Response __declspec(deprecated)
#endif

namespace g1_animation_interfaces
{

namespace action
{

// message struct
template<class ContainerAllocator>
struct Animate_SendGoal_Response_
{
  using Type = Animate_SendGoal_Response_<ContainerAllocator>;

  explicit Animate_SendGoal_Response_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : stamp(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->accepted = false;
    }
  }

  explicit Animate_SendGoal_Response_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : stamp(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->accepted = false;
    }
  }

  // field types and members
  using _accepted_type =
    bool;
  _accepted_type accepted;
  using _stamp_type =
    builtin_interfaces::msg::Time_<ContainerAllocator>;
  _stamp_type stamp;

  // setters for named parameter idiom
  Type & set__accepted(
    const bool & _arg)
  {
    this->accepted = _arg;
    return *this;
  }
  Type & set__stamp(
    const builtin_interfaces::msg::Time_<ContainerAllocator> & _arg)
  {
    this->stamp = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator> *;
  using ConstRawPtr =
    const g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_SendGoal_Response
    std::shared_ptr<g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_SendGoal_Response
    std::shared_ptr<g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Animate_SendGoal_Response_ & other) const
  {
    if (this->accepted != other.accepted) {
      return false;
    }
    if (this->stamp != other.stamp) {
      return false;
    }
    return true;
  }
  bool operator!=(const Animate_SendGoal_Response_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Animate_SendGoal_Response_

// alias to use template instance with default allocator
using Animate_SendGoal_Response =
  g1_animation_interfaces::action::Animate_SendGoal_Response_<std::allocator<void>>;

// constant definitions

}  // namespace action

}  // namespace g1_animation_interfaces


// Include directives for member types
// Member 'info'
#include "service_msgs/msg/detail/service_event_info__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__g1_animation_interfaces__action__Animate_SendGoal_Event __attribute__((deprecated))
#else
# define DEPRECATED__g1_animation_interfaces__action__Animate_SendGoal_Event __declspec(deprecated)
#endif

namespace g1_animation_interfaces
{

namespace action
{

// message struct
template<class ContainerAllocator>
struct Animate_SendGoal_Event_
{
  using Type = Animate_SendGoal_Event_<ContainerAllocator>;

  explicit Animate_SendGoal_Event_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : info(_init)
  {
    (void)_init;
  }

  explicit Animate_SendGoal_Event_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : info(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _info_type =
    service_msgs::msg::ServiceEventInfo_<ContainerAllocator>;
  _info_type info;
  using _request_type =
    rosidl_runtime_cpp::BoundedVector<g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator>>>;
  _request_type request;
  using _response_type =
    rosidl_runtime_cpp::BoundedVector<g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator>>>;
  _response_type response;

  // setters for named parameter idiom
  Type & set__info(
    const service_msgs::msg::ServiceEventInfo_<ContainerAllocator> & _arg)
  {
    this->info = _arg;
    return *this;
  }
  Type & set__request(
    const rosidl_runtime_cpp::BoundedVector<g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<g1_animation_interfaces::action::Animate_SendGoal_Request_<ContainerAllocator>>> & _arg)
  {
    this->request = _arg;
    return *this;
  }
  Type & set__response(
    const rosidl_runtime_cpp::BoundedVector<g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<g1_animation_interfaces::action::Animate_SendGoal_Response_<ContainerAllocator>>> & _arg)
  {
    this->response = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    g1_animation_interfaces::action::Animate_SendGoal_Event_<ContainerAllocator> *;
  using ConstRawPtr =
    const g1_animation_interfaces::action::Animate_SendGoal_Event_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_SendGoal_Event_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_SendGoal_Event_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_SendGoal_Event_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_SendGoal_Event_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_SendGoal_Event_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_SendGoal_Event_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_SendGoal_Event_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_SendGoal_Event_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_SendGoal_Event
    std::shared_ptr<g1_animation_interfaces::action::Animate_SendGoal_Event_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_SendGoal_Event
    std::shared_ptr<g1_animation_interfaces::action::Animate_SendGoal_Event_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Animate_SendGoal_Event_ & other) const
  {
    if (this->info != other.info) {
      return false;
    }
    if (this->request != other.request) {
      return false;
    }
    if (this->response != other.response) {
      return false;
    }
    return true;
  }
  bool operator!=(const Animate_SendGoal_Event_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Animate_SendGoal_Event_

// alias to use template instance with default allocator
using Animate_SendGoal_Event =
  g1_animation_interfaces::action::Animate_SendGoal_Event_<std::allocator<void>>;

// constant definitions

}  // namespace action

}  // namespace g1_animation_interfaces

namespace g1_animation_interfaces
{

namespace action
{

struct Animate_SendGoal
{
  using Request = g1_animation_interfaces::action::Animate_SendGoal_Request;
  using Response = g1_animation_interfaces::action::Animate_SendGoal_Response;
  using Event = g1_animation_interfaces::action::Animate_SendGoal_Event;
};

}  // namespace action

}  // namespace g1_animation_interfaces


// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__g1_animation_interfaces__action__Animate_GetResult_Request __attribute__((deprecated))
#else
# define DEPRECATED__g1_animation_interfaces__action__Animate_GetResult_Request __declspec(deprecated)
#endif

namespace g1_animation_interfaces
{

namespace action
{

// message struct
template<class ContainerAllocator>
struct Animate_GetResult_Request_
{
  using Type = Animate_GetResult_Request_<ContainerAllocator>;

  explicit Animate_GetResult_Request_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : goal_id(_init)
  {
    (void)_init;
  }

  explicit Animate_GetResult_Request_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : goal_id(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _goal_id_type =
    unique_identifier_msgs::msg::UUID_<ContainerAllocator>;
  _goal_id_type goal_id;

  // setters for named parameter idiom
  Type & set__goal_id(
    const unique_identifier_msgs::msg::UUID_<ContainerAllocator> & _arg)
  {
    this->goal_id = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator> *;
  using ConstRawPtr =
    const g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_GetResult_Request
    std::shared_ptr<g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_GetResult_Request
    std::shared_ptr<g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Animate_GetResult_Request_ & other) const
  {
    if (this->goal_id != other.goal_id) {
      return false;
    }
    return true;
  }
  bool operator!=(const Animate_GetResult_Request_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Animate_GetResult_Request_

// alias to use template instance with default allocator
using Animate_GetResult_Request =
  g1_animation_interfaces::action::Animate_GetResult_Request_<std::allocator<void>>;

// constant definitions

}  // namespace action

}  // namespace g1_animation_interfaces


// Include directives for member types
// Member 'result'
// already included above
// #include "g1_animation_interfaces/action/detail/animate__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__g1_animation_interfaces__action__Animate_GetResult_Response __attribute__((deprecated))
#else
# define DEPRECATED__g1_animation_interfaces__action__Animate_GetResult_Response __declspec(deprecated)
#endif

namespace g1_animation_interfaces
{

namespace action
{

// message struct
template<class ContainerAllocator>
struct Animate_GetResult_Response_
{
  using Type = Animate_GetResult_Response_<ContainerAllocator>;

  explicit Animate_GetResult_Response_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : result(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->status = 0;
    }
  }

  explicit Animate_GetResult_Response_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : result(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->status = 0;
    }
  }

  // field types and members
  using _status_type =
    int8_t;
  _status_type status;
  using _result_type =
    g1_animation_interfaces::action::Animate_Result_<ContainerAllocator>;
  _result_type result;

  // setters for named parameter idiom
  Type & set__status(
    const int8_t & _arg)
  {
    this->status = _arg;
    return *this;
  }
  Type & set__result(
    const g1_animation_interfaces::action::Animate_Result_<ContainerAllocator> & _arg)
  {
    this->result = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator> *;
  using ConstRawPtr =
    const g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_GetResult_Response
    std::shared_ptr<g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_GetResult_Response
    std::shared_ptr<g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Animate_GetResult_Response_ & other) const
  {
    if (this->status != other.status) {
      return false;
    }
    if (this->result != other.result) {
      return false;
    }
    return true;
  }
  bool operator!=(const Animate_GetResult_Response_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Animate_GetResult_Response_

// alias to use template instance with default allocator
using Animate_GetResult_Response =
  g1_animation_interfaces::action::Animate_GetResult_Response_<std::allocator<void>>;

// constant definitions

}  // namespace action

}  // namespace g1_animation_interfaces


// Include directives for member types
// Member 'info'
// already included above
// #include "service_msgs/msg/detail/service_event_info__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__g1_animation_interfaces__action__Animate_GetResult_Event __attribute__((deprecated))
#else
# define DEPRECATED__g1_animation_interfaces__action__Animate_GetResult_Event __declspec(deprecated)
#endif

namespace g1_animation_interfaces
{

namespace action
{

// message struct
template<class ContainerAllocator>
struct Animate_GetResult_Event_
{
  using Type = Animate_GetResult_Event_<ContainerAllocator>;

  explicit Animate_GetResult_Event_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : info(_init)
  {
    (void)_init;
  }

  explicit Animate_GetResult_Event_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : info(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _info_type =
    service_msgs::msg::ServiceEventInfo_<ContainerAllocator>;
  _info_type info;
  using _request_type =
    rosidl_runtime_cpp::BoundedVector<g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator>>>;
  _request_type request;
  using _response_type =
    rosidl_runtime_cpp::BoundedVector<g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator>>>;
  _response_type response;

  // setters for named parameter idiom
  Type & set__info(
    const service_msgs::msg::ServiceEventInfo_<ContainerAllocator> & _arg)
  {
    this->info = _arg;
    return *this;
  }
  Type & set__request(
    const rosidl_runtime_cpp::BoundedVector<g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<g1_animation_interfaces::action::Animate_GetResult_Request_<ContainerAllocator>>> & _arg)
  {
    this->request = _arg;
    return *this;
  }
  Type & set__response(
    const rosidl_runtime_cpp::BoundedVector<g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<g1_animation_interfaces::action::Animate_GetResult_Response_<ContainerAllocator>>> & _arg)
  {
    this->response = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    g1_animation_interfaces::action::Animate_GetResult_Event_<ContainerAllocator> *;
  using ConstRawPtr =
    const g1_animation_interfaces::action::Animate_GetResult_Event_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_GetResult_Event_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_GetResult_Event_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_GetResult_Event_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_GetResult_Event_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_GetResult_Event_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_GetResult_Event_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_GetResult_Event_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_GetResult_Event_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_GetResult_Event
    std::shared_ptr<g1_animation_interfaces::action::Animate_GetResult_Event_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_GetResult_Event
    std::shared_ptr<g1_animation_interfaces::action::Animate_GetResult_Event_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Animate_GetResult_Event_ & other) const
  {
    if (this->info != other.info) {
      return false;
    }
    if (this->request != other.request) {
      return false;
    }
    if (this->response != other.response) {
      return false;
    }
    return true;
  }
  bool operator!=(const Animate_GetResult_Event_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Animate_GetResult_Event_

// alias to use template instance with default allocator
using Animate_GetResult_Event =
  g1_animation_interfaces::action::Animate_GetResult_Event_<std::allocator<void>>;

// constant definitions

}  // namespace action

}  // namespace g1_animation_interfaces

namespace g1_animation_interfaces
{

namespace action
{

struct Animate_GetResult
{
  using Request = g1_animation_interfaces::action::Animate_GetResult_Request;
  using Response = g1_animation_interfaces::action::Animate_GetResult_Response;
  using Event = g1_animation_interfaces::action::Animate_GetResult_Event;
};

}  // namespace action

}  // namespace g1_animation_interfaces


// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__struct.hpp"
// Member 'feedback'
// already included above
// #include "g1_animation_interfaces/action/detail/animate__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__g1_animation_interfaces__action__Animate_FeedbackMessage __attribute__((deprecated))
#else
# define DEPRECATED__g1_animation_interfaces__action__Animate_FeedbackMessage __declspec(deprecated)
#endif

namespace g1_animation_interfaces
{

namespace action
{

// message struct
template<class ContainerAllocator>
struct Animate_FeedbackMessage_
{
  using Type = Animate_FeedbackMessage_<ContainerAllocator>;

  explicit Animate_FeedbackMessage_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : goal_id(_init),
    feedback(_init)
  {
    (void)_init;
  }

  explicit Animate_FeedbackMessage_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : goal_id(_alloc, _init),
    feedback(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _goal_id_type =
    unique_identifier_msgs::msg::UUID_<ContainerAllocator>;
  _goal_id_type goal_id;
  using _feedback_type =
    g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator>;
  _feedback_type feedback;

  // setters for named parameter idiom
  Type & set__goal_id(
    const unique_identifier_msgs::msg::UUID_<ContainerAllocator> & _arg)
  {
    this->goal_id = _arg;
    return *this;
  }
  Type & set__feedback(
    const g1_animation_interfaces::action::Animate_Feedback_<ContainerAllocator> & _arg)
  {
    this->feedback = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    g1_animation_interfaces::action::Animate_FeedbackMessage_<ContainerAllocator> *;
  using ConstRawPtr =
    const g1_animation_interfaces::action::Animate_FeedbackMessage_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_FeedbackMessage_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<g1_animation_interfaces::action::Animate_FeedbackMessage_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_FeedbackMessage_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_FeedbackMessage_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      g1_animation_interfaces::action::Animate_FeedbackMessage_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<g1_animation_interfaces::action::Animate_FeedbackMessage_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_FeedbackMessage_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<g1_animation_interfaces::action::Animate_FeedbackMessage_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_FeedbackMessage
    std::shared_ptr<g1_animation_interfaces::action::Animate_FeedbackMessage_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__g1_animation_interfaces__action__Animate_FeedbackMessage
    std::shared_ptr<g1_animation_interfaces::action::Animate_FeedbackMessage_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Animate_FeedbackMessage_ & other) const
  {
    if (this->goal_id != other.goal_id) {
      return false;
    }
    if (this->feedback != other.feedback) {
      return false;
    }
    return true;
  }
  bool operator!=(const Animate_FeedbackMessage_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Animate_FeedbackMessage_

// alias to use template instance with default allocator
using Animate_FeedbackMessage =
  g1_animation_interfaces::action::Animate_FeedbackMessage_<std::allocator<void>>;

// constant definitions

}  // namespace action

}  // namespace g1_animation_interfaces

#include "action_msgs/srv/cancel_goal.hpp"
#include "action_msgs/msg/goal_info.hpp"
#include "action_msgs/msg/goal_status_array.hpp"

namespace g1_animation_interfaces
{

namespace action
{

struct Animate
{
  /// The goal message defined in the action definition.
  using Goal = g1_animation_interfaces::action::Animate_Goal;
  /// The result message defined in the action definition.
  using Result = g1_animation_interfaces::action::Animate_Result;
  /// The feedback message defined in the action definition.
  using Feedback = g1_animation_interfaces::action::Animate_Feedback;

  struct Impl
  {
    /// The send_goal service using a wrapped version of the goal message as a request.
    using SendGoalService = g1_animation_interfaces::action::Animate_SendGoal;
    /// The get_result service using a wrapped version of the result message as a response.
    using GetResultService = g1_animation_interfaces::action::Animate_GetResult;
    /// The feedback message with generic fields which wraps the feedback message.
    using FeedbackMessage = g1_animation_interfaces::action::Animate_FeedbackMessage;

    /// The generic service to cancel a goal.
    using CancelGoalService = action_msgs::srv::CancelGoal;
    /// The generic message for the status of a goal.
    using GoalStatusMessage = action_msgs::msg::GoalStatusArray;
  };
};

typedef struct Animate Animate;

}  // namespace action

}  // namespace g1_animation_interfaces

#endif  // G1_ANIMATION_INTERFACES__ACTION__DETAIL__ANIMATE__STRUCT_HPP_
