# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target g1_animation_interfaces::g1_animation_interfaces
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${g1_animation_interfaces_TARGETS}.
if(g1_animation_interfaces_TARGETS AND NOT TARGET g1_animation_interfaces::g1_animation_interfaces)
  add_library(g1_animation_interfaces::g1_animation_interfaces INTERFACE IMPORTED)
  set_target_properties(g1_animation_interfaces::g1_animation_interfaces PROPERTIES
    INTERFACE_LINK_LIBRARIES "${g1_animation_interfaces_TARGETS}")
endif()
