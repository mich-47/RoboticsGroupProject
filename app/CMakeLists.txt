add_executable (ROS2-JL "ROS2-JL.cpp" "ROS2-JL.h")
target_link_libraries(ROS2-JL PRIVATE ROS2 sim)

add_executable (spectra_demo "spectra_demo.cpp")
target_link_libraries(spectra_demo PRIVATE ROS2 sim)
set_property(TARGET spectra_demo PROPERTY CXX_STANDARD 20)


add_executable (demo_3 "demo_3.cpp")
target_link_libraries(demo_3 PRIVATE ROS2 sim)
set_property(TARGET demo_3 PROPERTY CXX_STANDARD 20)

if (CMAKE_VERSION VERSION_GREATER 3.12)
  set_property(TARGET ROS2-JL PROPERTY CXX_STANDARD 20)
endif()