if(TARGET OrigamiRobotModule)
  set(ROBOT_MODULE_PARAMS "\"OrigamiRobotModule\"")
  configure_file("${CMAKE_CURRENT_SOURCE_DIR}/loader.in.cpp" "${CMAKE_CURRENT_BINARY_DIR}/OrigamiRobotModule/loader.cpp")
  add_executable(loader_OrigamiRobotModule "${CMAKE_CURRENT_BINARY_DIR}/OrigamiRobotModule/loader.cpp")
  target_link_libraries(loader_OrigamiRobotModule PUBLIC mc_rtc::mc_rbdyn)
  add_test(NAME loader_OrigamiRobotModule COMMAND loader_OrigamiRobotModule "$<TARGET_FILE_DIR:OrigamiRobotModule>")
endif()

add_executable(test_workspace workspace.cpp)
# robogami.h defines the module entry points: link the module for its constructor
target_link_libraries(test_workspace PUBLIC robogami mc_rtc::mc_rtc_gui)
target_include_directories(test_workspace PRIVATE "${PROJECT_BINARY_DIR}/include" "${PROJECT_SOURCE_DIR}/src")
add_test(NAME test_workspace COMMAND test_workspace "${PROJECT_SOURCE_DIR}/workspace/data")
