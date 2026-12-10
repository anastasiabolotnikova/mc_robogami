cmake_minimum_required(VERSION 3.22)

set(CXX_DISABLE_WERROR 1)
set(CMAKE_CXX_STANDARD 17)

set(PROJECT_NAME RobogamiRobotModule)
set(PROJECT_DESCRIPTION "RobogamiRobotModule")
set(PROJECT_URL "git@github.com:anastasiabolotnikova/mc_robogami.git")

project(${PROJECT_NAME} LANGUAGES CXX VERSION 1.0.0)
include(CTest)
enable_testing()

if(MSVC AND _VCPKG_INSTALLED_DIR)
  set(VCPKG_INSTALL_PREFIX "${_VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_PREFIX}")
  # Only debug actually exists but we make sure it's first in that case
  set(CMAKE_MSVCIDE_RUN_PATH "${VCPKG_INSTALL_PREFIX}/\$(Configuration)/bin;${VCPKG_INSTALL_PREFIX}/bin;${CMAKE_MSVCIDE_RUN_PATH}")
endif()

find_package(mc_rtc REQUIRED)

add_subdirectory(src)
if(BUILD_TESTING)
  add_subdirectory(tests)
endif()

# Precomputed arm workspaces (workspace/): header-only API <mc_robogami/workspace.h> and the data it reads
set(MC_ROBOGAMI_WORKSPACE_INSTALL_DIR "${CMAKE_INSTALL_PREFIX}/share/mc_robogami/workspaces")
configure_file(include/mc_robogami/workspace.in.h "${CMAKE_CURRENT_BINARY_DIR}/include/mc_robogami/workspace.h" @ONLY)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/include/mc_robogami/workspace.h" DESTINATION include/mc_robogami)
file(GLOB MC_ROBOGAMI_WORKSPACE_FILES CONFIGURE_DEPENDS workspace/data/*.ws workspace/data/*.json)
install(FILES ${MC_ROBOGAMI_WORKSPACE_FILES} DESTINATION share/mc_robogami/workspaces)
