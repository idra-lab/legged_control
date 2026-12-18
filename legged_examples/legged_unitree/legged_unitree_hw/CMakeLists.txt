cmake_minimum_required(VERSION 3.12)
project(legged_unitree_hw)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)

# Find ROS 2 dependencies
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(legged_hw REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

###########
## Build ##
###########

set(SOURCE src/UnitreeHW.cpp)

# Unitree SDK binaries per architecture: amd64 (in lib/) or arm64 (Jetson: lib/libunitree_legged_sdk_arm64_3_3_1.so,
# downloaded by setup_ranav.sh). SDK 3.8.0 exists here only for amd64: on arm64 only the 3.3.1 plugin is built.
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(UNITREE_ARCH arm64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
  set(UNITREE_ARCH amd64)
else()
  message(FATAL_ERROR "legged_unitree_hw: no Unitree SDK for ${CMAKE_SYSTEM_PROCESSOR}")
endif()
set(UNITREE_SDK_3_3_1_LIB ${CMAKE_CURRENT_SOURCE_DIR}/lib/libunitree_legged_sdk_${UNITREE_ARCH}_3_3_1.so)
set(UNITREE_SDK_3_8_0_LIB ${CMAKE_CURRENT_SOURCE_DIR}/lib/libunitree_legged_sdk_${UNITREE_ARCH}_3_8_0.a)
if(NOT EXISTS ${UNITREE_SDK_3_3_1_LIB})
  message(FATAL_ERROR "legged_unitree_hw: ${UNITREE_SDK_3_3_1_LIB} missing (on the Jetson: ./setup_ranav.sh install)")
endif()
set(UNITREE_PLUGINS ${PROJECT_NAME}_3_3_1)
if(EXISTS ${UNITREE_SDK_3_8_0_LIB})
  list(APPEND UNITREE_PLUGINS ${PROJECT_NAME}_3_8_0)
else()
  message(WARNING "legged_unitree_hw: no SDK 3.8.0 for ${UNITREE_ARCH}, only the 3_3_1 plugin is built")
endif()
message(STATUS "legged_unitree_hw: Unitree SDK ${UNITREE_ARCH}, plugins ${UNITREE_PLUGINS}")

# --- 1. Shared Plugin Library for Unitree SDK 3.3.1 ---
add_library(${PROJECT_NAME}_3_3_1 SHARED ${SOURCE})
target_compile_definitions(${PROJECT_NAME}_3_3_1 PRIVATE UNITREE_SDK_3_3_1)
target_include_directories(${PROJECT_NAME}_3_3_1 PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_3_3_1 PRIVATE
        ${UNITREE_SDK_3_3_1_LIB}
        lcm
)
ament_target_dependencies(${PROJECT_NAME}_3_3_1 PUBLIC
        rclcpp hardware_interface pluginlib legged_hw sensor_msgs std_msgs
)

if(EXISTS ${UNITREE_SDK_3_8_0_LIB})
# --- 2. Shared Plugin Library for Unitree SDK 3.8.0 ---
add_library(${PROJECT_NAME}_3_8_0 SHARED ${SOURCE})
target_compile_definitions(${PROJECT_NAME}_3_8_0 PRIVATE UNITREE_SDK_3_8_0)
target_include_directories(${PROJECT_NAME}_3_8_0 PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_3_8_0 PRIVATE
        ${UNITREE_SDK_3_8_0_LIB}
)
ament_target_dependencies(${PROJECT_NAME}_3_8_0 PUBLIC
        rclcpp hardware_interface pluginlib legged_hw sensor_msgs std_msgs
)
endif()

pluginlib_export_plugin_description_file(hardware_interface legged_unitree_hw_plugins.xml)

#########################
###   CLANG TOOLING   ###
#########################
find_package(cmake_clang_tools QUIET)
if (cmake_clang_tools_FOUND)
    message(STATUS "Run clang tooling for target " ${PROJECT_NAME})
    add_clang_tooling(
            TARGETS ${UNITREE_PLUGINS}
            SOURCE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/include
            CT_HEADER_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/include
            CF_WERROR
    )
endif (cmake_clang_tools_FOUND)

#############
## Install ##
#############

install(TARGETS ${UNITREE_PLUGINS}
        EXPORT ${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
        )

# The 3.3.1 SDK is a shared library: install it next to the plugins so it is found at runtime
install(FILES ${UNITREE_SDK_3_3_1_LIB}
        DESTINATION lib
        )

install(DIRECTORY include/
        DESTINATION include
        FILES_MATCHING PATTERN "*.h"
        )

install(DIRECTORY config launch lib
        DESTINATION share/${PROJECT_NAME}
        )

#####################
## Ament Exporting ##
#####################

ament_export_include_directories(include)
ament_export_libraries(${UNITREE_PLUGINS})
ament_export_targets(${PROJECT_NAME})
ament_export_dependencies(rclcpp hardware_interface pluginlib legged_hw sensor_msgs std_msgs)

ament_package()