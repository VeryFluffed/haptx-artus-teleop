# Builds haptx_sender.exe against the installed HaptX SDK (adapted from HaptX's CppStarterProject).
#
#   cmake -S . -B build -G "Visual Studio 17 2022" -A x64
#   cmake --build build --config Release
#
# Output: build/Release/haptx_sender.exe

cmake_minimum_required(VERSION 3.15)
project(haptx_sender CXX)

# The HaptX SDK requires C++17.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT DEFINED ENV{HAPTX_SDK_HOME})
  message(FATAL_ERROR "HAPTX_SDK_HOME is not set. Reinstall the HaptX SDK or set it to the SDK folder.")
endif()
file(TO_CMAKE_PATH "$ENV{HAPTX_SDK_HOME}" HAPTX_SDK_HOME)

add_executable(haptx_sender main.cpp)
target_include_directories(haptx_sender PRIVATE ${HAPTX_SDK_HOME}/Include)

# Multi-config generators (Visual Studio) pick Debug/Release libs at build time.
target_link_libraries(haptx_sender PRIVATE
  ${HAPTX_SDK_HOME}/Lib/$<IF:$<CONFIG:Debug>,Debug,Release>/HaptxApi.lib
  ${HAPTX_SDK_HOME}/Lib/$<IF:$<CONFIG:Debug>,Debug,Release>/openvr_api.lib
  wsock32.lib ws2_32.lib Iphlpapi.lib
)
target_compile_definitions(haptx_sender PRIVATE _USE_MATH_DEFINES _MBCS NOMINMAX WIN32_LEAN_AND_MEAN)
target_compile_options(haptx_sender PRIVATE /wd4251)

# The static HaptxApi.lib still loads openvr_api.dll at runtime.
add_custom_command(TARGET haptx_sender POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
          "${HAPTX_SDK_HOME}/ThirdParty/OpenVR/openvr_api.dll" "$<TARGET_FILE_DIR:haptx_sender>")
