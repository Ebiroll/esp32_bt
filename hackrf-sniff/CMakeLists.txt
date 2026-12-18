#top dir cmake project

cmake_minimum_required(VERSION 3.5)
project (btle_all)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

option(CLASSIC_ONLY "Build only the offline BR/EDR header decoder" OFF)
add_executable(classic_rx btle-tools/src/classic_rx.c)
install(TARGETS classic_rx RUNTIME DESTINATION bin)
if(CLASSIC_ONLY)
  return()
endif()

add_subdirectory(btle-tools)

########################################################################
# Create uninstall target
########################################################################

configure_file(
    ${PROJECT_SOURCE_DIR}/cmake/cmake_uninstall.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake
@ONLY)


add_custom_target(uninstall
    ${CMAKE_COMMAND} -P ${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake
)
