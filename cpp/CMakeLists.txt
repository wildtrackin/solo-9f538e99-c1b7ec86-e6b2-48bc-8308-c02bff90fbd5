cmake_minimum_required(VERSION 3.16)
project(bearing_solver LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

add_library(bearing SHARED
    src/bearing_core.cpp
    src/bearing_api.cpp
)
target_include_directories(bearing PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_compile_options(bearing PRIVATE -O3 -Wall -Wextra)
set_target_properties(bearing PROPERTIES
    OUTPUT_NAME bearing
    VERSION 1.0.0
    SOVERSION 1
    C_VISIBILITY_PRESET default
    CXX_VISIBILITY_PRESET default
)

add_library(bearing_static STATIC
    src/bearing_core.cpp
    src/bearing_api.cpp
)
target_include_directories(bearing_static PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_compile_options(bearing_static PRIVATE -O3 -Wall -Wextra)
set_target_properties(bearing_static PROPERTIES OUTPUT_NAME bearing_static)

add_executable(bearing_cli src/cli.cpp)
target_link_libraries(bearing_cli PRIVATE bearing)
set_target_properties(bearing_cli PROPERTIES
    BUILD_RPATH "$ORIGIN"
    INSTALL_RPATH "$ORIGIN"
)

include(GNUInstallDirs)
install(TARGETS bearing bearing_static bearing_cli
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(FILES include/bearing/bearing.h
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/bearing)
