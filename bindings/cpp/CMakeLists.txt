cmake_minimum_required(VERSION 3.16)
project(robotcraft_cpp_example LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# El ejemplo funciona tanto dentro del repositorio como en el SDK empaquetado.
get_filename_component(_HERE "${CMAKE_CURRENT_LIST_DIR}" ABSOLUTE)
get_filename_component(_PARENT "${_HERE}/.." ABSOLUTE)

if(EXISTS "${_PARENT}/include/robotcraft_core.h")
    set(_DEFAULT_INCLUDE "${_PARENT}/include")
    set(_DEFAULT_LIB "${_PARENT}/lib")
else()
    get_filename_component(_ROOT "${_HERE}/../.." ABSOLUTE)
    set(_DEFAULT_INCLUDE "${_ROOT}/crates/core/include")
    set(_DEFAULT_LIB "${_ROOT}/target/release")
endif()

set(ROBOTCRAFT_INCLUDE "${_DEFAULT_INCLUDE}"
    CACHE PATH "Directorio que contiene robotcraft_core.h")
set(ROBOTCRAFT_LIB_DIR "${_DEFAULT_LIB}"
    CACHE PATH "Directorio que contiene librobotcraft_core.so/.dylib")

add_executable(example example.cpp)
target_include_directories(example PRIVATE "${ROBOTCRAFT_INCLUDE}")
target_link_directories(example PRIVATE "${ROBOTCRAFT_LIB_DIR}")

if(WIN32 AND EXISTS "${ROBOTCRAFT_LIB_DIR}/robotcraft_core.dll.lib")
    # En Windows es más sencillo enlazar la import library y copiar la DLL.
    target_link_libraries(example PRIVATE "${ROBOTCRAFT_LIB_DIR}/robotcraft_core.dll.lib")
    add_custom_command(TARGET example POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${ROBOTCRAFT_LIB_DIR}/robotcraft_core.dll"
            "$<TARGET_FILE_DIR:example>")
else()
    target_link_libraries(example PRIVATE robotcraft_core)
endif()

if(APPLE)
    set_target_properties(example PROPERTIES
        BUILD_RPATH "@loader_path;${ROBOTCRAFT_LIB_DIR}")
elseif(UNIX)
    set_target_properties(example PROPERTIES
        BUILD_RPATH "$ORIGIN;${ROBOTCRAFT_LIB_DIR}")
endif()
