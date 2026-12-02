cmake_minimum_required(VERSION 3.16)
project(RenderLab CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(SRC
    src/main.cpp
    src/core/texture.cpp
    src/render/raster.cpp
    src/sim/cloth.cpp
    src/sim/water.cpp
    src/scenes/cloth_scene.cpp
    src/scenes/water_scene.cpp
)

add_executable(RenderLab ${SRC})

target_include_directories(RenderLab PRIVATE src)

if (MSVC)
    target_compile_options(RenderLab PRIVATE /O2 /fp:fast /W3 /utf-8 /permissive-)
    target_compile_definitions(RenderLab PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX WIN32_LEAN_AND_MEAN)
    target_link_libraries(RenderLab PRIVATE user32 gdi32)
    set_property(TARGET RenderLab PROPERTY VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
else()
    target_compile_options(RenderLab PRIVATE -O2 -ffast-math -Wall)
endif()

# 输出目录统一到 build/bin
set_target_properties(RenderLab PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/bin"
    RUNTIME_OUTPUT_DIRECTORY_DEBUG "${CMAKE_SOURCE_DIR}/bin"
    RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_SOURCE_DIR}/bin"
)
