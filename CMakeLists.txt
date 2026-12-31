cmake_minimum_required(VERSION 3.16)
project(XQUGUI LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(IMGUI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/imgui")

# Core Dear ImGui + XQU FX static library
add_library(imgui STATIC
    "${IMGUI_DIR}/imgui.cpp"
    "${IMGUI_DIR}/imgui_demo.cpp"
    "${IMGUI_DIR}/imgui_draw.cpp"
    "${IMGUI_DIR}/imgui_fx.cpp"
    "${IMGUI_DIR}/imgui_tables.cpp"
    "${IMGUI_DIR}/imgui_widgets.cpp"
)

target_include_directories(imgui PUBLIC
    "${IMGUI_DIR}"
    "${IMGUI_DIR}/backends"
)

target_compile_definitions(imgui PUBLIC
    UNICODE
    _UNICODE
)

if(MSVC)
    target_compile_options(imgui PUBLIC /utf-8 /W3)
else()
    target_compile_options(imgui PRIVATE -Wall -Wextra -Wno-unused-parameter)
endif()

# Helper to configure standalone static runtime for MinGW executables
function(xqugui_configure_exe target_name)
    if(MINGW)
        target_link_options(${target_name} PRIVATE -static -static-libgcc -static-libstdc++)
    endif()
    set_target_properties(${target_name} PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
    )
endfunction()

# Win32 + DirectX 11 Example
add_executable(example_win32_directx11
    "${IMGUI_DIR}/examples/example_win32_directx11/main.cpp"
    "${IMGUI_DIR}/backends/imgui_impl_win32.cpp"
    "${IMGUI_DIR}/backends/imgui_impl_dx11.cpp"
)
target_link_libraries(example_win32_directx11 PRIVATE
    imgui
    d3d11
    d3dcompiler
    dxgi
    dwmapi
)
xqugui_configure_exe(example_win32_directx11)

# Win32 + OpenGL 3 Example
add_executable(example_win32_opengl3
    "${IMGUI_DIR}/examples/example_win32_opengl3/main.cpp"
    "${IMGUI_DIR}/backends/imgui_impl_win32.cpp"
    "${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp"
)
target_link_libraries(example_win32_opengl3 PRIVATE
    imgui
    opengl32
    gdi32
    dwmapi
)
xqugui_configure_exe(example_win32_opengl3)

# Win32 + Vulkan Example (uses VULKAN_SDK if installed, else bundled Khronos headers + system vulkan-1.dll)
set(XQUGUI_VULKAN_INCLUDE_DIR "")
if(DEFINED ENV{VULKAN_SDK} AND EXISTS "$ENV{VULKAN_SDK}/Include/vulkan/vulkan.h")
    set(XQUGUI_VULKAN_INCLUDE_DIR "$ENV{VULKAN_SDK}/Include")
elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/vulkan_headers/vulkan/vulkan.h")
    set(XQUGUI_VULKAN_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/vulkan_headers")
endif()

set(XQUGUI_VULKAN_LIB "")
if(DEFINED ENV{VULKAN_SDK} AND EXISTS "$ENV{VULKAN_SDK}/Lib/vulkan-1.lib")
    set(XQUGUI_VULKAN_LIB "$ENV{VULKAN_SDK}/Lib/vulkan-1.lib")
elseif(MINGW AND EXISTS "C:/Windows/System32/vulkan-1.dll")
    set(XQUGUI_VULKAN_LIB "C:/Windows/System32/vulkan-1.dll")
endif()

if(XQUGUI_VULKAN_INCLUDE_DIR AND XQUGUI_VULKAN_LIB)
    add_executable(example_win32_vulkan
        "${IMGUI_DIR}/examples/example_win32_vulkan/main.cpp"
        "${IMGUI_DIR}/backends/imgui_impl_win32.cpp"
        "${IMGUI_DIR}/backends/imgui_impl_vulkan.cpp"
    )
    target_include_directories(example_win32_vulkan PRIVATE "${XQUGUI_VULKAN_INCLUDE_DIR}")
    target_link_libraries(example_win32_vulkan PRIVATE
        imgui
        "${XQUGUI_VULKAN_LIB}"
        dwmapi
    )
    xqugui_configure_exe(example_win32_vulkan)
endif()
