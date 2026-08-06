# glfw.cmake -- provide the `glfw` target for the optional native viewer.
#
# Only included when BIOMECH_BUILD_VIEWER=ON, so headless builds never need GLFW
# or OpenGL development files. Resolution order:
#   1. A system/vcpkg GLFW (find_package(glfw3)) if present -- fastest.
#   2. Otherwise fetch and build GLFW pinned to the version MuJoCo's own
#      `simulate` app uses (3.4), matching the pinned prebuilt MuJoCo. This mirrors
#      MuJoCo's FindOrFetch(glfw) approach without vendoring a second copy.
#
# GLFW is built as a static lib with its docs/tests/examples disabled. OpenGL is
# provided by the system; GLFW pulls in the platform GL loader.

if(TARGET glfw)
    return()
endif()

find_package(glfw3 3.3 QUIET)
if(glfw3_FOUND)
    message(STATUS "GLFW: system package (glfw3 ${glfw3_VERSION})")
    return()
endif()

set(BIOMECH_GLFW_VERSION "3.4" CACHE STRING "GLFW git tag to fetch for the viewer")

include(FetchContent)
set(GLFW_BUILD_DOCS     OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL        OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    glfw
    GIT_REPOSITORY https://github.com/glfw/glfw.git
    GIT_TAG        ${BIOMECH_GLFW_VERSION}
    GIT_SHALLOW    TRUE)
FetchContent_MakeAvailable(glfw)

message(STATUS "GLFW: fetched and built from source (tag ${BIOMECH_GLFW_VERSION})")
