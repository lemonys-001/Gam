cmake_minimum_required(VERSION 3.16)
project(ariFS VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Windows: keep windows.h from defining min/max macros (breaks std::min/max).
if(WIN32)
    add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN _USE_MATH_DEFINES)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

option(ARIFS_BUILD_APP "Build the full SDL/OpenGL application" ON)
option(ARIFS_HEADLESS_ONLY "Build only the simulation library + tests (no SDL)" OFF)
if(ARIFS_HEADLESS_ONLY)
    set(ARIFS_BUILD_APP OFF)
endif()

# ---------------------------------------------------------------------------
# Simulation core (platform independent, no external dependencies)
# ---------------------------------------------------------------------------
add_library(arifs_sim STATIC
    src/sim/airframe.cpp
    src/sim/systems.cpp
    src/sim/aircraft.cpp
    src/sim/world.cpp
    src/sim/savegame.cpp
)
target_include_directories(arifs_sim PUBLIC src)
if(MSVC)
    target_compile_options(arifs_sim PRIVATE /W3)
else()
    target_compile_options(arifs_sim PRIVATE -Wall -Wextra -Wno-unused-parameter)
endif()

if(NOT ANDROID)
    enable_testing()
    add_executable(ariFS-simtest tools/sim_test.cpp)
    target_link_libraries(ariFS-simtest PRIVATE arifs_sim)
    add_test(NAME sim COMMAND ariFS-simtest)
endif()

# ---------------------------------------------------------------------------
# Full native application (SDL3 windowing/input + OpenGL ES 3)                #
# ---------------------------------------------------------------------------
if(ARIFS_BUILD_APP)
    include(FetchContent)
    set(SDL_SHARED ON CACHE BOOL "" FORCE)
    set(SDL_STATIC OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(SDL
        GIT_REPOSITORY https://github.com/libsdl-org/SDL.git
        GIT_TAG release-3.2.30
    )
    FetchContent_MakeAvailable(SDL)

    set(ARIFS_APP_SOURCES
        src/app/main.cpp
        src/render/renderer.cpp
        src/render/gl_loader.cpp
        src/render/environment.cpp
        src/render/aircraft_model.cpp
        src/render/text.cpp
        src/ui/ui.cpp
        src/audio/audio.cpp
        src/input/input.cpp
    )

    if(ANDROID)
        # SDLactivity expects a shared library named "main".
        add_library(main SHARED ${ARIFS_APP_SOURCES})
        set_target_properties(main PROPERTIES OUTPUT_NAME main)
        target_link_libraries(main PRIVATE arifs_sim SDL3::SDL3 GLESv3)
        target_compile_definitions(main PRIVATE ARIFS_GLES=1)
        target_include_directories(main PRIVATE src third_party third_party/khronos)
        install(TARGETS main DESTINATION lib)
    else()
        add_executable(ariFS WIN32 ${ARIFS_APP_SOURCES})
        target_link_libraries(ariFS PRIVATE arifs_sim SDL3::SDL3)
        target_include_directories(ariFS PRIVATE src third_party third_party/khronos)
        if(WIN32)
            target_link_libraries(ariFS PRIVATE opengl32)
        elseif(APPLE)
            target_link_libraries(ariFS PRIVATE "-framework OpenGL" "-framework Cocoa")
        else()
            find_package(OpenGL QUIET)
            if(OpenGL_FOUND)
                target_link_libraries(ariFS PRIVATE OpenGL::GL)
            else()
                target_link_libraries(ariFS PRIVATE GL)
            endif()
        endif()

        # Copy SDL runtime next to the executable (Windows/Linux).
        add_custom_command(TARGET ariFS POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    $<TARGET_FILE:SDL3::SDL3> $<TARGET_FILE_DIR:ariFS>
            COMMENT "Copying SDL3 runtime next to ariFS")
        install(TARGETS ariFS RUNTIME DESTINATION bin)
        install(FILES $<TARGET_FILE:SDL3::SDL3> DESTINATION bin)
    endif()
endif()
