# ariFS Android native build: drives the top-level CMake project, which
# builds libmain.so (SDLActivity entry point) linked against SDL3 + GLESv3.
cmake_minimum_required(VERSION 3.16)
project(ariFSAndroid C CXX)
# packaging/android/app/src/main/cpp -> repo root is six directories up.
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../../../../ ${CMAKE_CURRENT_BINARY_DIR}/ariFS-root)
