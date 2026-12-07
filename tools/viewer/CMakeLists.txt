cmake_minimum_required(VERSION 3.16)
project(babble_viewer_codec C)

# Native GCF1 Rice decoder loaded by rice_decoder.py (libgraycodec.so / .dylib / graycodec.dll).
set(RICE_ENCODER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../components/rice_encoder")

add_library(graycodec SHARED graycodec/gray_decode.c)
target_include_directories(graycodec PRIVATE "${RICE_ENCODER_DIR}" "${RICE_ENCODER_DIR}/include")
set_target_properties(graycodec PROPERTIES
    C_STANDARD 11
    C_VISIBILITY_PRESET hidden
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
    # Keep the plain name on multi-config generators (Visual Studio puts outputs in Release/).
    LIBRARY_OUTPUT_DIRECTORY_RELEASE "${CMAKE_BINARY_DIR}"
    RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_BINARY_DIR}")
if(NOT MSVC)
    target_compile_options(graycodec PRIVATE -O2 -Wall -Wextra)
endif()
