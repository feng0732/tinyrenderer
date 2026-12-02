# Depth quantization / equal-depth rule test suite (no third-party framework).
add_executable(depth_tests
    test_depth.cpp
    ${CMAKE_SOURCE_DIR}/our_gl.cpp
    ${CMAKE_SOURCE_DIR}/tgaimage.cpp
)

target_include_directories(depth_tests PRIVATE ${CMAKE_SOURCE_DIR})

if(OpenMP_CXX_FOUND)
    target_link_libraries(depth_tests PRIVATE OpenMP::OpenMP_CXX)
endif()

add_test(NAME depth_tests COMMAND depth_tests)

# Cross-compiler / cross-flag determinism check: builds the same suite with
# gcc/clang at -O0/-O2/-ffast-math and diffs the canonical decision trace.
find_program(BASH_EXECUTABLE NAMES bash)
if(BASH_EXECUTABLE)
    add_test(NAME depth_flag_matrix
             COMMAND ${BASH_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/check_flags.sh)
    set_tests_properties(depth_flag_matrix PROPERTIES TIMEOUT 300)
endif()
