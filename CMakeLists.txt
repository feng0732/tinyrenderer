cmake_minimum_required(VERSION 3.12...3.26)

get_property(is_multi_config GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
if(NOT is_multi_config AND NOT (CMAKE_BUILD_TYPE OR DEFINED ENV{CMAKE_BUILD_TYPE}))
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Release default")
endif()

project(tinyrenderer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)

option(iwyu "Run include-what-you-use")
if(iwyu)
  find_program(IWYU_EXE NAMES include-what-you-use REQUIRED)
  set(CMAKE_CXX_INCLUDE_WHAT_YOU_USE ${IWYU_EXE})
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU|Intel")
  add_compile_options(-Wall)
endif()

find_package(OpenMP COMPONENTS CXX)

set(SOURCES main.cpp our_gl.cpp model.cpp tgaimage.cpp)

add_executable(${PROJECT_NAME} ${SOURCES})
target_link_libraries(${PROJECT_NAME} PRIVATE $<$<BOOL:${OpenMP_CXX_FOUND}>:OpenMP::OpenMP_CXX>)

# Behavioural tests for perspective-correct UV interpolation and wrap-aware
# texture sampling (tests/test_texture.cpp, self-contained, no external framework).
option(BUILD_TEXTURE_TESTS "Build texture/rasterizer behaviour tests" ON)
if(BUILD_TEXTURE_TESTS)
  enable_testing()
  add_executable(texture_tests tests/test_texture.cpp our_gl.cpp tgaimage.cpp model.cpp)
  target_include_directories(texture_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  if(OpenMP_CXX_FOUND)
    target_link_libraries(texture_tests PRIVATE OpenMP::OpenMP_CXX)
  endif()
  add_test(NAME texture_behavior
           COMMAND texture_tests
           WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
endif()

file(GENERATE OUTPUT .gitignore CONTENT "*")
