set(TEST_TARGETS
  test_regulated_pp
  test_dwpp_functions
  test_regulation_functions
  test_geometry_utils
  test_path_utils
)

find_package(GTest REQUIRED)

foreach(test ${TEST_TARGETS})
  add_executable(${test} ${test}.cpp)
  target_link_libraries(${test}
    PRIVATE
      ${PROJECT_NAME}
      GTest::GTest
      GTest::Main
  )
  if(${test} STREQUAL "test_regulated_pp" OR ${test} STREQUAL "test_path_utils")
    target_sources(${test} PRIVATE path_utils/path_utils.cpp)
    target_include_directories(${test} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  endif()
  include(GoogleTest)
  gtest_discover_tests(${test})
endforeach()
