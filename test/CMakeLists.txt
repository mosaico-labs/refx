include(FetchContent)

# For other versions, see: https://github.com/google/googletest/releases
FetchContent_Declare(
  googletest
  URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
)

FetchContent_MakeAvailable(googletest)

include(GoogleTest)

include_directories("../include/")

# Add a test file to test suite
add_executable(test_example test_example.cpp)
target_link_libraries(test_example PRIVATE refx GTest::gtest_main)
gtest_discover_tests(test_example)

add_executable(doc_test_code doc_test_code/main.cpp)
target_link_libraries(doc_test_code PRIVATE refx)
# Run the code of the documentation pages: an example that stops compiling or crashes fails CI.
add_test(NAME doc_examples COMMAND doc_test_code)



# ------------------------------------------------------------------------------------------------
# Compile-time safety: every source in compile_fail/ must be REJECTED by the compiler, and for the
# expected reason (the test passes only if the build output contains the given diagnostic).
# The targets are excluded from the normal build: CTest builds each one in isolation.
# ------------------------------------------------------------------------------------------------
set(REFX_COMPILE_FAIL_CASES
    "imu_to_camera_cast|re-labels the axes of the SAME physical frame"
    "imu_to_frd_cast|re-labels the axes of the SAME physical frame"
    "wa_to_ned_cast|re-labels the axes of the SAME physical frame"
    "ned_to_frd_cast|re-labels the axes of the SAME physical frame"
    "drone_mix_cast|re-labels the axes of the SAME physical frame"
    "datum_mix_cast|re-labels the axes of the SAME physical frame"
    "lla_to_ecef_cast|Same physical frame, different family"
    "aer_to_ned_cast|Same physical frame, different family"
    "ned_to_enu_transform|this is a re-labeling of the axes. Use frame_cast"
    "aer_to_frd_transform|converts between conventions of the SAME physical frame"
    "msl_to_ecef_transform|No model available in the instance"
    "origin_datum_mismatch|Point, origin and local frame must refer to the same datum"
    "different_origins_add|allowed only for object in the same frame"
    "local_level_coordinate|not allowed on a frame without a fixed origin"
    "left_handed_axes|Cartesian frames must be right-handed"
    "degenerate_axes|Degenerate axes"
    "mixed_family_axes|must belong to the same family"
    "cross_on_lla|only allowed for Cartesian frames"
    "rotation_on_lla|Rotation operator is only allowed for Cartesian frames"
    "not_a_frame|Not a refx frame"
)

if(CMAKE_CONFIGURATION_TYPES)
    set(REFX_COMPILE_FAIL_CONFIG --config $<CONFIG>)
endif()

foreach(entry IN LISTS REFX_COMPILE_FAIL_CASES)
    string(REPLACE "|" ";" parts "${entry}")
    list(GET parts 0 case_name)
    list(GET parts 1 expected)
    add_executable(compile_fail_${case_name} EXCLUDE_FROM_ALL compile_fail/${case_name}.cpp)
    target_link_libraries(compile_fail_${case_name} PRIVATE refx)
    set_target_properties(compile_fail_${case_name} PROPERTIES EXCLUDE_FROM_DEFAULT_BUILD TRUE)
    add_test(NAME compile_fail.${case_name}
             COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR}
                     --target compile_fail_${case_name} ${REFX_COMPILE_FAIL_CONFIG})
    set_tests_properties(compile_fail.${case_name} PROPERTIES
                         PASS_REGULAR_EXPRESSION "${expected}"
                         LABELS compile_fail)
endforeach()
