# Include from an ament_cmake project after project() and before ament_package().
function(auto_ros2_applications source_dir)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(sdk "${CMAKE_CURRENT_FUNCTION_LIST_DIR}")
  set(bundle "${CMAKE_CURRENT_BINARY_DIR}/auto_bundle")
  add_custom_target(auto_applications ALL
    COMMAND "${Python3_EXECUTABLE}" -B "${sdk}/application.py" build "${sdk}"
            "${source_dir}" "${bundle}" "${PROJECT_NAME}"
    VERBATIM)
  install(DIRECTORY "${bundle}/" DESTINATION . USE_SOURCE_PERMISSIONS)
endfunction()
