# Include from an ament_cmake project after project() and before ament_package().
function(auto_ros2_applications source_dir)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(sdk "${CMAKE_CURRENT_FUNCTION_LIST_DIR}")
  set(bundle "${CMAKE_CURRENT_BINARY_DIR}/auto_bundle")
  if(ARGC EQUAL 3 AND ARGV1 STREQUAL "BINDINGS")
    get_filename_component(selection "${ARGV2}" ABSOLUTE)
    if(NOT selection STREQUAL "${CMAKE_CURRENT_SOURCE_DIR}/ros2.bindings.json")
      message(FATAL_ERROR "expected ros2.bindings.json beside package.xml")
    endif()
    add_custom_target(auto_applications ALL
      COMMAND "${CMAKE_COMMAND}" -E env "PYTHONPATH=${sdk}/..:$ENV{PYTHONPATH}"
              "${Python3_EXECUTABLE}" -B -m auto_ros2.endpoints build
              "${CMAKE_CURRENT_SOURCE_DIR}" "${source_dir}" "${bundle}" "${PROJECT_NAME}"
      VERBATIM)
  elseif(ARGC EQUAL 1)
    add_custom_target(auto_applications ALL
      COMMAND "${Python3_EXECUTABLE}" -B "${sdk}/application.py" build "${sdk}"
              "${source_dir}" "${bundle}" "${PROJECT_NAME}"
      VERBATIM)
  else()
    message(FATAL_ERROR "expected source_dir [BINDINGS ros2.bindings.json]")
  endif()
  install(DIRECTORY "${bundle}/" DESTINATION . USE_SOURCE_PERMISSIONS)
endfunction()
