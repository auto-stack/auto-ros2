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
  # Publish the managed runtime after the package's ordinary install rules.
  string(CONFIGURE [=[
    execute_process(
      COMMAND "@Python3_EXECUTABLE@" -B "@bundle@/share/@PROJECT_NAME@/auto/application.py"
              install "@bundle@" "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}" "@PROJECT_NAME@"
      RESULT_VARIABLE status)
    if(NOT status STREQUAL "0")
      message(FATAL_ERROR "Auto ROS package publication failed: ${status}")
    endif()
    file(GLOB_RECURSE auto_files RELATIVE "@bundle@" "@bundle@/*")
    foreach(file IN LISTS auto_files)
      list(APPEND CMAKE_INSTALL_MANIFEST_FILES "${CMAKE_INSTALL_PREFIX}/${file}")
    endforeach()
  ]=] install_code @ONLY)
  if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.19)
    set_property(DIRECTORY PROPERTY AUTO_ROS_INSTALL "${install_code}")
    cmake_language(DEFER CALL _auto_ros2_publish)
  else()
    install(CODE "${install_code}")
  endif()
endfunction()

function(_auto_ros2_publish)
  get_property(code DIRECTORY PROPERTY AUTO_ROS_INSTALL)
  install(CODE "${code}")
endfunction()
