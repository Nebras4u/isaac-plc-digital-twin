#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "robot_supervised_control::robot_supervised_control" for configuration ""
set_property(TARGET robot_supervised_control::robot_supervised_control APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(robot_supervised_control::robot_supervised_control PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/librobot_supervised_control.so"
  IMPORTED_SONAME_NOCONFIG "librobot_supervised_control.so"
  )

list(APPEND _cmake_import_check_targets robot_supervised_control::robot_supervised_control )
list(APPEND _cmake_import_check_files_for_robot_supervised_control::robot_supervised_control "${_IMPORT_PREFIX}/lib/librobot_supervised_control.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
