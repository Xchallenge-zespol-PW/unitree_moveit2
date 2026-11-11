#----------------------------------------------------------------
# Generated CMake target import file for configuration "Debug".
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "unitree_arms::unitree_arms_core" for configuration "Debug"
set_property(TARGET unitree_arms::unitree_arms_core APPEND PROPERTY IMPORTED_CONFIGURATIONS DEBUG)
set_target_properties(unitree_arms::unitree_arms_core PROPERTIES
  IMPORTED_LINK_INTERFACE_LANGUAGES_DEBUG "CXX"
  IMPORTED_LOCATION_DEBUG "${_IMPORT_PREFIX}/lib/libunitree_arms_core.a"
  )

list(APPEND _IMPORT_CHECK_TARGETS unitree_arms::unitree_arms_core )
list(APPEND _IMPORT_CHECK_FILES_FOR_unitree_arms::unitree_arms_core "${_IMPORT_PREFIX}/lib/libunitree_arms_core.a" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
