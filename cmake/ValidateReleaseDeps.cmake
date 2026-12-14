# Fail during configuration rather than silently using a workstation's shared
# Pinocchio/yaml-cpp. The package audit also checks the final ELF DT_NEEDED.
foreach(_dependency IN ITEMS pinocchio::pinocchio_default pinocchio::pinocchio_parsers yaml-cpp::yaml-cpp
    ftxui::component ftxui::dom ftxui::screen)
  get_target_property(_location ${_dependency} IMPORTED_LOCATION_RELEASE)
  if(NOT _location)
    get_target_property(_location ${_dependency} IMPORTED_LOCATION)
  endif()
  string(FIND "${_location}" "${EC_GLOVE_DEPS_PREFIX}/" _prefix_index)
  if(NOT _prefix_index EQUAL 0 OR NOT _location MATCHES "\\.a$" OR _location MATCHES "\\.dll\\.a$")
    message(FATAL_ERROR "Release dependency ${_dependency} must be a private static archive: ${_location}")
  endif()
endforeach()
