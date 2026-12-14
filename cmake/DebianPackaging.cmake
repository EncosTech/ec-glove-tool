# Build both packages from one pinned source/submodule/resource set.
set(CPACK_GENERATOR DEB)
set(CPACK_DEB_COMPONENT_INSTALL ON)
set(CPACK_COMPONENTS_ALL core tool)
set(CPACK_PACKAGE_VERSION ${PROJECT_VERSION})
set(CPACK_PACKAGE_VENDOR Encos)
set(CPACK_PACKAGE_NAME ec-glove)
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "EcGlove SDK and calibration tool")
set(CPACK_PACKAGE_CONTACT "Encos Team <Sales002@encos.cn>")
set(CPACK_DEBIAN_PACKAGE_MAINTAINER "${CPACK_PACKAGE_CONTACT}")
set(CPACK_PACKAGING_INSTALL_PREFIX /usr)
set(CPACK_STRIP_FILES ON)
execute_process(COMMAND dpkg --print-architecture OUTPUT_VARIABLE EC_GLOVE_DEB_ARCH
  OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
file(STRINGS /etc/os-release _ec_glove_distro REGEX "^VERSION_CODENAME=")
string(REPLACE "VERSION_CODENAME=" "" EC_GLOVE_DISTRO "${_ec_glove_distro}")
string(REPLACE "\"" "" EC_GLOVE_DISTRO "${EC_GLOVE_DISTRO}")
if(NOT EC_GLOVE_DISTRO MATCHES "^(jammy|noble)$" OR NOT EC_GLOVE_DEB_ARCH MATCHES "^(amd64|arm64)$")
  message(FATAL_ERROR "Supported releases: Ubuntu jammy/noble, amd64/arm64")
endif()
set(CPACK_DEBIAN_CORE_PACKAGE_NAME libecglovecore)
set(CPACK_DEBIAN_CORE_PACKAGE_SECTION libs)
set(CPACK_DEBIAN_CORE_DESCRIPTION "EcGlove C++17 SDK, models and calibration defaults")
set(CPACK_DEBIAN_CORE_PACKAGE_SHLIBDEPS ON)
set(CPACK_DEBIAN_CORE_PACKAGE_GENERATE_SHLIBS ON)
set(CPACK_DEBIAN_CORE_PACKAGE_GENERATE_SHLIBS_POLICY ">=")
set(CPACK_DEBIAN_TOOL_PACKAGE_NAME ec-glove-tool)
set(CPACK_DEBIAN_TOOL_PACKAGE_SECTION utils)
set(CPACK_DEBIAN_TOOL_DESCRIPTION "EcGlove calibration UI, CLI and SOEM SDK examples")
set(CPACK_DEBIAN_TOOL_PACKAGE_SHLIBDEPS ON)
set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS_PRIVATE_DIRS "${CMAKE_BINARY_DIR}/src/ec_glove_core")
# Both DEBs use the release version. The SDK's shared library has its own ABI version.
math(EXPR _ec_glove_next_minor "${PROJECT_VERSION_MINOR} + 1")
set(CPACK_DEBIAN_TOOL_PACKAGE_DEPENDS
  "libecglovecore (>= ${PROJECT_VERSION}), libecglovecore (<< ${PROJECT_VERSION_MAJOR}.${_ec_glove_next_minor}.0), libcap2-bin")
# CPack resolves cross-component shlibs while staging; tool also has an explicit
# release range above, so it never depends on a host-installed development core.
set(CPACK_COMPONENT_TOOL_DEPENDS core)
set(CPACK_DEBIAN_ENABLE_COMPONENT_DEPENDS OFF)
foreach(_component IN ITEMS CORE TOOL)
  string(TOLOWER "${_component}" _lower)
  set(CPACK_DEBIAN_${_component}_PACKAGE_ARCHITECTURE "${EC_GLOVE_DEB_ARCH}")
  set(CPACK_DEBIAN_${_component}_FILE_NAME
    "${CPACK_DEBIAN_${_component}_PACKAGE_NAME}_${PROJECT_VERSION}_${EC_GLOVE_DEB_ARCH}_${EC_GLOVE_DISTRO}.deb")
endforeach()
# The Debian control archive requires these exact script names.
file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/debian/core ${CMAKE_CURRENT_BINARY_DIR}/debian/tool)
configure_file(packaging/core-postinst.in ${CMAKE_CURRENT_BINARY_DIR}/debian/core/postinst @ONLY)
configure_file(packaging/core-postrm.in ${CMAKE_CURRENT_BINARY_DIR}/debian/core/postrm @ONLY)
configure_file(packaging/tool-postinst.in ${CMAKE_CURRENT_BINARY_DIR}/debian/tool/postinst @ONLY)
configure_file(packaging/conffiles ${CMAKE_CURRENT_BINARY_DIR}/debian/core/conffiles COPYONLY)
set(CPACK_DEBIAN_CORE_PACKAGE_CONTROL_EXTRA
  "${CMAKE_CURRENT_BINARY_DIR}/debian/core/postinst;${CMAKE_CURRENT_BINARY_DIR}/debian/core/postrm;${CMAKE_CURRENT_BINARY_DIR}/debian/core/conffiles")
set(CPACK_DEBIAN_TOOL_PACKAGE_CONTROL_EXTRA "${CMAKE_CURRENT_BINARY_DIR}/debian/tool/postinst")
set(CPACK_DEBIAN_PACKAGE_CONTROL_STRICT_PERMISSION ON)
install(FILES resources/calibration/v2.yaml DESTINATION /etc/ec-glove/calibration COMPONENT core)
install(FILES packaging/deps.lock.json DESTINATION ${CMAKE_INSTALL_DATADIR}/doc/libecglovecore COMPONENT core)
install(FILES docs/deb-packaging.md DESTINATION ${CMAKE_INSTALL_DATADIR}/doc/libecglovecore COMPONENT core)
install(DIRECTORY "${EC_GLOVE_DEPS_PREFIX}/share/ec-glove-third-party/"
  DESTINATION ${CMAKE_INSTALL_DATADIR}/doc/libecglovecore/third-party COMPONENT core PATTERN "ftxui" EXCLUDE)
install(FILES "${EC_GLOVE_DEPS_PREFIX}/share/ec-glove-third-party/ftxui/LICENSE"
  DESTINATION ${CMAKE_INSTALL_DATADIR}/doc/ec-glove-tool/third-party/ftxui COMPONENT tool)
install(DIRECTORY thirdparty/SOEM/ DESTINATION ${CMAKE_INSTALL_DATADIR}/doc/ec-glove-tool/third-party/SOEM
  COMPONENT tool FILES_MATCHING PATTERN "LICENSE*" PATTERN "COPYING*" PATTERN ".git" EXCLUDE)
install(FILES thirdparty/cpp-httplib/LICENSE
  DESTINATION ${CMAKE_INSTALL_DATADIR}/doc/ec-glove-tool/third-party/cpp-httplib COMPONENT tool)
include(CPack)
