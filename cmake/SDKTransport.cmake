include(CMakePackageConfigHelpers)
set_target_properties(soem PROPERTIES OUTPUT_NAME ec_glove_soem EXPORT_NAME transport POSITION_INDEPENDENT_CODE ON)
set_target_properties(ec_glove_soem_adapter PROPERTIES EXPORT_NAME adapter POSITION_INDEPENDENT_CODE ON)
install(TARGETS ec_glove_soem_adapter soem EXPORT ec_glove_soemTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}/ec-glove COMPONENT tool)
install(FILES src/adapters/soem/soem_master.h
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ec_glove/soem COMPONENT tool)
install(EXPORT ec_glove_soemTargets NAMESPACE ec_glove_soem::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ec_glove_soem COMPONENT tool)
configure_package_config_file(cmake/ec_glove_soemConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/ec_glove_soemConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ec_glove_soem)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/ec_glove_soemConfig.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ec_glove_soem COMPONENT tool)
install(DIRECTORY examples/ DESTINATION ${CMAKE_INSTALL_DATADIR}/doc/ec-glove-tool/examples
  COMPONENT tool FILES_MATCHING PATTERN "*.cpp" PATTERN "*.h" PATTERN CMakeLists.txt PATTERN README.md)
