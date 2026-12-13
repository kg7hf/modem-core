# Copyright (C) 2026 Paul R. Decker (KG7HF)

# SPDX-License-Identifier: GPL-3.0-or-later
include(CMakePackageConfigHelpers)
install(TARGETS modem_core modem_common modem_m141 modem_api modem_runtime_options EXPORT ModemCoreTargets ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY modem/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/modem FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp")
install(EXPORT ModemCoreTargets NAMESPACE Modem:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ModemCore)
configure_package_config_file(cmake/ModemCoreConfig.cmake.in ${CMAKE_CURRENT_BINARY_DIR}/ModemCoreConfig.cmake INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ModemCore)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/ModemCoreConfigVersion.cmake COMPATIBILITY SameMinorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/ModemCoreConfig.cmake ${CMAKE_CURRENT_BINARY_DIR}/ModemCoreConfigVersion.cmake DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ModemCore)
install(FILES COPYING DESTINATION ${CMAKE_INSTALL_DATADIR}/licenses/ModemCore)
