#
# Copyright 2012-2026 CNRS-UM LIRMM, CNRS-AIST JRL
#

set(
  SOURCES
  MultiBodyGraph.cpp
  MultiBody.cpp
  MultiBodyConfig.cpp
  FK.cpp
  FV.cpp
  FA.cpp
  Jacobian.cpp
  ID.cpp
  IK.cpp
  IS.cpp
  FD.cpp
  NumericalIntegration.cpp
  CoM.cpp
  Momentum.cpp
  ZMP.cpp
  IDIM.cpp
  VisServo.cpp
  Coriolis.cpp
)
set(
  HEADERS
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/Body.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/Joint.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/MultiBodyGraph.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/MultiBody.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/MultiBodyConfig.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/FK.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/FV.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/FA.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/Jacobian.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/ID.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/IK.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/IS.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/FD.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/NumericalIntegration.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/EulerIntegration.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/CoM.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/Momentum.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/ZMP.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/IDIM.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/VisServo.h
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/util.hh
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/util.hxx
  ${PROJECT_SOURCE_DIR}/src/RBDyn/RBDyn/Coriolis.h
)

add_library(RBDyn SHARED)
target_compile_features(RBDyn PUBLIC cxx_std_17)
target_sources(RBDyn PRIVATE ${SOURCES})
jrl_target_headers(RBDyn PUBLIC HEADERS ${HEADERS} BASE_DIRS ${PROJECT_SOURCE_DIR}/src/RBDyn)
target_include_directories(
  RBDyn
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(RBDyn PUBLIC SpaceVecAlg::SpaceVecAlg)
# XXX: will this work with v2
if(BUILD_SHARED_LIBS)
  set_target_properties(RBDyn PROPERTIES COMPILE_FLAGS "-DRBDYN_EXPORTS")
else()
  target_compile_definitions(RBDyn PUBLIC "-DRBDYN_STATIC")
endif()
set_target_properties(
  RBDyn
  PROPERTIES SOVERSION ${PROJECT_VERSION_MAJOR} VERSION ${PROJECT_VERSION}
)

jrl_target_generate_config_header(RBDyn PUBLIC VERSION ${PROJECT_VERSION})
jrl_target_generate_deprecated_header(RBDyn PUBLIC)
jrl_add_export_component(NAME RBDyn TARGETS RBDyn)
# install( TARGETS RBDyn EXPORT "${TARGETS_EXPORT_NAME}" LIBRARY DESTINATION
# "${CMAKE_INSTALL_LIBDIR}" ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
# RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}") install(FILES ${HEADERS}
# DESTINATION ${INCLUDE_INSTALL_DESTINATION})
