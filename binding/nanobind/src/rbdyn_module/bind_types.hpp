#pragma once

#include <RBDyn/Body.h>
#include <RBDyn/Jacobian.h>
#include <RBDyn/Joint.h>
#include <RBDyn/MultiBodyConfig.h>

#include <SpaceVecAlg/SpaceVecAlg>

#include <Eigen/Core>
#include <nanobind/nanobind.h>
#include <vector>

NB_MAKE_OPAQUE(std::vector<double>);
NB_MAKE_OPAQUE(std::vector<std::vector<double>>);
NB_MAKE_OPAQUE(std::vector<int>);
NB_MAKE_OPAQUE(std::vector<rbd::Body>);
NB_MAKE_OPAQUE(std::vector<rbd::Joint>);
NB_MAKE_OPAQUE(std::vector<sva::ForceVecd>);
NB_MAKE_OPAQUE(std::vector<sva::MotionVecd>);
NB_MAKE_OPAQUE(std::vector<sva::PTransformd>);
NB_MAKE_OPAQUE(std::vector<Eigen::MatrixXd>);
NB_MAKE_OPAQUE(std::vector<rbd::MultiBody>);
NB_MAKE_OPAQUE(std::vector<rbd::MultiBodyConfig>);
NB_MAKE_OPAQUE(std::vector<rbd::Block>);
