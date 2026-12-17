#include <RBDyn/CoM.h>
#include <RBDyn/Coriolis.h>
#include <RBDyn/EulerIntegration.h>
#include <RBDyn/FA.h>
#include <RBDyn/FD.h>
#include <RBDyn/FK.h>
#include <RBDyn/FV.h>
#include <RBDyn/ID.h>
#include <RBDyn/IDIM.h>
#include <RBDyn/IK.h>
#include <RBDyn/Jacobian.h>
#include <RBDyn/Momentum.h>
#include <RBDyn/MultiBodyConfig.h>
#include <RBDyn/NumericalIntegration.h>
#include <RBDyn/VisServo.h>
#include <RBDyn/ZMP.h>

#include "bind_types.hpp"
#include <limits>
#include <nanobind/eigen/dense.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/bind_vector.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace nb::literals;

void bind_Algorithms(nb::module_ & m)
{
  using namespace rbd;
  auto block = nb::class_<Block>(m, "Block");
  block.def(nb::init<>())
      .def(nb::init<Eigen::DenseIndex, Eigen::DenseIndex, Eigen::DenseIndex>(), "startDof"_a, "startJac"_a, "length"_a)
      .def_rw("startDof", &Block::startDof)
      .def_rw("startJac", &Block::startJac)
      .def_rw("length", &Block::length);
  nb::bind_vector<std::vector<Block>>(m, "Blocks");

  auto ik = nb::class_<InverseKinematics>(m, "InverseKinematics");
  ik.def(nb::init<const MultiBody &, int>(), "mb"_a, "efIndex"_a)
      .def("inverseKinematics", &InverseKinematics::inverseKinematics)
      .def("sInverseKinematics", &InverseKinematics::sInverseKinematics)
      .def_rw("max_iterations", &InverseKinematics::max_iterations_)
      .def_rw("lambda", &InverseKinematics::lambda_)
      .def_rw("threshold", &InverseKinematics::threshold_)
      .def_rw("almost_zero", &InverseKinematics::almost_zero_);

  m.def(
      "imagePointJacobian",
      [](const Eigen::Vector2d & point, double depth)
      {
        Eigen::Matrix<double, 2, 6> jac;
        rbd::imagePointJacobian(point, depth, jac);
        return jac;
      },
      "point"_a, "depthEstimate"_a);
  m.def(
      "imagePointJacobian",
      [](const Eigen::Vector3d & point)
      {
        Eigen::Matrix<double, 2, 6> jac;
        rbd::imagePointJacobian(point, jac);
        return jac;
      },
      "point"_a);
  m.def(
      "imagePointJacobianDot",
      [](const Eigen::Vector2d & point, const Eigen::Vector2d & speed, double depth, double depthDot)
      {
        Eigen::Matrix<double, 2, 6> jac;
        rbd::imagePointJacobianDot(point, speed, depth, depthDot, jac);
        return jac;
      },
      "imagePoint"_a, "imagePointSpeed"_a, "depth"_a, "depthDot"_a);
  m.def(
      "poseJacobian",
      [](const Eigen::Matrix3d & rotation)
      {
        Eigen::Matrix<double, 6, 6> jac;
        rbd::poseJacobian(rotation, jac);
        return jac;
      },
      "rotation"_a);
  m.def(
      "depthDotJacobian",
      [](const Eigen::Vector2d & speed, double depth)
      {
        Eigen::Matrix<double, 1, 6> jac;
        rbd::depthDotJacobian(speed, depth, jac);
        return jac;
      },
      "imagePointSpeed"_a, "depthEstimate"_a);
  m.def(
      "getAngleAxis",
      [](const Eigen::Matrix3d & rotation)
      {
        double angle;
        Eigen::Vector3d axis;
        rbd::getAngleAxis(rotation, angle, axis);
        return nb::make_tuple(angle, axis);
      },
      "rotation"_a);
  m.def(
      "getSkewSym",
      [](const Eigen::Vector3d & vector)
      {
        Eigen::Matrix3d matrix;
        rbd::getSkewSym(vector, matrix);
        return matrix;
      },
      "vector"_a);

  m.def("SO3Integration", &rbd::SO3Integration, "qi"_a, "wi"_a, "wD"_a, "step"_a, "relEps"_a = 1e-12,
        "absEps"_a = std::numeric_limits<double>::epsilon(), "breakOnWarning"_a = false);
  m.def(
      "jointIntegration",
      [](Joint::Type type, const std::vector<double> & alpha, const std::vector<double> & alphaD, double step,
         double prec)
      {
        std::vector<double> q;
        switch(type)
        {
          case Joint::Rev:
          case Joint::Prism:
            q.resize(1);
            break;
          case Joint::Planar:
            q.resize(3);
            break;
          case Joint::Cylindrical:
            q.resize(2);
            break;
          case Joint::Free:
          case Joint::Spherical:
            q.resize(type == Joint::Free ? 7 : 4);
            q[0] = 1.0;
            break;
          case Joint::Fixed:
          default:
            break;
        }
        rbd::jointIntegration(type, alpha, alphaD, step, q, prec);
        return q;
      },
      "type"_a, "alpha"_a, "alphaD"_a, "step"_a, "prec"_a = 1e-10);
  m.def("integration", &rbd::integration, "mb"_a, "mbc"_a, "step"_a, "prec"_a = 1e-10);
  m.def("sIntegration", &rbd::sIntegration, "mb"_a, "mbc"_a, "step"_a, "prec"_a = 1e-10);

  m.def("computeCentroidalZMPNoGravity", &rbd::computeCentroidalZMPNoGravity);
  m.def("computeCentroidalZMPComplete", &rbd::computeCentroidalZMPComplete);

  auto converter = nb::class_<ConfigConverter>(m, "ConfigConverter");
  converter.def(nb::init<const MultiBody &, const MultiBody &>(), "from"_a, "to"_a)
      .def(nb::init<const ConfigConverter &>())
      .def("convert", &ConfigConverter::sConvert, "from"_a, "to"_a)
      .def("convertJoint",
           nb::overload_cast<const std::vector<double> &>(&ConfigConverter::convertJoint<double>, nb::const_), "from"_a)
      .def("convertJoint",
           nb::overload_cast<const std::vector<std::vector<double>> &>(
               &ConfigConverter::convertJoint<std::vector<double>>, nb::const_),
           "from"_a);

  auto jac = nb::class_<Jacobian>(m, "Jacobian");
  jac.def(nb::init<>())
      .def(nb::init<const Jacobian &>())
      .def(
          "__init__",
          [](Jacobian * self, const MultiBody & mb, const std::string & bodyName, nb::object point)
          {
            if(point.is_none())
            {
              new(self) Jacobian(mb, bodyName, Eigen::Vector3d::Zero());
              return;
            }
            auto values = nb::cast<nb::sequence>(point);
            if(nb::len(values) != 3) throw std::invalid_argument("Jacobian point must have exactly 3 elements");
            Eigen::Vector3d p;
            for(size_t i = 0; i < 3; ++i) p[static_cast<Eigen::Index>(i)] = nb::cast<double>(values[i]);
            new(self) Jacobian(mb, bodyName, p);
          },
          "mb"_a, "bodyName"_a, "point"_a = nb::none())
      .def(
          "__init__",
          [](Jacobian * self, const MultiBody & mb, const std::string & bodyName, const std::string & refBodyName,
             nb::object point)
          {
            Eigen::Vector3d p = Eigen::Vector3d::Zero();
            if(!point.is_none())
            {
              auto values = nb::cast<nb::sequence>(point);
              if(nb::len(values) != 3) throw std::invalid_argument("Jacobian point must have exactly 3 elements");
              for(size_t i = 0; i < 3; ++i) p[static_cast<Eigen::Index>(i)] = nb::cast<double>(values[i]);
            }
            new(self) Jacobian(mb, bodyName, refBodyName, p);
          },
          "mb"_a, "bodyName"_a, "refBodyName"_a, "point"_a = nb::none())
      .def("jacobian", nb::overload_cast<const MultiBody &, const MultiBodyConfig &>(&Jacobian::jacobian))
      .def("jacobian",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &, const sva::PTransformd &>(&Jacobian::jacobian))
      .def("jacobianDot", &Jacobian::jacobianDot)
      .def("bodyJacobian", &Jacobian::bodyJacobian)
      .def("bodyJacobianDot", &Jacobian::bodyJacobianDot)
      .def("vectorJacobian", &Jacobian::vectorJacobian)
      .def("vectorBodyJacobian", &Jacobian::vectorBodyJacobian)
      .def("translateJacobian", &Jacobian::translateJacobian)
      .def("translateBodyJacobian", &Jacobian::translateBodyJacobian)
      .def("fullJacobian", &Jacobian::fullJacobian)
      .def("addFullJacobian",
           nb::overload_cast<const MultiBody &, const Eigen::Ref<const Eigen::MatrixXd> &, Eigen::MatrixXd &>(
               &Jacobian::addFullJacobian, nb::const_))
      .def("addFullJacobian",
           nb::overload_cast<const Blocks &, const Eigen::Ref<const Eigen::MatrixXd> &, Eigen::MatrixXd &>(
               &Jacobian::addFullJacobian, nb::const_))
      .def("expand", &Jacobian::expand)
      .def("expandAdd",
           nb::overload_cast<const MultiBody &, const Eigen::Ref<const Eigen::MatrixXd> &, Eigen::MatrixXd &>(
               &Jacobian::expandAdd, nb::const_))
      .def("expandAdd", nb::overload_cast<const Blocks &, const Eigen::Ref<const Eigen::MatrixXd> &, Eigen::MatrixXd &>(
                            &Jacobian::expandAdd, nb::const_))
      .def("compactPath", &Jacobian::compactPath)
      .def("subMultiBody", &Jacobian::subMultiBody)
      .def("jointsPath", &Jacobian::jointsPath)
      .def("dof", &Jacobian::dof)
      .def("point", nb::overload_cast<>(&Jacobian::point, nb::const_))
      .def("point", nb::overload_cast<const Eigen::Vector3d &>(&Jacobian::point))
      .def("velocity", nb::overload_cast<const MultiBody &, const MultiBodyConfig &>(&Jacobian::velocity, nb::const_))
      .def("velocity", nb::overload_cast<const MultiBody &, const MultiBodyConfig &, const sva::PTransformd &>(
                           &Jacobian::velocity, nb::const_))
      .def("bodyVelocity", &Jacobian::bodyVelocity)
      .def("normalAcceleration",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &>(&Jacobian::normalAcceleration, nb::const_))
      .def("normalAcceleration", nb::overload_cast<const MultiBody &, const MultiBodyConfig &, const sva::PTransformd &,
                                                   const sva::MotionVecd &>(&Jacobian::normalAcceleration, nb::const_))
      .def("normalAcceleration",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &, const std::vector<sva::MotionVecd> &>(
               &Jacobian::normalAcceleration, nb::const_))
      .def("normalAcceleration",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &, const std::vector<sva::MotionVecd> &,
                             const sva::PTransformd &, const sva::MotionVecd &>(&Jacobian::normalAcceleration,
                                                                                nb::const_))
      .def("bodyNormalAcceleration",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &>(&Jacobian::bodyNormalAcceleration, nb::const_))
      .def("bodyNormalAcceleration",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &, const std::vector<sva::MotionVecd> &>(
               &Jacobian::bodyNormalAcceleration, nb::const_));

  auto id = nb::class_<InverseDynamics>(m, "InverseDynamics");
  id.def(nb::init<>())
      .def(nb::init<const MultiBody &>())
      .def("inverseDynamics", &InverseDynamics::sInverseDynamics)
      .def("inverseDynamicsNoInertia", &InverseDynamics::sInverseDynamicsNoInertia)
      .def("f", &InverseDynamics::f, nb::rv_policy::reference_internal);

  auto fd = nb::class_<ForwardDynamics>(m, "ForwardDynamics");
  fd.def(nb::init<>())
      .def(nb::init<const MultiBody &>())
      .def("forwardDynamics", &ForwardDynamics::sForwardDynamics)
      .def("computeH", &ForwardDynamics::sComputeH)
      .def("computeC", &ForwardDynamics::sComputeC)
      .def("H", &ForwardDynamics::H, nb::rv_policy::reference_internal)
      .def("computeHIr", &ForwardDynamics::computeHIr)
      .def("HIr", &ForwardDynamics::HIr, nb::rv_policy::reference_internal)
      .def("C", &ForwardDynamics::C, nb::rv_policy::reference_internal)
      .def("inertiaSubTree", &ForwardDynamics::inertiaSubTree, nb::rv_policy::reference_internal);

  auto cor = nb::class_<Coriolis>(m, "Coriolis");
  cor.def(nb::init<const MultiBody &>()).def("coriolis", &Coriolis::coriolis);

  auto cd = nb::class_<CoMJacobianDummy>(m, "CoMJacobianDummy");
  cd.def(nb::init<>())
      .def(nb::init<const MultiBody &>())
      .def(nb::init<const MultiBody &, std::vector<double>>())
      .def("jacobian", nb::overload_cast<const MultiBody &, const MultiBodyConfig &>(&CoMJacobianDummy::jacobian))
      .def("jacobianDot", nb::overload_cast<const MultiBody &, const MultiBodyConfig &>(&CoMJacobianDummy::jacobianDot))
      .def("jacobian", nb::overload_cast<>(&CoMJacobianDummy::jacobian, nb::const_))
      .def("jacobianDot", nb::overload_cast<>(&CoMJacobianDummy::jacobianDot, nb::const_))
      .def("sJacobian", &CoMJacobianDummy::sJacobian)
      .def("sJacobianDot", &CoMJacobianDummy::sJacobianDot);

  auto cj = nb::class_<CoMJacobian>(m, "CoMJacobian");
  cj.def(nb::init<>())
      .def(nb::init<const MultiBody &>())
      .def(nb::init<const MultiBody &, std::vector<double>>())
      .def("updateInertialParameters", &CoMJacobian::sUpdateInertialParameters)
      .def("weight", nb::overload_cast<>(&CoMJacobian::weight, nb::const_))
      .def("weight", nb::overload_cast<const MultiBody &, std::vector<double>>(&CoMJacobian::weight))
      .def("jacobian", nb::overload_cast<const MultiBody &, const MultiBodyConfig &>(&CoMJacobian::jacobian))
      .def("jacobianDot", nb::overload_cast<const MultiBody &, const MultiBodyConfig &>(&CoMJacobian::jacobianDot))
      .def("jacobian", nb::overload_cast<>(&CoMJacobian::jacobian, nb::const_))
      .def("jacobianDot", nb::overload_cast<>(&CoMJacobian::jacobianDot, nb::const_))
      .def("sJacobian", &CoMJacobian::sJacobian)
      .def("sJacobianDot", &CoMJacobian::sJacobianDot)
      .def("velocity", &CoMJacobian::velocity)
      .def("normalAcceleration",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &>(&CoMJacobian::normalAcceleration))
      .def("normalAcceleration",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &, const std::vector<sva::MotionVecd> &>(
               &CoMJacobian::normalAcceleration, nb::const_));
  cj.def("sUpdateInertialParameters", &CoMJacobian::sUpdateInertialParameters)
      .def("sWeight", &CoMJacobian::sWeight)
      .def("sVelocity", &CoMJacobian::sVelocity)
      .def("sNormalAcceleration",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &>(&CoMJacobian::sNormalAcceleration))
      .def("sNormalAcceleration",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &, const std::vector<sva::MotionVecd> &>(
               &CoMJacobian::sNormalAcceleration, nb::const_));

  auto cmm = nb::class_<CentroidalMomentumMatrix>(m, "CentroidalMomentumMatrix");
  cmm.def(nb::init<>())
      .def(nb::init<const MultiBody &>())
      .def(nb::init<const MultiBody &, std::vector<double>>())
      .def("computeMatrix", &CentroidalMomentumMatrix::sComputeMatrix)
      .def("computeMatrixDot", &CentroidalMomentumMatrix::sComputeMatrixDot)
      .def("computeMatrixAndMatrixDot", &CentroidalMomentumMatrix::sComputeMatrixAndMatrixDot)
      .def("matrix", &CentroidalMomentumMatrix::matrix, nb::rv_policy::reference_internal)
      .def("matrixDot", &CentroidalMomentumMatrix::matrixDot, nb::rv_policy::reference_internal)
      .def("momentum", &CentroidalMomentumMatrix::sMomentum)
      .def("normalMomentumDot",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &, const Eigen::Vector3d &,
                             const Eigen::Vector3d &>(&CentroidalMomentumMatrix::sNormalMomentumDot));
  cmm.def("normalMomentumDot", nb::overload_cast<const MultiBody &, const MultiBodyConfig &, const Eigen::Vector3d &,
                                                 const Eigen::Vector3d &, const std::vector<sva::MotionVecd> &>(
                                   &CentroidalMomentumMatrix::sNormalMomentumDot, nb::const_));

  auto idim = nb::class_<IDIM>(m, "IDIM");
  idim.def(nb::init<>())
      .def(nb::init<const MultiBody &>())
      .def("computeY", &IDIM::sComputeY)
      .def("Y", &IDIM::Y, nb::rv_policy::reference_internal);

  m.def("forwardKinematics", &sForwardKinematics);
  m.def("forwardVelocity", &sForwardVelocity);
  m.def("forwardAcceleration", &sForwardAcceleration, "mb"_a, "mbc"_a,
        "A_0"_a = sva::MotionVecd(Eigen::Vector6d::Zero()));
  m.def("eulerIntegration", &sEulerIntegration);
  m.def("computeCoM", &sComputeCoM);
  m.def("computeCoMVelocity", &sComputeCoMVelocity);
  m.def("computeCoMAcceleration", &sComputeCoMAcceleration);
  m.def("computeCentroidalMomentum", &sComputeCentroidalMomentum);
  m.def("computeCentroidalMomentumDot", &sComputeCentroidalMomentumDot);
  m.def("computeCentroidalZMP", &computeCentroidalZMP);
  m.def("IMPhi", &IMPhi);
  m.def("inertiaToVector", &inertiaToVector);
  m.def("sVectorToInertia", &sVectorToInertia);
  m.def("vectorToInertia", &vectorToInertia);
  m.def("multiBodyToInertialVector", &multiBodyToInertialVector);
  m.def("paramToVector",
        nb::overload_cast<const MultiBody &, const std::vector<std::vector<double>> &>(&sParamToVector));
  m.def("paramToVector",
        nb::overload_cast<const std::vector<std::vector<double>> &, Eigen::Ref<Eigen::VectorXd>>(&sParamToVector));
  m.def("vectorToParam", nb::overload_cast<const MultiBody &, const Eigen::VectorXd &>(&sVectorToParam));
  m.def("vectorToParam", [](const Eigen::VectorXd & v, std::vector<std::vector<double>> & q) { sVectorToParam(v, q); });
  m.def("dofToVector", &sDofToVector);
  m.def("vectorToDof", &sVectorToDof);
}
