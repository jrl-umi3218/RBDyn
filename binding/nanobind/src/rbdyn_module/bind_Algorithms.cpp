#include <RBDyn/CoM.h>
#include <RBDyn/Coriolis.h>
#include <RBDyn/EulerIntegration.h>
#include <RBDyn/FA.h>
#include <RBDyn/FD.h>
#include <RBDyn/FK.h>
#include <RBDyn/FV.h>
#include <RBDyn/ID.h>
#include <RBDyn/IDIM.h>
#include <RBDyn/Jacobian.h>
#include <RBDyn/Momentum.h>
#include <RBDyn/MultiBodyConfig.h>
#include <RBDyn/NumericalIntegration.h>
#include <RBDyn/ZMP.h>

#include "bind_types.hpp"
#include <nanobind/eigen/dense.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace nb::literals;

void bind_Algorithms(nb::module_ & m)
{
  using namespace rbd;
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
      .def("bodyNormalAcceleration", nb::overload_cast<const MultiBody &, const MultiBodyConfig &>(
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
      .def("jacobianDot", nb::overload_cast<>(&CoMJacobianDummy::jacobianDot, nb::const_));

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
      .def("velocity", &CoMJacobian::velocity)
      .def("normalAcceleration",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &>(&CoMJacobian::normalAcceleration))
      .def("normalAcceleration",
           nb::overload_cast<const MultiBody &, const MultiBodyConfig &, const std::vector<sva::MotionVecd> &>(
               &CoMJacobian::normalAcceleration, nb::const_));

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
