#include <RBDyn/Body.h>
#include <RBDyn/Joint.h>
#include <RBDyn/MultiBody.h>
#include <RBDyn/MultiBodyConfig.h>
#include <RBDyn/MultiBodyGraph.h>

#include "bind_types.hpp"
#include <nanobind/eigen/dense.h>
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/operators.h>
#include <nanobind/stl/bind_vector.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>
#include <new>
#include <sstream>

namespace nb = nanobind;
using namespace nb::literals;

namespace
{
template<typename T>
void bind_legacy_vector(nb::module_ & m, const char * name)
{
  auto binding = nb::bind_vector<std::vector<T>>(m, name);
  binding.def("__init__",
              [](std::vector<T> * self, nb::args args)
              {
                new(self) std::vector<T>();
                for(nb::handle arg : args)
                {
                  if(args.size() == 1 && (PySequence_Check(arg.ptr()) || PyIter_Check(arg.ptr())))
                  {
                    for(nb::handle item : nb::iter(arg))
                    {
                      self->push_back(nb::cast<T>(item));
                    }
                  }
                  else
                  {
                    self->push_back(nb::cast<T>(arg));
                  }
                }
              });
}
} // namespace

void bind_Core(nb::module_ & m)
{
  using Body = rbd::Body;
  using Joint = rbd::Joint;
  using MultiBody = rbd::MultiBody;
  using MBC = rbd::MultiBodyConfig;
  using MBG = rbd::MultiBodyGraph;

  m.def("copy_reg_pickle", []() {});

  auto int_vector = nb::bind_vector<std::vector<int>>(m, "IntVector");
  int_vector.def(
      "numpy", [](std::vector<int> & self)
      { return nb::ndarray<nb::numpy, int, nb::ndim<1>>(self.data(), {self.size()}, nb::find(self)); },
      "Return a zero-copy NumPy view of this vector.");
  bind_legacy_vector<Body>(m, "BodyVector");
  bind_legacy_vector<Joint>(m, "JointVector");
  nb::bind_vector<std::vector<sva::ForceVecd>>(m, "ForceVecVector");
  nb::bind_vector<std::vector<sva::MotionVecd>>(m, "MotionVecVector");
  nb::bind_vector<std::vector<sva::PTransformd>>(m, "PTransformVector");
  nb::bind_vector<std::vector<Eigen::MatrixXd>>(m, "MatrixVector");

  nb::enum_<Joint::Type>(m, "JointType")
      .value("Rev", Joint::Rev)
      .value("Prism", Joint::Prism)
      .value("Spherical", Joint::Spherical)
      .value("Planar", Joint::Planar)
      .value("Cylindrical", Joint::Cylindrical)
      .value("Free", Joint::Free)
      .value("Fixed", Joint::Fixed);
  nb::enum_<Joint::OldType>(m, "JointOldType")
      .value("RevX", Joint::RevX)
      .value("RevY", Joint::RevY)
      .value("RevZ", Joint::RevZ)
      .value("PrismX", Joint::PrismX)
      .value("PrismY", Joint::PrismY)
      .value("PrismZ", Joint::PrismZ);

  auto body = nb::class_<Body>(m, "Body");
  body.def(nb::init<>())
      .def(nb::init<const Body &>())
      .def(nb::init<const sva::RBInertiad &, std::string>(), "inertia"_a, "name"_a)
      .def(nb::init<double, const Eigen::Vector3d &, const Eigen::Matrix3d &, std::string>(), "mass"_a, "com"_a,
           "inertia"_a, "name"_a)
      .def("name", &Body::name, nb::rv_policy::reference_internal)
      .def("inertia", &Body::inertia, nb::rv_policy::reference_internal)
      .def("__eq__", [](const Body & a, const Body & b) { return a == b; })
      .def("__ne__", [](const Body & a, const Body & b) { return a != b; })
      .def("__repr__",
           [](const Body & b)
           {
             std::ostringstream s;
             s << b;
             return s.str();
           })
      .def("__reduce__",
           [](const Body & b)
           {
             const auto & I = b.inertia();
             return nb::make_tuple(
                 nb::module_::import_("rbdyn").attr("Body"),
                 nb::make_tuple(sva::RBInertiad(I.mass(), I.momentum(), I.inertia()), std::string(b.name())));
           });

  auto joint = nb::class_<Joint>(m, "Joint");
  joint.def(nb::init<>())
      .def(nb::init<const Joint &>())
      .def(nb::init<Joint::Type, const Eigen::Vector3d &, bool, std::string>(), "type"_a, "axis"_a, "forward"_a,
           "name"_a)
      .def(
          "__init__",
          [](Joint * self, Joint::Type type, nb::object axis, bool forward, const std::string & name)
          {
            auto values = nb::cast<nb::sequence>(axis);
            if(nb::len(values) != 3) throw std::invalid_argument("Joint axis must have exactly 3 elements");
            Eigen::Vector3d v;
            for(size_t i = 0; i < 3; ++i) v[static_cast<Eigen::Index>(i)] = nb::cast<double>(values[i]);
            new(self) Joint(type, v, forward, name);
          },
          "type"_a, "axis"_a, "forward"_a, "name"_a)
      .def(nb::init<Joint::Type, bool, std::string>(), "type"_a, "forward"_a, "name"_a)
      .def(nb::init<std::string>(), "name"_a)
      .def_static("ZeroParam", &Joint::ZeroParam)
      .def_static("ZeroDof", &Joint::ZeroDof)
      .def("type", &Joint::type)
      .def("direction", &Joint::direction)
      .def("forward", nb::overload_cast<>(&Joint::forward, nb::const_))
      .def("forward", nb::overload_cast<bool>(&Joint::forward), "forward"_a)
      .def("params", &Joint::params)
      .def("dof", &Joint::dof)
      .def("name", &Joint::name, nb::rv_policy::reference_internal)
      .def("isMimic", &Joint::isMimic)
      .def("mimicName", &Joint::mimicName, nb::rv_policy::reference_internal)
      .def("mimicMultiplier", &Joint::mimicMultiplier)
      .def("mimicOffset", &Joint::mimicOffset)
      .def("makeMimic", &Joint::makeMimic)
      .def("setRotorInertia", &Joint::setRotorInertia)
      .def("rotorInertia", &Joint::rotorInertia)
      .def("setGearRatio", &Joint::setGearRatio)
      .def("gearRatio", &Joint::gearRatio)
      .def("motionSubspace", &Joint::motionSubspace, nb::rv_policy::reference_internal)
      .def("pose", &Joint::sPose)
      .def("motion", &Joint::sMotion)
      .def("tanAccel", &Joint::sTanAccel)
      .def("sPose", &Joint::sPose)
      .def("sMotion", &Joint::sMotion)
      .def("sTanAccel", &Joint::sTanAccel)
      .def("zeroParam", &Joint::zeroParam)
      .def("zeroDof", &Joint::zeroDof)
      .def("__eq__", [](const Joint & a, const Joint & b) { return a == b; })
      .def("__ne__", [](const Joint & a, const Joint & b) { return a != b; })
      .def("__repr__",
           [](const Joint & j)
           {
             std::ostringstream s;
             s << j;
             return s.str();
           })
      .def("__reduce__",
           [](const Joint & j)
           {
             Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
             if(j.type() == Joint::Rev || j.type() == Joint::Cylindrical)
               axis = j.motionSubspace().template block<3, 1>(0, 0) * j.direction();
             else if(j.type() == Joint::Prism)
               axis = j.motionSubspace().template block<3, 1>(3, 0) * j.direction();
             return nb::make_tuple(nb::module_::import_("rbdyn").attr("Joint"),
                                   nb::make_tuple(j.type(), axis, j.forward(), std::string(j.name())));
           });
  joint.attr("Rev") = nb::cast(Joint::Rev);
  joint.attr("Prism") = nb::cast(Joint::Prism);
  joint.attr("Spherical") = nb::cast(Joint::Spherical);
  joint.attr("Planar") = nb::cast(Joint::Planar);
  joint.attr("Cylindrical") = nb::cast(Joint::Cylindrical);
  joint.attr("Free") = nb::cast(Joint::Free);
  joint.attr("Fixed") = nb::cast(Joint::Fixed);
  joint.attr("RevX") = nb::cast(Joint::RevX);
  joint.attr("RevY") = nb::cast(Joint::RevY);
  joint.attr("RevZ") = nb::cast(Joint::RevZ);
  joint.attr("PrismX") = nb::cast(Joint::PrismX);
  joint.attr("PrismY") = nb::cast(Joint::PrismY);
  joint.attr("PrismZ") = nb::cast(Joint::PrismZ);

  auto mb = nb::class_<MultiBody>(m, "MultiBody");
  mb.def(nb::init<>())
      .def(nb::init<const MultiBody &>())
      .def(nb::init<std::vector<Body>, std::vector<Joint>, std::vector<int>, std::vector<int>, std::vector<int>,
                    std::vector<sva::PTransformd>>(),
           "bodies"_a, "joints"_a, "predecessors"_a, "successors"_a, "parents"_a, "transforms"_a)
      .def("nrBodies", &MultiBody::nrBodies)
      .def("nrJoints", &MultiBody::nrJoints)
      .def("nrParams", &MultiBody::nrParams)
      .def("nrDof", &MultiBody::nrDof)
      .def("bodies", [](const MultiBody & x) { return x.bodies(); })
      .def("bodies", [](MultiBody & x, const std::vector<Body> & b) { x.sBodies(b); })
      .def("body", nb::overload_cast<int>(&MultiBody::body, nb::const_), "index"_a, nb::rv_policy::reference_internal)
      .def(
          "body", [](MultiBody & x, int i, const Body & b) { x.sBody(i, b); }, "index"_a, "body"_a)
      .def("joints", &MultiBody::joints, nb::rv_policy::reference_internal)
      .def("joint", &MultiBody::joint, "index"_a, nb::rv_policy::reference_internal)
      .def("predecessors", &MultiBody::predecessors, nb::rv_policy::reference_internal)
      .def("predecessor", &MultiBody::predecessor)
      .def("successors", &MultiBody::successors, nb::rv_policy::reference_internal)
      .def("successor", &MultiBody::successor)
      .def("parents", &MultiBody::parents, nb::rv_policy::reference_internal)
      .def("parent", &MultiBody::parent)
      .def("transforms", [](const MultiBody & x) { return x.transforms(); })
      .def("transforms", [](MultiBody & x, const std::vector<sva::PTransformd> & t) { x.sTransforms(t); })
      .def(
          "transform", [](const MultiBody & x, int i) -> const sva::PTransformd & { return x.sTransform(i); },
          "index"_a, nb::rv_policy::reference_internal)
      .def(
          "transform", [](MultiBody & x, int i, const sva::PTransformd & t) { x.sTransform(i, t); }, "index"_a,
          "transform"_a)
      .def("jointsPosInParam", &MultiBody::jointsPosInParam, nb::rv_policy::reference_internal)
      .def("jointPosInParam", &MultiBody::jointPosInParam)
      .def("jointsPosInDof", &MultiBody::jointsPosInDof, nb::rv_policy::reference_internal)
      .def("jointPosInDof", &MultiBody::jointPosInDof)
      .def("bodyIndexByName", nb::overload_cast<const std::string &>(&MultiBody::sBodyIndexByName, nb::const_))
      .def("jointIndexByName", nb::overload_cast<const std::string &>(&MultiBody::sJointIndexByName, nb::const_))
      .def("setJointRotorInertia", &MultiBody::setJointRotorInertia)
      .def("setJointGearRatio", &MultiBody::setJointGearRatio)
      .def("__reduce__",
           [](const MultiBody & x)
           {
             nb::list bodies, joints, predecessors, successors, parents, transforms;
             for(const auto & v : x.bodies()) bodies.append(nb::cast(v));
             for(const auto & v : x.joints()) joints.append(nb::cast(v));
             for(const auto & v : x.predecessors()) predecessors.append(nb::cast(v));
             for(const auto & v : x.successors()) successors.append(nb::cast(v));
             for(const auto & v : x.parents()) parents.append(nb::cast(v));
             for(const auto & v : x.transforms()) transforms.append(nb::cast(v));
             return nb::make_tuple(nb::module_::import_("rbdyn").attr("MultiBody"),
                                   nb::make_tuple(bodies, joints, predecessors, successors, parents, transforms));
           });
  bind_legacy_vector<MultiBody>(m, "MultiBodyVector");

  auto mbc = nb::class_<MBC>(m, "MultiBodyConfig");
  mbc.def(nb::init<>())
      .def(nb::init<const MBC &>())
      .def(nb::init<const MultiBody &>())
      .def("zero", &MBC::zero)
      .def_rw("q", &MBC::q)
      .def_rw("alpha", &MBC::alpha)
      .def_rw("alphaD", &MBC::alphaD)
      .def_rw("force", &MBC::force)
      .def_rw("jointConfig", &MBC::jointConfig)
      .def_rw("jointVelocity", &MBC::jointVelocity)
      .def_rw("jointTorque", &MBC::jointTorque)
      .def_prop_rw(
          "motionSubspace", [](MBC & x) { return x.python_motionSubspace(); },
          [](MBC & x, const std::vector<Eigen::MatrixXd> & v) { x.python_motionSubspace(v); })
      .def_rw("bodyPosW", &MBC::bodyPosW)
      .def_rw("parentToSon", &MBC::parentToSon)
      .def_rw("bodyVelW", &MBC::bodyVelW)
      .def_rw("bodyVelB", &MBC::bodyVelB)
      .def_rw("bodyAccB", &MBC::bodyAccB)
      .def_rw("gravity", &MBC::gravity);
  bind_legacy_vector<MBC>(m, "MultiBodyConfigVector");

  auto mbg = nb::class_<MBG>(m, "MultiBodyGraph");
  mbg.def(nb::init<const std::string &>(), "rootName"_a = "Root")
      .def(nb::init<const MBG &>())
      .def("clear", &MBG::clear)
      .def("addBody", &MBG::addBody)
      .def("addJoint", &MBG::addJoint)
      .def("linkBodies", &MBG::linkBodies, "b1Name"_a, "tB1"_a, "b2Name"_a, "tB2"_a, "jointName"_a, "isB1toB2"_a = true)
      .def("nrNodes", &MBG::nrNodes)
      .def("nrJoints", &MBG::nrJoints)
      .def("makeMultiBody",
           nb::overload_cast<const std::string &, bool, const sva::PTransformd &, const sva::PTransformd &>(
               &MBG::makeMultiBody, nb::const_),
           "rootBodyName"_a, "isFixed"_a, "X_0_j0"_a = sva::PTransformd::Identity(),
           "X_b0_j0"_a = sva::PTransformd::Identity())
      .def("makeMultiBody",
           nb::overload_cast<const std::string &, Joint::Type, const Eigen::Vector3d &, const sva::PTransformd &,
                             const sva::PTransformd &>(&MBG::makeMultiBody, nb::const_))
      .def("removeJoint", &MBG::removeJoint)
      .def("removeJoints", &MBG::removeJoints)
      .def("mergeSubBodies", &MBG::mergeSubBodies)
      .def("bodiesBaseTransform", &MBG::bodiesBaseTransform)
      .def("successorJoints", &MBG::successorJoints)
      .def("predecessorJoint", &MBG::predecessorJoint)
      .def_static("fixJoints", &MBG::fixJoints);
}
