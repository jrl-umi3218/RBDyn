#include <RBDyn/parsers/common.h>
#include <RBDyn/parsers/urdf.h>
#include <RBDyn/parsers/yaml.h>

#include "bind_types.hpp"
#include <nanobind/eigen/dense.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace nb::literals;

void bind_Parsers(nb::module_ & root)
{
  namespace p = rbd::parsers;
  nb::module_ m = root.def_submodule("parsers", "URDF and YAML parsers for RBDyn");

  nb::class_<p::Limits>(m, "Limits")
      .def(nb::init<>())
      .def_rw("lower", &p::Limits::lower)
      .def_rw("upper", &p::Limits::upper)
      .def_rw("velocity", &p::Limits::velocity)
      .def_rw("torque", &p::Limits::torque);

  auto mesh = nb::class_<p::Geometry::Mesh>(m, "GeometryMesh");
  mesh.def(nb::init<>())
      .def_rw("filename", &p::Geometry::Mesh::filename)
      .def_rw("scaleV", &p::Geometry::Mesh::scaleV)
      .def("__eq__", [](const p::Geometry::Mesh & a, const p::Geometry::Mesh & b)
           { return a.filename == b.filename && a.scaleV == b.scaleV; });
  auto box = nb::class_<p::Geometry::Box>(m, "GeometryBox");
  box.def(nb::init<>())
      .def_rw("size", &p::Geometry::Box::size)
      .def("__eq__", [](const p::Geometry::Box & a, const p::Geometry::Box & b) { return a.size == b.size; });
  auto cyl = nb::class_<p::Geometry::Cylinder>(m, "GeometryCylinder");
  cyl.def(nb::init<>())
      .def_rw("radius", &p::Geometry::Cylinder::radius)
      .def_rw("length", &p::Geometry::Cylinder::length)
      .def("__eq__", [](const p::Geometry::Cylinder & a, const p::Geometry::Cylinder & b)
           { return a.radius == b.radius && a.length == b.length; });
  auto sph = nb::class_<p::Geometry::Sphere>(m, "GeometrySphere");
  sph.def(nb::init<>())
      .def_rw("radius", &p::Geometry::Sphere::radius)
      .def("__eq__", [](const p::Geometry::Sphere & a, const p::Geometry::Sphere & b) { return a.radius == b.radius; });
  auto sup = nb::class_<p::Geometry::Superellipsoid>(m, "GeometrySuperellipsoid");
  sup.def(nb::init<>())
      .def_rw("size", &p::Geometry::Superellipsoid::size)
      .def_rw("epsilon1", &p::Geometry::Superellipsoid::epsilon1)
      .def_rw("epsilon2", &p::Geometry::Superellipsoid::epsilon2);

  nb::enum_<p::Geometry::Type>(m, "GeometryType")
      .value("BOX", p::Geometry::BOX)
      .value("CYLINDER", p::Geometry::CYLINDER)
      .value("SPHERE", p::Geometry::SPHERE)
      .value("MESH", p::Geometry::MESH)
      .value("SUPERELLIPSOID", p::Geometry::SUPERELLIPSOID)
      .value("UNKNOWN", p::Geometry::UNKNOWN);
  auto geom = nb::class_<p::Geometry>(m, "Geometry");
  geom.def(nb::init<>())
      .def_rw("type", &p::Geometry::type)
      .def_prop_ro("data", [](const p::Geometry & g) -> nb::object
                   { return boost::apply_visitor([](const auto & x) { return nb::cast(x); }, g.data); });
  geom.attr("BOX") = nb::cast(p::Geometry::BOX);
  geom.attr("CYLINDER") = nb::cast(p::Geometry::CYLINDER);
  geom.attr("SPHERE") = nb::cast(p::Geometry::SPHERE);
  geom.attr("MESH") = nb::cast(p::Geometry::MESH);
  geom.attr("SUPERELLIPSOID") = nb::cast(p::Geometry::SUPERELLIPSOID);
  geom.attr("UNKNOWN") = nb::cast(p::Geometry::UNKNOWN);

  nb::class_<p::Material::Color>(m, "MaterialColor")
      .def(nb::init<>())
      .def_rw("r", &p::Material::Color::r)
      .def_rw("g", &p::Material::Color::g)
      .def_rw("b", &p::Material::Color::b)
      .def_rw("a", &p::Material::Color::a);
  nb::class_<p::Material::Texture>(m, "MaterialTexture")
      .def(nb::init<>())
      .def_rw("filename", &p::Material::Texture::filename);
  nb::enum_<p::Material::Type>(m, "MaterialType")
      .value("NONE", p::Material::Type::NONE)
      .value("COLOR", p::Material::Type::COLOR)
      .value("TEXTURE", p::Material::Type::TEXTURE);
  nb::class_<p::Material>(m, "Material").def(nb::init<>()).def_rw("type", &p::Material::type);

  nb::class_<p::Visual>(m, "Visual")
      .def(nb::init<>())
      .def_rw("name", &p::Visual::name)
      .def_rw("origin", &p::Visual::origin)
      .def_rw("geometry", &p::Visual::geometry)
      .def_rw("material", &p::Visual::material);

  auto result = nb::class_<p::ParserResult>(m, "ParserResult");
  result.def(nb::init<>())
      .def_prop_ro(
          "mb", [](p::ParserResult & x) -> rbd::MultiBody & { return x.mb; }, nb::rv_policy::reference_internal)
      .def_prop_ro(
          "mbc", [](p::ParserResult & x) -> rbd::MultiBodyConfig & { return x.mbc; }, nb::rv_policy::reference_internal)
      .def_prop_ro(
          "mbg", [](p::ParserResult & x) -> rbd::MultiBodyGraph & { return x.mbg; }, nb::rv_policy::reference_internal)
      .def_rw("limits", &p::ParserResult::limits)
      .def_rw("visual", &p::ParserResult::visual)
      .def_rw("collision", &p::ParserResult::collision)
      .def_prop_ro("name", [](p::ParserResult & x) { return nb::bytes(x.name.c_str()); });

  m.def(
      "from_urdf",
      [](const std::string & c, bool fixed, const std::vector<std::string> & f, bool ti, const std::string & b, bool v)
      { return p::from_urdf(c, fixed, f, ti, b, v); }, "content"_a, "fixed"_a = true,
      "filteredLinks"_a = std::vector<std::string>{}, "transformInertia"_a = true, "baseLink"_a = "",
      "withVirtualLinks"_a = true);
  m.def(
      "from_urdf_file",
      [](const std::string & c, bool fixed, const std::vector<std::string> & f, bool ti, const std::string & b, bool v)
      { return p::from_urdf_file(c, fixed, f, ti, b, v); }, "file_path"_a, "fixed"_a = true,
      "filteredLinks"_a = std::vector<std::string>{}, "transformInertia"_a = true, "baseLink"_a = "",
      "withVirtualLinks"_a = true);
  m.def(
      "from_yaml",
      [](const std::string & c, bool fixed, const std::vector<std::string> & f, bool ti, const std::string & b, bool v)
      { return p::from_yaml(c, fixed, f, ti, b, v); }, "content"_a, "fixed"_a = true,
      "filteredLinks"_a = std::vector<std::string>{}, "transformInertia"_a = true, "baseLink"_a = "",
      "withVirtualLinks"_a = true);
  m.def(
      "from_yaml_file",
      [](const std::string & c, bool fixed, const std::vector<std::string> & f, bool ti, const std::string & b, bool v)
      { return p::from_yaml_file(c, fixed, f, ti, b, v); }, "file_path"_a, "fixed"_a = true,
      "filteredLinks"_a = std::vector<std::string>{}, "transformInertia"_a = true, "baseLink"_a = "",
      "withVirtualLinks"_a = true);
  m.def(
      "from_file",
      [](const std::string & c, bool fixed, const std::vector<std::string> & f, bool ti, const std::string & b, bool v)
      { return p::from_file(c, fixed, f, ti, b, v); }, "file_path"_a, "fixed"_a = true,
      "filteredLinks"_a = std::vector<std::string>{}, "transformInertia"_a = true, "baseLink"_a = "",
      "withVirtualLinks"_a = true);
  m.def("to_urdf", &p::to_urdf);
  m.def("to_yaml", &p::to_yaml);
  m.def("prefix_path", &p::prefix_path);
}
