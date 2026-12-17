#include <RBDyn/MultiBodyConfig.h>

#include "bind_types.hpp"
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/bind_vector.h>
#include <nanobind/stl/string.h>

namespace nb = nanobind;

void bind_MultiBodyConfig(nb::module_ & rbdyn)
{
  // Make std::vector<std::vector<double>> availble as a read-write vector
  auto generalized_coordinate = nb::bind_vector<std::vector<double>>(rbdyn, "GeneralizedCoordinate");
  generalized_coordinate.def(
      "numpy", [](std::vector<double> & self)
      { return nb::ndarray<nb::numpy, double, nb::ndim<1>>(self.data(), {self.size()}, nb::find(self)); },
      "Return a zero-copy NumPy view of this vector.");
  auto generalized_coordinates =
      nb::class_<std::vector<std::vector<double>>>(rbdyn, "GeneralizedCoordinatesVector")
          .def(nb::init<>())
          .def("__len__", [](const std::vector<std::vector<double>> & self) { return self.size(); })
          .def("resize", [](std::vector<std::vector<double>> & self, size_t size) { self.resize(size); })
          .def("append", [](std::vector<std::vector<double>> & self, std::vector<double> vec) { self.push_back(vec); })
          .def(
              "__getitem__", [](std::vector<std::vector<double>> & self, size_t index) -> std::vector<double> &
              { return self.at(index); }, nb::rv_policy::reference_internal, nb::keep_alive<0, 1>())
          .def("__setitem__", [](std::vector<std::vector<double>> & self, size_t index, std::vector<double> vec)
               { self.at(index) = vec; });
  rbdyn.attr("DoubleVectorWrapper") = generalized_coordinate;
  rbdyn.attr("DoubleVectorVectorWrapper") = generalized_coordinates;
}
