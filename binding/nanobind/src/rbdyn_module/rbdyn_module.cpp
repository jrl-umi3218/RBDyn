#include <nanobind/nanobind.h>

namespace nb = nanobind;

void bind_MultiBodyConfig(nb::module_ &);
void bind_Core(nb::module_ &);
void bind_Algorithms(nb::module_ &);
#ifdef RBDYN_NANOBIND_PARSERS
void bind_Parsers(nb::module_ &);
#endif

NB_MODULE(_rbdyn, m)
{
  // register functions and classes here
  m.doc() = "Python bindings for the RBDyn library";
  nb::module_::import_("sva");
  bind_MultiBodyConfig(m);
  bind_Core(m);
  bind_Algorithms(m);
#ifdef RBDYN_NANOBIND_PARSERS
  bind_Parsers(m);
#endif
}
