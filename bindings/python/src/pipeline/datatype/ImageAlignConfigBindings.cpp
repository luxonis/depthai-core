#include "DatatypeBindings.hpp"
#include "depthai/pipeline/datatype/ImageAlignConfig.hpp"

void bind_imagealignconfig(pybind11::module& m, void* pCallstack) {
    using namespace dai;

    py::class_<ImageAlignConfig, Py<ImageAlignConfig>, Buffer, py::smart_holder> imageAlignConfig(m, "ImageAlignConfig", DOC(dai, ImageAlignConfig));

    bindNext(m, pCallstack);

    imageAlignConfig.def(py::init<>())
        .def("__repr__", &ImageAlignConfig::str)
        .def_readwrite("staticDepthPlane", &ImageAlignConfig::staticDepthPlane, DOC(dai, ImageAlignConfig, staticDepthPlane));
}
