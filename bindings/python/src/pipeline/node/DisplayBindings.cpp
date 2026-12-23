#include "Common.hpp"
#include "NodeBindings.hpp"
#include "depthai/pipeline/node/host/Display.hpp"

void bind_display(pybind11::module& m, void* pCallstack) {
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    auto node = addNode<dai::node::Display, dai::node::ThreadedHostNode>("Display", DOC(dai, node, Display));
#endif
    auto* callstack = static_cast<Callstack*>(pCallstack);
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    node.def_readonly("input", &dai::node::Display::input, DOC(dai, node, Display, input))
        .def("setWindowName", &dai::node::Display::setWindowName, py::arg("windowName"), DOC(dai, node, Display, setWindowName))
        .def("getWindowName", &dai::node::Display::getWindowName, DOC(dai, node, Display, getWindowName));
#endif
}
