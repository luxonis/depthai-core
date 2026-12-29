#include <pybind11/eval.h>
#include <pyerrors.h>

#include <cstdio>
#include <string>
#include <utility>

#include "Common.hpp"
#include "NodeBindings.hpp"
#include "depthai/pipeline/ThreadedHostNode.hpp"
#include "depthai/pipeline/node/host/HostNode.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"

extern py::handle daiNodeModule;
extern py::object messageQueueException;  // Needed to be able to catch in C++ after it's raised on the Python side

using namespace dai;
using namespace dai::node;

[[noreturn]] void rethrowAsCpp(py::error_already_set& e) {
    py::gil_scoped_acquire gil;  // matches() and what() need the GIL
    if(e.matches(messageQueueException)) {
        throw dai::MessageQueue::QueueException(e.what());
    }
    throw;
}

namespace {

void installThreadingHooks() {
    auto threading = py::module_::import("threading");
    const bool hasGetters = py::hasattr(threading, "gettrace");
    py::object trace = hasGetters ? threading.attr("gettrace")() : py::getattr(threading, "_trace_hook", py::none());
    py::object profile = hasGetters ? threading.attr("getprofile")() : py::getattr(threading, "_profile_hook", py::none());
    if(trace.is_none() && profile.is_none()) return;
    threading.attr("current_thread")();
    auto sys = py::module_::import("sys");
    if(!trace.is_none() && sys.attr("gettrace")().is_none()) sys.attr("settrace")(trace);
    if(!profile.is_none() && sys.attr("getprofile")().is_none()) sys.attr("setprofile")(profile);
}

thread_local bool isHostNodeThread = false;

}  // namespace

class PyThreadedHostNode : public NodeCRTP<ThreadedHostNode, PyThreadedHostNode, false>, public py::trampoline_self_life_support {
    std::string nodeName = ThreadedHostNode::NAME;

   public:
    const char* getName() const override {
        return nodeName.c_str();
    }

    void setPythonNodeName(std::string name) {
        nodeName = std::move(name);
    }

    void run() override {
        try {
            py::gil_scoped_acquire gil;
            installThreadingHooks();
            PYBIND11_OVERRIDE_PURE(void, ThreadedHostNode, run);
        } catch(py::error_already_set& e) {
            rethrowAsCpp(e);
        }
    }
    void onStart() override {
        PYBIND11_OVERRIDE(void, ThreadedHostNode, onStart);
    }
    void onStop() override {
        PYBIND11_OVERRIDE(void, ThreadedHostNode, onStop);
    }
};

class PyHostNode : public NodeCRTP<HostNode, PyHostNode, false>, public py::trampoline_self_life_support {
    std::string nodeName = ThreadedHostNode::NAME;

   public:
    const char* getName() const override {
        return nodeName.c_str();
    }

    void setPythonNodeName(std::string name) {
        nodeName = std::move(name);
    }

    void run() override {
        isHostNodeThread = true;
        HostNode::run();
    }

    std::shared_ptr<Buffer> processGroup(std::shared_ptr<dai::MessageGroup> in) override {
        try {
            py::gil_scoped_acquire gil;
            if(isHostNodeThread) installThreadingHooks();
            PYBIND11_OVERRIDE_PURE(std::shared_ptr<Buffer>, HostNode, processGroup, in);
        } catch(py::error_already_set& e) {
            rethrowAsCpp(e);
        }
    }
    void onStart() override {
        PYBIND11_OVERRIDE(void, HostNode, onStart);
    }
    void onStop() override {
        PYBIND11_OVERRIDE(void, HostNode, onStop);
    }
};

void setPythonNodeName(ThreadedHostNode& node, std::string name) {
    if(auto pyNode = dynamic_cast<PyThreadedHostNode*>(&node)) {
        pyNode->setPythonNodeName(std::move(name));
    } else if(auto pyHostNode = dynamic_cast<PyHostNode*>(&node)) {
        pyHostNode->setPythonNodeName(std::move(name));
    }
}

struct AddHostNodeToPipeline {};

namespace pybind11 {
namespace detail {
template <>
struct process_attribute<AddHostNodeToPipeline> : process_attribute_default<AddHostNodeToPipeline> {
    static void postcall(function_call& call, handle) {  // smart_holder is installed here; register now so Python constructors can use getParentPipeline()
        getImplicitPipeline()->add(py::cast<std::shared_ptr<dai::Node>>(call.init_self));
    }
};
}  // namespace detail
}  // namespace pybind11

void bind_hostnode(pybind11::module& m, void* pCallstack) {
    auto threadedHostNode =
        py::class_<ThreadedHostNode, PyThreadedHostNode, ThreadedNode, py::smart_holder>(daiNodeModule, "ThreadedHostNode", DOC(dai, node, ThreadedHostNode));
    auto hostNode = py::class_<HostNode, PyHostNode, ThreadedHostNode, py::smart_holder>(daiNodeModule, "HostNode", DOC(dai, node, HostNode));

    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    threadedHostNode.def(py::init<>([]() { return std::make_unique<PyThreadedHostNode>(); }), AddHostNodeToPipeline{})
        .def("run", &ThreadedHostNode::run)
        .def("onStart", &ThreadedHostNode::onStart)
        .def("onStop", &ThreadedHostNode::onStop)
        .def("_setPythonNodeName", [](ThreadedHostNode& node, std::string name) { setPythonNodeName(node, std::move(name)); })
        .def(
            "createInput",
            [](ThreadedHostNode& node,
               std::string name,
               std::string group,
               bool blocking,
               int queueSize,
               std::vector<Node::DatatypeHierarchy> types,
               bool waitForMessage) {
                return std::make_shared<Node::Input>(node, Node::InputDescription{name, group, blocking, queueSize, types, waitForMessage});
            },
            py::arg("name") = Node::InputDescription{}.name,
            py::arg("group") = Node::InputDescription{}.group,
            py::arg("blocking") = Node::InputDescription{}.blocking,
            py::arg("queueSize") = Node::InputDescription{}.queueSize,
            py::arg("types") = Node::InputDescription{}.types,
            py::arg("waitForMessage") = Node::InputDescription{}.waitForMessage,
            py::keep_alive<1, 0>())
        .def(
            "createOutput",
            [](ThreadedHostNode& node, std::string name, std::string group, std::vector<Node::DatatypeHierarchy> types) {
                return std::make_shared<Node::Output>(node, Node::OutputDescription{name, group, types});
            },
            py::arg("name") = Node::OutputDescription{}.name,
            py::arg("group") = Node::OutputDescription{}.group,
            py::arg("possibleDatatypes") = Node::OutputDescription{}.types,
            py::keep_alive<1, 0>());

    hostNode.def(py::init([]() { return std::make_unique<PyHostNode>(); }), AddHostNodeToPipeline{})
        .def("processGroup", &HostNode::processGroup)
        .def_property_readonly(
            "inputs", [](HostNode& node) { return &node.inputs; }, py::return_value_policy::reference_internal)
        .def_readonly("out", &HostNode::out, DOC(dai, node, HostNode, out))
        .def("runSyncingOnHost", &HostNode::runSyncingOnHost, DOC(dai, node, HostNode, runSyncingOnHost))
        .def("runSyncingOnDevice", &HostNode::runSyncingOnDevice, DOC(dai, node, HostNode, runSyncingOnDevice))
        .def("sendProcessingToPipeline", &HostNode::sendProcessingToPipeline, DOC(dai, node, HostNode, sendProcessingToPipeline))
        .def("onStart", &HostNode::onStart)
        .def("onStop", &HostNode::onStop);

    py::exec(R"(
        def __init_subclass__(cls):
            import inspect
            members = dict(inspect.getmembers(cls))
            assert "process" in members, "Subclass of HostNode must define method 'process'"
            sig = inspect.signature(members["process"])
            assert list(sig.parameters.keys())[0] == "self", \
                'Please use "self" as the first parameter for process method'

            cls.input_desc = {}
            for name, param in sig.parameters.items():
                if name == "self": continue
                annotation = param.annotation
                if annotation == inspect.Parameter.empty:
                    annotation = None
                cls.input_desc[name] = annotation

            cls.output_desc = sig.return_annotation
            if cls.output_desc == inspect.Signature.empty:
                cls.output_desc = None

            def processGroup(self, messageGroup):
                return members["process"](self,
                    *(messageGroup[argname] for argname in cls.input_desc.keys()))
            cls.processGroup = processGroup

            def link_args(self, *args):
                assert len(args) == len(cls.input_desc), "Number of arguments doesn't match the `process` method" 
                for (name, param_type), arg in zip(cls.input_desc.items(), args):
                    if param_type is not None:
                        type_name = param_type.__name__ if isinstance(param_type, type) else None
                        type_enum = getattr(DatatypeEnum, type_name, None) if isinstance(type_name, str) else None
                        if not isinstance(type_enum, DatatypeEnum) or type_enum == DatatypeEnum.COUNT:
                            raise TypeError(f"Input '{name}' has unsupported message type annotation: {param_type!r}")
                        possible_datatypes = arg.getPossibleDatatypes()
                        for hierarchy in possible_datatypes:
                            # I believe this check isn't sound nor complete
                            # However, nether does the original in canConnect
                            # I belive it would be more confusing to have two
                            # different behaviours than one incorrect
                            if type_enum == hierarchy.datatype: break
                            if isDatatypeSubclassOf(type_enum, hierarchy.datatype): break
                        else:
                            output_types = [h.datatype for h in possible_datatypes]
                            raise TypeError(f"Input '{name}' cannot be linked due to incompatible message types. Input type: {type_enum} Output types: {output_types}")
                    arg.link(self.inputs[name])
                return self
            link_args.__doc__ = node.HostNode.link_args.__doc__
            cls.link_args = link_args

            def __init__(self, *args):
                node.HostNode.__init__(self)
                self.link_args(*args)
            if not hasattr(cls, "__init__"):
                cls.__init__ = __init__

        node.HostNode.__init_subclass__ = classmethod(__init_subclass__)

        def link_args(self, *args: Node.Output) -> node.HostNode:
            """
            Link outputs to the inputs of this host node, one output for each parameter of `process`.

            The outputs are in the same order as the parameters of `process` (without `self`).
            Each output links to the input that has the name of its parameter, so that
            `process` gets the messages of that output. If a parameter has a message type
            annotation (for example `frame: dai.ImgFrame`), the output must be able to send
            that type or a subtype of it. Usually you call it in `build`.

            Args:
                *args: Outputs to link, one for each parameter of `process`.

            Returns:
                This node.

            Raises:
                AssertionError: The number of outputs is not the same as the number of `process` parameters.
                TypeError: An output cannot send the message type of its `process` parameter.
            """
            if not isinstance(self, node.HostNode) or type(self).link_args is node.HostNode.link_args:
                raise TypeError("link_args needs an instance of a HostNode subclass that defines 'process'")
            return type(self).link_args(self, *args)

        node.HostNode.link_args = link_args
        del link_args

        # Create a subnode as part of this user node
        def createSubnode(self, class_, *args, **kwargs):
            pipeline = self.getParentPipeline()
            child_node = pipeline.create(class_, *args, **kwargs)
            pipeline.remove(child_node) # necessary so that the node is only registered once
            self.add(child_node)
            return child_node

        node.HostNode.createSubnode = createSubnode
        node.ThreadedHostNode.createSubnode = createSubnode
    )",
             m.attr("__dict__"));
}
