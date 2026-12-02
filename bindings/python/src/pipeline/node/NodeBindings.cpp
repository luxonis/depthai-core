#include "NodeBindings.hpp"

#include <memory>

#include "Common.hpp"
#include "depthai/pipeline/DeviceNode.hpp"
#include "depthai/pipeline/DeviceNodeGroup.hpp"
#include "depthai/pipeline/InputQueue.hpp"
#include "depthai/pipeline/Node.hpp"
#include "depthai/pipeline/NodeGroup.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/ThreadedNode.hpp"
#include "depthai/pipeline/node/internal/PeerLinkIn.hpp"
#include "depthai/pipeline/node/internal/PeerLinkOut.hpp"
#include "depthai/pipeline/node/internal/XLinkIn.hpp"
#include "depthai/pipeline/node/internal/XLinkInHost.hpp"
#include "depthai/pipeline/node/internal/XLinkOut.hpp"
#include "depthai/pipeline/node/internal/XLinkOutHost.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"

// Libraries
#include "hedley/hedley.h"

// pybind11
#include <stack>
#include <thread>
#include <unordered_map>

#include "pybind11/stl_bind.h"

thread_local std::stack<dai::Pipeline*> implicitPipelines;
thread_local std::stack<bool> pipelineCreateNodeGuards;
dai::Pipeline* getImplicitPipeline() {
    if(implicitPipelines.empty()) throw std::runtime_error("No implicit pipeline was found. Use `with Pipeline()` to use one");
    return implicitPipelines.top();
}
void setImplicitPipeline(dai::Pipeline* pipeline) {
    implicitPipelines.push(pipeline);
}
void delImplicitPipeline() {
    if(!implicitPipelines.empty()) {
        implicitPipelines.pop();
    }
}
void setCreatingNodeFromPipelineCreate() {
    pipelineCreateNodeGuards.push(true);
}
void delCreatingNodeFromPipelineCreate() {
    if(!pipelineCreateNodeGuards.empty()) {
        pipelineCreateNodeGuards.pop();
    }
}
bool isCreatingNodeFromPipelineCreate() {
    return !pipelineCreateNodeGuards.empty();
}

// Map of python node classes and call to pipeline to create it
std::vector<std::pair<py::handle, std::function<std::shared_ptr<dai::Node>(dai::Pipeline&, py::object class_, const std::shared_ptr<dai::Device>& device)>>>
    pyNodeCreateMap;
py::handle daiNodeModule;
py::handle daiNodeInternalModule;
py::handle daiBetaNodeModule;

#ifdef DEPTHAI_HAVE_BETA
// A name that moved out of a beta module in v3.12. The name stays the same, only the module changes.
struct MovedBetaName {
    const char* name;
    py::handle newModule;
    const char* newModulePath;
};

// Resolves the old beta names with a module-level __getattr__ (PEP 562). Python calls it only when the
// normal lookup fails, so it does not touch the names that the module has. Each use of an old name gives
// a DeprecationWarning with the new location.
static void addMovedBetaNames(py::handle oldModule, std::string oldModulePath, std::vector<MovedBetaName> movedNames) {
    oldModule.attr("__getattr__") = py::cpp_function(
        [oldModulePath = std::move(oldModulePath), movedNames = std::move(movedNames)](const std::string& name) -> py::object {
            for(const auto& moved : movedNames) {
                if(name != moved.name) continue;
                const std::string message = oldModulePath + "." + name + " is deprecated, use " + moved.newModulePath + "." + name + " instead";
                if(PyErr_WarnEx(PyExc_DeprecationWarning, message.c_str(), 1) < 0) throw py::error_already_set();
                return py::getattr(moved.newModule, moved.name);
            }
            throw py::attribute_error("module '" + oldModulePath + "' has no attribute '" + name + "'");
        },
        py::arg("name"));
}
#endif

std::vector<std::pair<py::handle, std::function<std::shared_ptr<dai::Node>(dai::Pipeline&, py::object class_, const std::shared_ptr<dai::Device>& device)>>>
NodeBindings::getNodeCreateMap() {
    return pyNodeCreateMap;
}

// Bind map - without init method
template <typename Map, typename holder_type = std::unique_ptr<Map>, typename... Args>
py::class_<Map, holder_type> bindNodeMap(py::handle scope, const std::string& name, Args&&... args) {
    using namespace py;
    using KeyType = typename Map::key_type;
    using MappedType = typename Map::mapped_type;
    using Class_ = class_<Map, holder_type>;

    // If either type is a non-module-local bound type then make the map binding non-local as well;
    // otherwise (e.g. both types are either module-local or converting) the map will be
    // module-local.
    auto tinfo = py::detail::get_type_info(typeid(MappedType));
    bool local = !tinfo || tinfo->module_local;
    if(local) {
        tinfo = py::detail::get_type_info(typeid(KeyType));
        local = !tinfo || tinfo->module_local;
    }

    Class_ cl(scope, name.c_str(), pybind11::module_local(local), std::forward<Args>(args)...);

    // Register stream insertion operator (if possible)
    detail::map_if_insertion_operator<Map, Class_>(cl, name);

    cl.def("__bool__", [](const Map& m) -> bool { return !m.empty(); }, "Check whether the map is nonempty");

    cl.def(
        "__iter__", [](Map& m) { return make_key_iterator(m.begin(), m.end()); }, keep_alive<0, 1>() /* Essential: keep list alive while iterator exists */
    );

    cl.def(
        "items", [](Map& m) { return make_iterator(m.begin(), m.end()); }, keep_alive<0, 1>() /* Essential: keep list alive while iterator exists */
    );

    // Warning - overload order matters!
    // Modified __getitem__. Uses operator[string] underneath
    cl.def(
        "__getitem__",
        [](Map& m, const std::string& k) -> MappedType& { return m[k]; },
        return_value_policy::reference_internal  // ref + keepalive
    );
    // Modified __getitem__. Uses operator[pair<string,string>] underneath
    cl.def(
        "__getitem__",
        [](Map& m, const KeyType& k) -> MappedType& { return m[k]; },
        return_value_policy::reference_internal  // ref + keepalive
    );

    // Warning - overload order matters!
    cl.def("__contains__", [](Map& m, const std::string& k) -> bool {
        auto it = m.find({m.name, k});
        if(it == m.end()) return false;
        return true;
    });
    cl.def("__contains__", [](Map& m, const KeyType& k) -> bool {
        auto it = m.find(k);
        if(it == m.end()) return false;
        return true;
    });

    // Assignment provided only if the type is copyable
    detail::map_assignment<Map, Class_>(cl);

    // Warning - overload order matters!
    cl.def("__delitem__", [](Map& m, const std::string& k) {
        auto it = m.find({m.name, k});
        if(it == m.end()) throw key_error();
        m.erase(it);
    });
    cl.def("__delitem__", [](Map& m, const KeyType& k) {
        auto it = m.find(k);
        if(it == m.end()) throw key_error();
        m.erase(it);
    });

    cl.def("__len__", &Map::size);

    return cl;
}

void bind_benchmark(pybind11::module& m, void* pCallstack);
void bind_colorcamera(pybind11::module& m, void* pCallstack);
void bind_hostcamera(pybind11::module& m, void* pCallstack);
void bind_display(pybind11::module& m, void* pCallstack);
void bind_camera(pybind11::module& m, void* pCallstack);
void bind_monocamera(pybind11::module& m, void* pCallstack);
void bind_stereodepth(pybind11::module& m, void* pCallstack);
void bind_neuralnetwork(pybind11::module& m, void* pCallstack);
void bind_videoencoder(pybind11::module& m, void* pCallstack);
void bind_imagemanip(pybind11::module& m, void* pCallstack);
void bind_warp(pybind11::module& m, void* pCallstack);
void bind_spiout(pybind11::module& m, void* pCallstack);
void bind_spiin(pybind11::module& m, void* pCallstack);
void bind_detectionnetwork(pybind11::module& m, void* pCallstack);
void bind_systemlogger(pybind11::module& m, void* pCallstack);
void bind_script(pybind11::module& m, void* pCallstack);
void bind_spatiallocationcalculator(pybind11::module& m, void* pCallstack);
void bind_spatialdetectionnetwork(pybind11::module& m, void* pCallstack);
void bind_objecttracker(pybind11::module& m, void* pCallstack);
void bind_imu(pybind11::module& m, void* pCallstack);
void bind_edgedetector(pybind11::module& m, void* pCallstack);
void bind_featuretracker(pybind11::module& m, void* pCallstack);
void bind_apriltag(pybind11::module& m, void* pCallstack);
void bind_detectionparser(pybind11::module& m, void* pCallstack);
void bind_segmentationparser(pybind11::module& m, void* pCallstack);
void bind_uvc(pybind11::module& m, void* pCallstack);
void bind_thermal(pybind11::module& m, void* pCallstack);
void bind_tof(pybind11::module& m, void* pCallstack);
void bind_pointcloud(pybind11::module& m, void* pCallstack);
void bind_sync(pybind11::module& m, void* pCallstack);
void bind_messagedemux(pybind11::module& m, void* pCallstack);
void bind_hostnode(pybind11::module& m, void* pCallstack);
void bind_record(pybind11::module& m, void* pCallstack);
void bind_imagefilters(pybind11::module& m, void* pCallstack);
void bind_replay(pybind11::module& m, void* pCallstack);
void bind_imagealign(pybind11::module& m, void* pCallstack);
void bind_stitching(pybind11::module& m, void* pCallstack);
void bind_imgdetectionsfilter(pybind11::module& m, void* pCallstack);
void bind_align(pybind11::module& m, void* pCallstack);
void bind_rgbd(pybind11::module& m, void* pCallstack);
void bind_rectification(pybind11::module& m, void* pCallstack);
void bind_neuraldepth(pybind11::module& m, void* pCallstack);
void bind_gpustereo(pybind11::module& m, void* pCallstack);
void bind_depth(pybind11::module& m, void* pCallstack);
void bind_neuralassistedstereo(pybind11::module& m, void* pCallstack);
void bind_vpp(pybind11::module& m, void* pCallstack);
void bind_gate(pybind11::module& m, void* pCallstack);
#ifdef DEPTHAI_HAVE_BETA
void bind_beta_tofstereofusion(pybind11::module& m, void* pCallstack);
void bind_beta_classificationparser(pybind11::module& m, void* pCallstack);
void bind_beta_classificationsequenceparser(pybind11::module& m, void* pCallstack);
void bind_beta_embeddingsparser(pybind11::module& m, void* pCallstack);
void bind_beta_fastsamparser(pybind11::module& m, void* pCallstack);
void bind_beta_hrnetparser(pybind11::module& m, void* pCallstack);
void bind_beta_imageoutputparser(pybind11::module& m, void* pCallstack);
void bind_beta_keypointparser(pybind11::module& m, void* pCallstack);
void bind_beta_lanedetectionparser(pybind11::module& m, void* pCallstack);
void bind_beta_mapoutputparser(pybind11::module& m, void* pCallstack);
void bind_beta_mlsdparser(pybind11::module& m, void* pCallstack);
void bind_beta_mppalmdetectionparser(pybind11::module& m, void* pCallstack);
    #ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
void bind_beta_multi_device_calibration(pybind11::module& m, void* pCallstack);
    #endif
void bind_beta_pptextdetectionparser(pybind11::module& m, void* pCallstack);
void bind_beta_regressionparser(pybind11::module& m, void* pCallstack);
void bind_beta_rfdetrparser(pybind11::module& m, void* pCallstack);
void bind_beta_scrfdparser(pybind11::module& m, void* pCallstack);
void bind_beta_superanimalparser(pybind11::module& m, void* pCallstack);
void bind_beta_xfeatmonoparser(pybind11::module& m, void* pCallstack);
void bind_beta_xfeatstereoparser(pybind11::module& m, void* pCallstack);
void bind_beta_yunetparser(pybind11::module& m, void* pCallstack);
#endif
#ifdef DEPTHAI_HAVE_BASALT_SUPPORT
void bind_basaltnode(pybind11::module& m, void* pCallstack);
#endif
#ifdef DEPTHAI_HAVE_RTABMAP_SUPPORT
void bind_rtabmapvionode(pybind11::module& m, void* pCallstack);
void bind_rtabmapslamnode(pybind11::module& m, void* pCallstack);
#endif
#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
void bind_dynamic_calibration(pybind11::module& m, void* pCallstack);
void bind_auto_calibration(pybind11::module& m, void* pCallstack);
#endif
void NodeBindings::addToCallstack(std::deque<StackFunction>& callstack) {
    // Bind Node et al
    callstack.push_front(NodeBindings::bind);

    // Bind all other nodes
    callstack.push_front(bind_benchmark);
    callstack.push_front(bind_colorcamera);
    callstack.push_front(bind_camera);
    callstack.push_front(bind_monocamera);
    callstack.push_front(bind_stereodepth);
    callstack.push_front(bind_neuralnetwork);
    callstack.push_front(bind_videoencoder);
    // ImageManip's enum must be registered before PointCloud's methods bind on unwind.
    callstack.push_front(bind_pointcloud);
    callstack.push_front(bind_imagemanip);
    callstack.push_front(bind_warp);
    callstack.push_front(bind_spiout);
    callstack.push_front(bind_spiin);
    callstack.push_front(bind_detectionnetwork);
    callstack.push_front(bind_systemlogger);
    callstack.push_front(bind_script);
    callstack.push_front(bind_spatiallocationcalculator);
    callstack.push_front(bind_spatialdetectionnetwork);
    callstack.push_front(bind_objecttracker);
    callstack.push_front(bind_imu);
    callstack.push_front(bind_edgedetector);
    callstack.push_front(bind_featuretracker);
    callstack.push_front(bind_apriltag);
    callstack.push_front(bind_detectionparser);
    callstack.push_front(bind_segmentationparser);
    callstack.push_front(bind_uvc);
    callstack.push_front(bind_thermal);
    callstack.push_front(bind_tof);
    callstack.push_front(bind_sync);
    callstack.push_front(bind_messagedemux);
    callstack.push_front(bind_hostnode);
    callstack.push_front(bind_hostcamera);
    callstack.push_front(bind_display);
    callstack.push_front(bind_record);
    callstack.push_front(bind_imagefilters);
    callstack.push_front(bind_replay);
    callstack.push_front(bind_imagealign);
    callstack.push_front(bind_stitching);
    callstack.push_front(bind_imgdetectionsfilter);
    callstack.push_front(bind_align);
    callstack.push_front(bind_rgbd);
    callstack.push_front(bind_rectification);
    callstack.push_front(bind_neuraldepth);
    callstack.push_front(bind_gpustereo);
    callstack.push_front(bind_depth);
    callstack.push_front(bind_neuralassistedstereo);
    callstack.push_front(bind_vpp);
    callstack.push_front(bind_gate);
#ifdef DEPTHAI_HAVE_BETA
    callstack.push_front(bind_beta_tofstereofusion);
    callstack.push_front(bind_beta_classificationparser);
    callstack.push_front(bind_beta_classificationsequenceparser);
    callstack.push_front(bind_beta_embeddingsparser);
    callstack.push_front(bind_beta_fastsamparser);
    callstack.push_front(bind_beta_hrnetparser);
    callstack.push_front(bind_beta_imageoutputparser);
    callstack.push_front(bind_beta_keypointparser);
    callstack.push_front(bind_beta_lanedetectionparser);
    callstack.push_front(bind_beta_mapoutputparser);
    callstack.push_front(bind_beta_mlsdparser);
    callstack.push_front(bind_beta_mppalmdetectionparser);
    #ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
    callstack.push_front(bind_beta_multi_device_calibration);
    #endif
    callstack.push_front(bind_beta_pptextdetectionparser);
    callstack.push_front(bind_beta_regressionparser);
    callstack.push_front(bind_beta_rfdetrparser);
    callstack.push_front(bind_beta_scrfdparser);
    callstack.push_front(bind_beta_superanimalparser);
    callstack.push_front(bind_beta_xfeatmonoparser);
    callstack.push_front(bind_beta_xfeatstereoparser);
    callstack.push_front(bind_beta_yunetparser);
#endif
#ifdef DEPTHAI_HAVE_BASALT_SUPPORT
    callstack.push_front(bind_basaltnode);
#endif
#ifdef DEPTHAI_HAVE_RTABMAP_SUPPORT
    callstack.push_front(bind_rtabmapvionode);
    callstack.push_front(bind_rtabmapslamnode);
#endif
#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
    callstack.push_front(bind_dynamic_calibration);
    callstack.push_front(bind_auto_calibration);
#endif
}

void NodeBindings::bind(pybind11::module& m, void* pCallstack) {
    using namespace dai;
    using namespace std::chrono;

    //// Bindings for actual nodes
    // Move properties into nodes and nodes under 'node' submodule
    daiNodeModule = m.def_submodule("node");
    daiNodeInternalModule = m.def_submodule("node").def_submodule("internal");
#ifdef DEPTHAI_HAVE_BETA
    daiBetaNodeModule = m.def_submodule("beta", "Experimental APIs").def_submodule("node", "Experimental nodes");
    // v3.10 names of the classes that left beta in v3.12
    addMovedBetaNames(
        daiBetaNodeModule, "depthai.beta.node", {{"Stitching", daiNodeModule, "depthai.node"}, {"ImgDetectionsFilter", daiNodeModule, "depthai.node"}});
    addMovedBetaNames(m.def_submodule("beta"),
                      "depthai.beta",
                      {{"StitchingProperties", m, "depthai"}, {"ImgDetectionsFilterProperties", m, "depthai"}, {"ImgDetectionsFilterConfig", m, "depthai"}});
#endif

    // XLink bridge structures
    py::class_<dai::node::internal::XLinkInBridge, std::shared_ptr<dai::node::internal::XLinkInBridge>> pyXLinkInBridge(
        daiNodeInternalModule, "XLinkInBridge", DOC(dai, node, internal, XLinkInBridge));
    py::class_<dai::node::internal::XLinkOutBridge, std::shared_ptr<dai::node::internal::XLinkOutBridge>> pyXLinkOutBridge(
        daiNodeInternalModule, "XLinkOutBridge", DOC(dai, node, internal, XLinkOutBridge));
    py::class_<dai::node::internal::PeerLinkBridge, std::shared_ptr<dai::node::internal::PeerLinkBridge>> pyPeerLinkBridge(
        daiNodeInternalModule, "PeerLinkBridge", DOC(dai, node, internal, PeerLinkBridge));

    // Properties
    py::class_<Node, py::smart_holder> pyNode(m, "Node", DOC(dai, Node));

    py::class_<Node::Input, MessageQueue, py::smart_holder> pyInput(pyNode, "Input", DOC(dai, Node, Input));
    py::enum_<Node::Input::Type> nodeInputType(pyInput, "Type");
    py::class_<Node::Output, std::shared_ptr<Node::Output>> pyOutput(pyNode, "Output", DOC(dai, Node, Output));
    py::enum_<Node::Output::Type> nodeOutputType(pyOutput, "Type");
    py::class_<Properties, std::shared_ptr<Properties>> pyProperties(m, "Properties", DOC(dai, Properties));
    py::class_<Node::DatatypeHierarchy> nodeDatatypeHierarchy(pyNode, "DatatypeHierarchy", DOC(dai, Node, DatatypeHierarchy));

    py::class_<InputQueue, std::shared_ptr<InputQueue>> pyInputQueue(m, "InputQueue", DOC(dai, InputQueue));
    pyInputQueue.def("send", &InputQueue::send, py::arg("msg"), py::call_guard<py::gil_scoped_release>(), DOC(dai, InputQueue, send));
    pyInputQueue.def("trySend", &InputQueue::trySend, py::arg("msg"), py::call_guard<py::gil_scoped_release>(), DOC(dai, InputQueue, trySend));

    // Node::Id bindings
    py::class_<Node::Id>(pyNode, "Id", "Node identificator. Unique for every node on a single Pipeline");
    // Node::Connection bindings
    py::class_<Node::Connection> nodeConnection(pyNode, "Connection", DOC(dai, Node, Connection));
    // Node::InputMap bindings
    bindNodeMap<Node::InputMap>(pyNode, "InputMap").def("getSourceDevices", &Node::InputMap::getSourceDevices, DOC(dai, Node, InputMap, getSourceDevices));
    // Node::OutputMap bindings
    bindNodeMap<Node::OutputMap>(pyNode, "OutputMap");

    //     // NodeGroup
    py::class_<NodeGroup, Node, py::smart_holder> pyNodeGroup(m, "NodeGroup", DOC(dai, NodeGroup));

    // // Threaded & Device nodes
    py::class_<ThreadedNode, Node, py::smart_holder> pyThreadedNode(m, "ThreadedNode", DOC(dai, ThreadedNode));
    py::class_<DeviceNode, ThreadedNode, py::smart_holder> pyDeviceNode(m, "DeviceNode", DOC(dai, DeviceNode));

    using BlockPipelineEvent = dai::utility::PipelineEventDispatcherInterface::BlockPipelineEvent;

    py::class_<BlockPipelineEvent, std::shared_ptr<BlockPipelineEvent>> pyBlockEvent(
        m, "BlockPipelineEvent", DOC(dai, utility, PipelineEventDispatcherInterface, BlockPipelineEvent));

    // Device Nodegroup
    py::class_<DeviceNodeGroup, DeviceNode, py::smart_holder> pyDeviceNodeGroup(m, "DeviceNodeGroup", DOC(dai, DeviceNodeGroup));

    ///////////////////////////////////////////////////////////////////////
    ///////////////////////////////////////////////////////////////////////
    ///////////////////////////////////////////////////////////////////////
    // Call the rest of the type defines, then perform the actual bindings
    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);
    // Actual bindings
    ///////////////////////////////////////////////////////////////////////
    ///////////////////////////////////////////////////////////////////////
    ///////////////////////////////////////////////////////////////////////

    ////////////////////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////////////////////
    // Node Bindings after properties, so types are resolved
    ////////////////////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////////////////////

    // Base 'Node' class binding

    nodeDatatypeHierarchy.def(py::init<DatatypeEnum, bool>())
        .def_readwrite("datatype", &Node::DatatypeHierarchy::datatype)
        .def_readwrite("descendants", &Node::DatatypeHierarchy::descendants);

    // XLink internal node bindings
    py::class_<node::internal::XLinkIn, DeviceNode, py::smart_holder> pyXLinkIn(
        daiNodeInternalModule, "XLinkIn", DOC(dai, node, internal, XLinkIn));
    py::class_<node::internal::XLinkOut, DeviceNode, py::smart_holder> pyXLinkOut(
        daiNodeInternalModule, "XLinkOut", DOC(dai, node, internal, XLinkOut));
    py::class_<node::internal::XLinkInHost, Node, py::smart_holder> pyXLinkInHost(
        daiNodeInternalModule, "XLinkInHost", DOC(dai, node, internal, XLinkInHost));
    py::class_<node::internal::XLinkOutHost, Node, py::smart_holder> pyXLinkOutHost(
        daiNodeInternalModule, "XLinkOutHost", DOC(dai, node, internal, XLinkOutHost));
    py::class_<node::internal::PeerLinkOut, DeviceNode, py::smart_holder> pyPeerLinkOut(
        daiNodeInternalModule, "PeerLinkOut", DOC(dai, node, internal, PeerLinkOut));
    py::class_<node::internal::PeerLinkIn, DeviceNode, py::smart_holder> pyPeerLinkIn(
        daiNodeInternalModule, "PeerLinkIn", DOC(dai, node, internal, PeerLinkIn));

    // XLink bridge bindings
    pyXLinkInBridge.def_readonly("xLinkOutHost", &dai::node::internal::XLinkInBridge::xLinkOutHost, DOC(dai, node, internal, XLinkInBridge, xLinkOutHost))
        .def_readonly("xLinkIn", &dai::node::internal::XLinkInBridge::xLinkIn, DOC(dai, node, internal, XLinkInBridge, xLinkIn));
    pyXLinkOutBridge.def_readonly("xLinkOut", &dai::node::internal::XLinkOutBridge::xLinkOut, DOC(dai, node, internal, XLinkOutBridge, xLinkOut))
        .def_readonly("xLinkInHost", &dai::node::internal::XLinkOutBridge::xLinkInHost, DOC(dai, node, internal, XLinkOutBridge, xLinkInHost));
    pyPeerLinkBridge.def_readonly("peerLinkOut", &dai::node::internal::PeerLinkBridge::peerLinkOut, DOC(dai, node, internal, PeerLinkBridge, peerLinkOut))
        .def_readonly("peerLinkIn", &dai::node::internal::PeerLinkBridge::peerLinkIn, DOC(dai, node, internal, PeerLinkBridge, peerLinkIn));

    // Bind XLink node methods
    pyXLinkIn.def("setStreamName", &node::internal::XLinkIn::setStreamName, py::arg("name"), DOC(dai, node, internal, XLinkIn, setStreamName))
        .def("getStreamName", &node::internal::XLinkIn::getStreamName, DOC(dai, node, internal, XLinkIn, getStreamName))
        .def("setMaxDataSize", &node::internal::XLinkIn::setMaxDataSize, py::arg("maxDataSize"), DOC(dai, node, internal, XLinkIn, setMaxDataSize))
        .def("getMaxDataSize", &node::internal::XLinkIn::getMaxDataSize, DOC(dai, node, internal, XLinkIn, getMaxDataSize))
        .def("setNumFrames", &node::internal::XLinkIn::setNumFrames, py::arg("numFrames"), DOC(dai, node, internal, XLinkIn, setNumFrames))
        .def("getNumFrames", &node::internal::XLinkIn::getNumFrames, DOC(dai, node, internal, XLinkIn, getNumFrames))
        .def_readonly("out", &node::internal::XLinkIn::out, DOC(dai, node, internal, XLinkIn, out));

    pyXLinkOut.def("setStreamName", &node::internal::XLinkOut::setStreamName, py::arg("name"), DOC(dai, node, internal, XLinkOut, setStreamName))
        .def("getStreamName", &node::internal::XLinkOut::getStreamName, DOC(dai, node, internal, XLinkOut, getStreamName))
        .def("setFpsLimit", &node::internal::XLinkOut::setFpsLimit, py::arg("fps"), DOC(dai, node, internal, XLinkOut, setFpsLimit))
        .def("getFpsLimit", &node::internal::XLinkOut::getFpsLimit, DOC(dai, node, internal, XLinkOut, getFpsLimit))
        .def("setPacketSize", &node::internal::XLinkOut::setPacketSize, py::arg("packetSize"), DOC(dai, node, internal, XLinkOut, setPacketSize))
        .def("getPacketSize", &node::internal::XLinkOut::getPacketSize, DOC(dai, node, internal, XLinkOut, getPacketSize))
        .def("setBytesPerSecondLimit",
             &node::internal::XLinkOut::setBytesPerSecondLimit,
             py::arg("bytesPerSecondLimit"),
             DOC(dai, node, internal, XLinkOut, setBytesPerSecondLimit))
        .def("getBytesPerSecondLimit", &node::internal::XLinkOut::getBytesPerSecondLimit, DOC(dai, node, internal, XLinkOut, getBytesPerSecondLimit))
        .def("setMetadataOnly", &node::internal::XLinkOut::setMetadataOnly, py::arg("metadataOnly"), DOC(dai, node, internal, XLinkOut, setMetadataOnly))
        .def("getMetadataOnly", &node::internal::XLinkOut::getMetadataOnly, DOC(dai, node, internal, XLinkOut, getMetadataOnly))
        .def_readonly("input", &node::internal::XLinkOut::input, DOC(dai, node, internal, XLinkOut, input));

    pyXLinkInHost.def("setStreamName", &node::internal::XLinkInHost::setStreamName, py::arg("name"), DOC(dai, node, internal, XLinkInHost, setStreamName))
        .def_readonly("out", &node::internal::XLinkInHost::out, DOC(dai, node, internal, XLinkInHost, out));

    pyXLinkOutHost.def("setStreamName", &node::internal::XLinkOutHost::setStreamName, py::arg("name"), DOC(dai, node, internal, XLinkOutHost, setStreamName))
        .def_readonly("in", &node::internal::XLinkOutHost::in, DOC(dai, node, internal, XLinkOutHost, in));

    // Peer-link (direct device-to-device) node methods
    pyPeerLinkOut.def("setStreamName", &node::internal::PeerLinkOut::setStreamName, py::arg("name"), DOC(dai, node, internal, PeerLinkOut, setStreamName))
        .def("getStreamName", &node::internal::PeerLinkOut::getStreamName, DOC(dai, node, internal, PeerLinkOut, getStreamName))
        .def("setFpsLimit", &node::internal::PeerLinkOut::setFpsLimit, py::arg("fps"), DOC(dai, node, internal, PeerLinkOut, setFpsLimit))
        .def("getFpsLimit", &node::internal::PeerLinkOut::getFpsLimit, DOC(dai, node, internal, PeerLinkOut, getFpsLimit))
        .def_readonly("input", &node::internal::PeerLinkOut::input, DOC(dai, node, internal, PeerLinkOut, input));

    pyPeerLinkIn.def("setStreamName", &node::internal::PeerLinkIn::setStreamName, py::arg("name"), DOC(dai, node, internal, PeerLinkIn, setStreamName))
        .def("getStreamName", &node::internal::PeerLinkIn::getStreamName, DOC(dai, node, internal, PeerLinkIn, getStreamName))
        .def("setProducerEndpoints",
             &node::internal::PeerLinkIn::setProducerEndpoints,
             py::arg("endpoints"),
             DOC(dai, node, internal, PeerLinkIn, setProducerEndpoints))
        .def("getProducerEndpoints", &node::internal::PeerLinkIn::getProducerEndpoints, DOC(dai, node, internal, PeerLinkIn, getProducerEndpoints))
        .def_readonly("out", &node::internal::PeerLinkIn::out, DOC(dai, node, internal, PeerLinkIn, out));

    // Node::Input bindings
    nodeInputType.value("SReceiver", Node::Input::Type::SReceiver).value("MReceiver", Node::Input::Type::MReceiver);

    pyInput
        .def(py::init([](Node& parent,
                         const std::string& name,
                         const std::string& group,
                         bool blocking,
                         int queueSize,
                         std::vector<Node::DatatypeHierarchy> types,
                         bool waitForMessage) {
                 PyErr_WarnEx(PyExc_DeprecationWarning, "Constructing Input explicitly is deprecated, use createInput method instead.", 1);
                 return std::shared_ptr<Node::Input>(new Node::Input(parent, {name, group, blocking, queueSize, types, waitForMessage}));
             }),
             py::arg("parent"),
             py::arg("name") = Node::InputDescription{}.name,
             py::arg("group") = Node::InputDescription{}.group,
             py::arg("blocking") = Node::InputDescription{}.blocking,
             py::arg("queueSize") = Node::InputDescription{}.queueSize,
             py::arg("types") = Node::InputDescription{}.types,
             py::arg("waitForMessage") = Node::InputDescription{}.waitForMessage,
             py::keep_alive<1, 0>())
        .def("getGroup", &dai::Node::Input::getGroup, DOC(dai, Node, Input, getGroup))
        .def("setGroup", &dai::Node::Input::setGroup, py::arg("group"), DOC(dai, Node, Input, setGroup))
        .def("getType", &dai::Node::Input::getType, DOC(dai, Node, Input, getType))
        .def("isConnected", &dai::Node::Input::isConnected, DOC(dai, Node, Input, isConnected))
        .def_readwrite("possibleDatatypes", &Node::Input::possibleDatatypes, DOC(dai, Node, Input, possibleDatatypes))
        .def("getParent",
             static_cast<const Node& (Node::Input::*)() const>(&Node::Input::getParent),
             py::return_value_policy::reference_internal,
             DOC(dai, Node, Input, getParent))
        .def("getParent",
             static_cast<Node& (Node::Input::*)()>(&Node::Input::getParent),
             py::return_value_policy::reference_internal,
             DOC(dai, Node, Input, getParent))
        .def("getPossibleDatatypes", &Node::Input::getPossibleDatatypes, DOC(dai, Node, Input, getPossibleDatatypes))
        .def("setPossibleDatatypes", &Node::Input::setPossibleDatatypes, py::arg("types"), DOC(dai, Node, Input, setPossibleDatatypes))
        .def(
            "setPossibleDatatypes",
            [](Node::Input& input, const std::vector<std::tuple<DatatypeEnum, bool>>& types) {
                std::vector<Node::DatatypeHierarchy> converted;
                converted.reserve(types.size());
                for(const auto& t : types) {
                    converted.emplace_back(std::get<0>(t), std::get<1>(t));
                }
                input.setPossibleDatatypes(converted);
            },
            py::arg("types"),
            DOC(dai, Node, Input, setPossibleDatatypes))
        .def("setWaitForMessage", &Node::Input::setWaitForMessage, py::arg("waitForMessage"), DOC(dai, Node, Input, setWaitForMessage))
        .def("getWaitForMessage", &Node::Input::getWaitForMessage, DOC(dai, Node, Input, getWaitForMessage))
        .def("setReusePreviousMessage", &Node::Input::setReusePreviousMessage, py::arg("reusePreviousMessage"), DOC(dai, Node, Input, setReusePreviousMessage))
        .def("getReusePreviousMessage", &Node::Input::getReusePreviousMessage, DOC(dai, Node, Input, getReusePreviousMessage))
        .def("createInputQueue",
             &Node::Input::createInputQueue,
             py::arg("maxSize") = Node::Input::INPUT_QUEUE_DEFAULT_MAX_SIZE,
             py::arg("blocking") = Node::Input::INPUT_QUEUE_DEFAULT_BLOCKING,
             DOC(dai, Node, Input, createInputQueue))
        .def("getXLinkBridge", &Node::Input::getXLinkBridge, DOC(dai, Node, Input, getXLinkBridge))
        .def("getSourceDevice", &Node::Input::getSourceDevice, DOC(dai, Node, Input, getSourceDevice));

    // Node::Output bindings
    nodeOutputType.value("MSender", Node::Output::Type::MSender).value("SSender", Node::Output::Type::SSender);
    pyOutput
        .def(py::init([](Node& parent, const std::string& name, const std::string& group, std::vector<Node::DatatypeHierarchy> types) {
                 PyErr_WarnEx(PyExc_DeprecationWarning, "Constructing Output explicitly is deprecated, use createOutput method instead.", 1);
                 return std::shared_ptr<Node::Output>(new Node::Output(parent, {name, group, std::move(types)}));
             }),
             py::arg("parent"),
             py::arg("name") = Node::OutputDescription{}.name,
             py::arg("group") = Node::OutputDescription{}.group,
             py::arg("possibleDatatypes") = Node::OutputDescription{}.types,
             py::keep_alive<1, 0>())
        .def("getGroup", &dai::Node::Output::getGroup, DOC(dai, Node, Output, getGroup))
        .def("setGroup", &dai::Node::Output::setGroup, py::arg("group"), DOC(dai, Node, Output, setGroup))
        .def("getType", &dai::Node::Output::getType, DOC(dai, Node, Output, getType))
        .def("setName", &dai::Node::Output::setName, py::arg("name"), DOC(dai, Node, Output, setName))
        .def("getPossibleDatatypes", &Node::Output::getPossibleDatatypes, DOC(dai, Node, Output, getPossibleDatatypes))
        .def("setPossibleDatatypes", &Node::Output::setPossibleDatatypes, py::arg("types"), DOC(dai, Node, Output, setPossibleDatatypes))
        .def(
            "setPossibleDatatypes",
            [](Node::Output& output, const std::vector<std::tuple<DatatypeEnum, bool>>& types) {
                std::vector<Node::DatatypeHierarchy> converted;
                converted.reserve(types.size());
                for(const auto& t : types) {
                    converted.emplace_back(std::get<0>(t), std::get<1>(t));
                }
                output.setPossibleDatatypes(converted);
            },
            py::arg("types"),
            DOC(dai, Node, Output, setPossibleDatatypes))
        .def("getParent",
             static_cast<const Node& (Node::Output::*)() const>(&Node::Output::getParent),
             py::return_value_policy::reference_internal,
             DOC(dai, Node, Output, getParent))
        .def("getParent",
             static_cast<Node& (Node::Output::*)()>(&Node::Output::getParent),
             py::return_value_policy::reference_internal,
             DOC(dai, Node, Output, getParent))
        .def("isSamePipeline", &Node::Output::isSamePipeline, py::arg("input"), DOC(dai, Node, Output, isSamePipeline))
        .def("canConnect", &Node::Output::canConnect, py::arg("input"), DOC(dai, Node, Output, canConnect))
        .def("createOutputQueue",
             &Node::Output::createOutputQueue,
             py::arg("maxSize") = Node::Output::OUTPUT_QUEUE_DEFAULT_MAX_SIZE,
             py::arg("blocking") = Node::Output::OUTPUT_QUEUE_DEFAULT_BLOCKING,
             DOC(dai, Node, Output, createOutputQueue))
        .def("link", static_cast<void (Node::Output::*)(Node::Input&)>(&Node::Output::link), py::arg("input"), DOC(dai, Node, Output, link))
        .def("unlink", static_cast<void (Node::Output::*)(Node::Input&)>(&Node::Output::unlink), py::arg("input"), DOC(dai, Node, Output, unlink))
        .def("send", &Node::Output::send, py::arg("msg"), DOC(dai, Node, Output, send), py::call_guard<py::gil_scoped_release>())
        .def("getName", &Node::Output::getName, DOC(dai, Node, Output, getName))
        .def("trySend", &Node::Output::trySend, py::arg("msg"), py::call_guard<py::gil_scoped_release>(), DOC(dai, Node, Output, trySend))
        .def("getXLinkBridge", &Node::Output::getXLinkBridge, DOC(dai, Node, Output, getXLinkBridge))
        .def("getPeerLinkBridges", &Node::Output::getPeerLinkBridges, DOC(dai, Node, Output, getPeerLinkBridges));

    nodeConnection.def_readwrite("outputId", &Node::Connection::outputId, DOC(dai, Node, Connection, outputId))
        .def_readwrite("outputName", &Node::Connection::outputName, DOC(dai, Node, Connection, outputName))
        .def_readwrite("outputGroup", &Node::Connection::outputGroup, DOC(dai, Node, Connection, outputGroup))
        .def_readwrite("inputId", &Node::Connection::inputId, DOC(dai, Node, Connection, inputId))
        .def_readwrite("inputName", &Node::Connection::inputName, DOC(dai, Node, Connection, inputName))
        .def_readwrite("inputGroup", &Node::Connection::inputGroup, DOC(dai, Node, Connection, inputGroup));

    pyNode.def("getAlias", &dai::Node::getAlias, DOC(dai, Node, getAlias))
        .def("setAlias", &dai::Node::setAlias, py::arg("alias"), DOC(dai, Node, setAlias))
        .def("getInputRef",
             py::overload_cast<const std::string&>(&dai::Node::getInputRef),
             py::arg("name"),
             py::return_value_policy::reference_internal,
             DOC(dai, Node, getInputRef))
        .def("getInputRef",
             py::overload_cast<const std::string&, const std::string&>(&dai::Node::getInputRef),
             py::arg("group"),
             py::arg("name"),
             py::return_value_policy::reference_internal,
             DOC(dai, Node, getInputRef))
        .def("getOutputRef",
             py::overload_cast<const std::string&>(&dai::Node::getOutputRef),
             py::arg("name"),
             py::return_value_policy::reference_internal,
             DOC(dai, Node, getOutputRef))
        .def("getOutputRef",
             py::overload_cast<const std::string&, const std::string&>(&dai::Node::getOutputRef),
             py::arg("group"),
             py::arg("name"),
             py::return_value_policy::reference_internal,
             DOC(dai, Node, getOutputRef))
        .def("getInputMapRef", &dai::Node::getInputMapRef, py::arg("group"), py::return_value_policy::reference_internal, DOC(dai, Node, getInputMapRef))
        .def("getOutputMapRef", &dai::Node::getOutputMapRef, py::arg("group"), py::return_value_policy::reference_internal, DOC(dai, Node, getOutputMapRef))
        .def("isSourceNode", &dai::Node::isSourceNode, DOC(dai, Node, isSourceNode))
        .def("getAllNodes", &dai::Node::getAllNodes, DOC(dai, Node, getAllNodes))
        .def("runOnHost", &dai::Node::runOnHost, DOC(dai, Node, runOnHost))
        .def("isBuiltInNode", &dai::Node::isBuiltInNode, DOC(dai, Node, isBuiltInNode))
        .def_readonly("id", &Node::id, DOC(dai, Node, id))
        .def("getName", &Node::getName, DOC(dai, Node, getName))
        .def("getOutputs", &Node::getOutputs, DOC(dai, Node, getOutputs))
        .def("getInputs", &Node::getInputs, DOC(dai, Node, getInputs))
        .def("stopPipeline", &Node::stopPipeline, DOC(dai, Node, stopPipeline), py::call_guard<py::gil_scoped_release>())
        .def("getOutputRefs",
             static_cast<std::vector<Node::Output*> (Node::*)()>(&Node::getOutputRefs),
             DOC(dai, Node, getOutputRefs),
             py::return_value_policy::reference_internal)
        .def("getInputRefs",
             static_cast<std::vector<Node::Input*> (Node::*)()>(&Node::getInputRefs),
             DOC(dai, Node, getInputRefs),
             py::return_value_policy::reference_internal)
        .def("getOutputRefs",
             static_cast<std::vector<const Node::Output*> (Node::*)() const>(&Node::getOutputRefs),
             DOC(dai, Node, getOutputRefs),
             py::return_value_policy::reference_internal)
        .def("getInputRefs",
             static_cast<std::vector<const Node::Input*> (Node::*)() const>(&Node::getInputRefs),
             DOC(dai, Node, getInputRefs),
             py::return_value_policy::reference_internal)
        .def("getInputMapRefs",
             static_cast<std::vector<Node::InputMap*> (Node::*)()>(&Node::getInputMapRefs),
             DOC(dai, Node, getInputMapRefs),
             py::return_value_policy::reference_internal)
        .def("getOutputMapRefs",
             static_cast<std::vector<Node::OutputMap*> (Node::*)()>(&Node::getOutputMapRefs),
             DOC(dai, Node, getOutputMapRefs),
             py::return_value_policy::reference_internal)
        .def("getParentPipeline", py::overload_cast<>(&Node::getParentPipeline), DOC(dai, Node, getParentPipeline))
        .def("getParentPipeline", py::overload_cast<>(&Node::getParentPipeline, py::const_), DOC(dai, Node, getParentPipeline))
        .def("getAssetManager",
             static_cast<const AssetManager& (Node::*)() const>(&Node::getAssetManager),
             py::return_value_policy::reference_internal,
             DOC(dai, Node, getAssetManager))
        .def("getAssetManager",
             static_cast<AssetManager& (Node::*)()>(&Node::getAssetManager),
             py::return_value_policy::reference_internal,
             DOC(dai, Node, getAssetManager))
        .def("add", &Node::add, py::arg("node"), DOC(dai, Node, add));

    pyThreadedNode.def("trace", [](dai::ThreadedNode& node, const std::string& msg) { node.pimpl->logger->trace(msg); })
        .def("debug", [](dai::ThreadedNode& node, const std::string& msg) { node.pimpl->logger->debug(msg); })
        .def("info", [](dai::ThreadedNode& node, const std::string& msg) { node.pimpl->logger->info(msg); })
        .def("warn", [](dai::ThreadedNode& node, const std::string& msg) { node.pimpl->logger->warn(msg); })
        .def("error", [](dai::ThreadedNode& node, const std::string& msg) { node.pimpl->logger->error(msg); })
        .def("critical", [](dai::ThreadedNode& node, const std::string& msg) { node.pimpl->logger->critical(msg); })
        .def("isRunning", &ThreadedNode::isRunning, DOC(dai, ThreadedNode, isRunning))
        .def("mainLoop", &ThreadedNode::mainLoop, DOC(dai, ThreadedNode, mainLoop))
        .def("setLogLevel", &ThreadedNode::setLogLevel, DOC(dai, ThreadedNode, setLogLevel))
        .def("getLogLevel", &ThreadedNode::getLogLevel, DOC(dai, ThreadedNode, getLogLevel))
        .def_readonly("pipelineEventOutput", &ThreadedNode::pipelineEventOutput, DOC(dai, ThreadedNode, pipelineEventOutput))
        .def(
            "inputBlockEvent", [](ThreadedNode& node) { return node.inputBlockEvent(false); }, DOC(dai, ThreadedNode, inputBlockEvent))
        .def(
            "outputBlockEvent", [](ThreadedNode& node) { return node.outputBlockEvent(false); }, DOC(dai, ThreadedNode, outputBlockEvent))
        .def(
            "blockEvent",
            [](ThreadedNode& node, PipelineEvent::Type type, std::string source) { return node.blockEvent(type, source, false); },
            py::arg("type"),
            py::arg("source"),
            DOC(dai, ThreadedNode, blockEvent));

    pyDeviceNode.def("getDevice", &DeviceNode::getDevice, DOC(dai, DeviceNode, getDevice));

    pyBlockEvent.def("cancel", &BlockPipelineEvent::cancel, DOC(dai, utility, PipelineEventDispatcherInterface, BlockPipelineEvent, cancel))
        .def("setQueueSize",
             &BlockPipelineEvent::setQueueSize,
             py::arg("size"),
             DOC(dai, utility, PipelineEventDispatcherInterface, BlockPipelineEvent, setQueueSize))
        .def("setEndTimestamp",
             &BlockPipelineEvent::setEndTimestamp,
             py::arg("timestamp"),
             DOC(dai, utility, PipelineEventDispatcherInterface, BlockPipelineEvent, setEndTimestamp))
        .def("__enter__",
             [](BlockPipelineEvent& b) -> BlockPipelineEvent& {
                 b.start();
                 return b;
             })
        .def("__exit__", [](BlockPipelineEvent& b, py::object, py::object, py::object) {
            py::gil_scoped_release release;
            b.end();
        });
}
