#pragma once

#include "depthai/pipeline/DeviceNode.hpp"
#include "depthai/pipeline/Node.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "hedley/hedley.h"
#include "pybind11/stl_bind.h"
#include "pybind11_common.hpp"

extern std::vector<std::pair<py::handle, std::function<py::object(dai::Pipeline&, py::object class_, const std::shared_ptr<dai::Device>& device)>>>
    pyNodeCreateMap;
extern py::handle daiNodeModule;
extern py::handle daiNodeInternalModule;
extern py::handle daiBetaNodeModule;

template <typename T>
py::object createBoundNode(dai::Pipeline& p, py::object class_, const std::shared_ptr<dai::Device>& device) {
    if constexpr(std::is_base_of_v<dai::DeviceNode, T>) {
        if(device) return py::cast(p.createForDevice<T>(device));
    } else {
        if(device) throw std::invalid_argument(std::string(py::str(class_)) + " is a host node and cannot be created for a specific device");
    }
    return py::cast(p.create<T>());  // Cast as T: the device can return a subclass of T that has no bindings
}

template <typename T, typename DERIVED = dai::DeviceNode>
py::class_<T, DERIVED, py::smart_holder> addNode(const char* name, const char* docstring = nullptr) {
    auto node = py::class_<T, DERIVED, py::smart_holder>(daiNodeModule, name, docstring);
    pyNodeCreateMap.push_back(std::make_pair(node, &createBoundNode<T>));
    return node;
}

template <typename T, typename DERIVED = dai::DeviceNode>
py::class_<T, DERIVED, py::smart_holder> addNodeInternal(const char* name, const char* docstring = nullptr) {
    auto node = py::class_<T, DERIVED, py::smart_holder>(daiNodeInternalModule, name, docstring);
    pyNodeCreateMap.push_back(std::make_pair(node, &createBoundNode<T>));
    return node;
}

template <typename T, typename DERIVED = dai::DeviceNode>
py::class_<T, DERIVED, py::smart_holder> addBetaNode(const char* name, const char* docstring = nullptr) {
    auto node = py::class_<T, DERIVED, py::smart_holder>(daiBetaNodeModule, name, docstring);
    pyNodeCreateMap.push_back(std::make_pair(node, &createBoundNode<T>));
    return node;
}

template <typename T, typename DERIVED = dai::DeviceNode>
py::class_<T, DERIVED, py::smart_holder> addNodeAbstract(const char* name, const char* docstring = nullptr) {
    auto node = py::class_<T, DERIVED, py::smart_holder>(daiNodeModule, name, docstring);
    pyNodeCreateMap.push_back(std::make_pair(node, [](dai::Pipeline& p, py::object class_, const std::shared_ptr<dai::Device>& device) -> py::object {
        (void)p;
        (void)device;
        throw std::invalid_argument(std::string(py::str(class_)) + " is an abstract node. Choose an appropriate derived node instead");
        return py::none();
    }));
    return node;
}

#define ADD_NODE(NodeName) addNode<NodeName>(#NodeName, DOC(dai, node, NodeName))
#define ADD_NODE_DERIVED(NodeName, Derived) addNode<NodeName, Derived>(#NodeName, DOC(dai, node, NodeName))
#define ADD_NODE_INTERNAL(NodeName) addNodeInternal<NodeName>(#NodeName, DOC(dai, node, internal, NodeName))
#define ADD_NODE_ABSTRACT(NodeName) addNodeAbstract<NodeName>(#NodeName, DOC(dai, node, NodeName))
#define ADD_NODE_DERIVED_ABSTRACT(NodeName, Derived) addNodeAbstract<NodeName, Derived>(#NodeName, DOC(dai, node, NodeName))
#define ADD_NODE_DOC(NodeName, docstring) addNode<NodeName>(#NodeName, docstring)
#define ADD_NODE_DERIVED_DOC(NodeName, Derived, docstring) addNode<NodeName, Derived>(#NodeName, docstring)
#define ADD_BETA_NODE_DERIVED(NodeName, Derived) addBetaNode<NodeName, Derived>(#NodeName, DOC(dai, beta, node, NodeName))
