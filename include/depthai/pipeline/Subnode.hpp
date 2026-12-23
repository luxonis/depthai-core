#pragma once

#include <depthai/pipeline/DeviceNode.hpp>
#include <depthai/pipeline/Node.hpp>
#include <memory>
#include <string>
#include <type_traits>

namespace dai {

namespace detail {
template <typename T, typename = void>
struct HasNodeName : std::false_type {};
template <typename T>
struct HasNodeName<T, std::void_t<decltype(T::NAME)>> : std::true_type {};
}  // namespace detail

template <typename T>
class Subnode {
    std::shared_ptr<Node> node;

   public:
    Subnode(Node& parent, std::string alias) {
        if(!parent.configureMode) {
            if constexpr(std::is_base_of_v<DeviceNode, T> && detail::HasNodeName<T>::value) {
                if(auto* deviceParent = dynamic_cast<DeviceNode*>(&parent)) node = DeviceNode::createLocal(T::NAME, deviceParent->getDevice());
            }
            if(node == nullptr) node = std::make_shared<T>();
            node->setAlias(alias);

            if(auto deviceNode = std::dynamic_pointer_cast<DeviceNode>(node); deviceNode != nullptr) {
                if(dynamic_cast<DeviceNode*>(&parent) == nullptr) {
                    if(std::dynamic_pointer_cast<HostRunnable>(node) == nullptr) {
                        throw std::runtime_error("The parent node of a non HostRunnable DeviceNode must be a DeviceNode");
                    }
                } else {
                    deviceNode->setDevice(dynamic_cast<DeviceNode*>(&parent)->getDevice());
                }
            }

            parent.add(node);  // Node::add, not nodeMap.push_back: it runs adoptSubtree, else lazy subnodes get no parent

            node->buildInternal();
        } else {
            node = std::make_shared<T>();  // From a schema, where the subnode is a node of its own: this detached one is a target for references
        }

        parent.nodeRefs.push_back(&node);
    }
    T& operator*() const noexcept {
        return *std::static_pointer_cast<T>(node).get();
    }
    T* operator->() const noexcept {
        return std::static_pointer_cast<T>(node).get();
    }
};

}  // namespace dai
