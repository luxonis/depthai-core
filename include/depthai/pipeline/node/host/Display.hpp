#pragma once

#include <depthai/pipeline/ThreadedHostNode.hpp>
#include <depthai/pipeline/datatype/ImgFrame.hpp>

namespace dai {
namespace node {
class Display : public dai::NodeCRTP<ThreadedHostNode, Display> {
   private:
    std::string name;

   public:
    explicit Display(std::string name = "Display");
    Input input{*this, {}};
    /**
     * Set the name of the window that shows the frames. Call it before the pipeline starts.
     */
    Display& setWindowName(std::string windowName);
    /**
     * Get the name of the window that shows the frames.
     */
    std::string getWindowName() const;
    void run() override;
};
}  // namespace node
}  // namespace dai