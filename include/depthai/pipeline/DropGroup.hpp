#pragma once

#include <chrono>
#include <cstdint>
#include <memory>

namespace dai {

class PipelineImpl;

/**
 * The inputs of a drop group hand out frames only in complete sets: one frame per input, all of one capture instant
 * (timestamps within the tolerance). When one input loses the frame of an instant, every input of the group drops it.
 * Create a group with Pipeline::createDropGroup and add inputs to it with Node::Input::setDropGroup.
 * A copy is the same group.
 */
class DropGroup {
    friend class PipelineImpl;

   public:
    /// No group
    DropGroup() = default;

    /**
     * @returns The id of the group, unique in its pipeline; -1 means no group
     */
    int32_t getId() const;

    /**
     * @returns Frames whose timestamps differ by at most this much belong to one set
     */
    std::chrono::nanoseconds getTolerance() const;

    /**
     * Set the tolerance, before or while the pipeline runs. A running pipeline uses it from the group's next set on,
     * on the host and on the devices. While it runs, each device with inputs of the group needs its UDP timesync link.
     *
     * @param tolerance Frames whose timestamps differ by at most this much belong to one set
     */
    void setTolerance(std::chrono::nanoseconds tolerance);

   private:
    DropGroup(int32_t id, std::weak_ptr<PipelineImpl> pipeline);
    std::shared_ptr<PipelineImpl> getPipeline() const;

    int32_t id = -1;
    std::weak_ptr<PipelineImpl> pipeline;
};

}  // namespace dai
