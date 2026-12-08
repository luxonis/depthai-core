#pragma once

#include <chrono>
#include <memory>

#include "depthai-shared/datatype/RawCameraRecoveryEvent.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"

namespace dai {

/**
 * CameraRecoveryEvent message. An event of the automatic recovery of a camera that stops sending frames.
 * Cameras send it on their recoveryEvents output, once for each event and not for each frame.
 * getTimestamp() is the time of the event (host clock), getSequenceNum() counts the events of the camera.
 * On CameraControl::requestRecoveryStatus() the camera sends its journal: one SUMMARY, then one HISTORY for each of
 * its last 8 incidents, oldest first. The *AgeMs fields are relative to getTimestamp().
 */
class CameraRecoveryEvent : public Buffer {
    std::shared_ptr<RawBuffer> serialize() const override;
    RawCameraRecoveryEvent& event;

   public:
    using Type = RawCameraRecoveryEvent::Type;
    using Outcome = RawCameraRecoveryEvent::Outcome;
    using FaultLocation = RawCameraRecoveryEvent::FaultLocation;
    using FaultDetail = RawCameraRecoveryEvent::FaultDetail;

    /**
     * Construct CameraRecoveryEvent message.
     */
    CameraRecoveryEvent();
    explicit CameraRecoveryEvent(std::shared_ptr<RawCameraRecoveryEvent> ptr);
    virtual ~CameraRecoveryEvent() = default;

    /// Camera of the event
    CameraBoardSocket& socket;
    /// Event type
    Type& type;
    /// Incident number of this camera (1, 2, ...). 0 when the event is not part of an incident
    std::uint32_t& incident;
    /// Time from the last frame before the incident to this event, in milliseconds. 0 when not known
    std::uint32_t& lastFrameAgeMs;
    /// Recovery operations in the incident
    std::uint32_t& attempts;
    /// Recovery operations in the incident that failed
    std::uint32_t& failures;
    /// Level of the last recovery operation: -1 none, 0 restart of the stream, 1 restart of the capture, 2 full reconfiguration
    std::int32_t& level;
    /// Error code of the last recovery operation (errno), 0 for no error
    std::int32_t& error;
    /// State of the incident after this event
    Outcome& outcome;
    /// The recovery of this camera is on. For START_FAILED: the recovery will program the sensor
    bool& recoveryEnabled;
    /// Time from the start of the incident (its first recovery action) to this event, in milliseconds
    std::uint32_t& startedAgeMs;
    /// Time from the start of the incident to the first frame after the stall, in milliseconds. 0 when no frame came yet
    std::uint32_t& firstFrameDelayMs;
    /// Time from the start of the incident to its end, in milliseconds. 0 while the incident is open
    std::uint32_t& durationMs;
    /// Total time of the recovery operations of the incident, in milliseconds
    std::uint32_t& operationMs;
    /// Recovery operations of the incident that waited for a busy resource
    std::uint32_t& deferred;
    /// Frame phase corrections of the incident (paired cameras)
    std::uint32_t& corrections;
    /// Incidents of this camera since the pipeline started
    std::uint32_t& totalIncidents;
    /// Incidents of this camera that closed as RECOVERED
    std::uint32_t& totalRecovered;
    /// Incidents of this camera that closed as CANCELLED
    std::uint32_t& totalCancelled;
    /// Events of this camera that were lost before this one (no free message or queue slot on the device)
    std::uint32_t& droppedEvents;
    /// Where the firmware found the cause of the fault (see FaultLocation)
    FaultLocation& faultLocation;
    /// The checks that found a problem: FaultDetail bits
    std::uint32_t& faultDetail;
};

}  // namespace dai
