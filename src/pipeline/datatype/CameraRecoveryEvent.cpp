#include "depthai/pipeline/datatype/CameraRecoveryEvent.hpp"

namespace dai {

std::shared_ptr<RawBuffer> CameraRecoveryEvent::serialize() const {
    return raw;
}

CameraRecoveryEvent::CameraRecoveryEvent() : CameraRecoveryEvent(std::make_shared<RawCameraRecoveryEvent>()) {}

CameraRecoveryEvent::CameraRecoveryEvent(std::shared_ptr<RawCameraRecoveryEvent> ptr)
    : Buffer(std::move(ptr)),
      event(*dynamic_cast<RawCameraRecoveryEvent*>(raw.get())),
      socket(event.socket),
      type(event.type),
      incident(event.incident),
      lastFrameAgeMs(event.lastFrameAgeMs),
      attempts(event.attempts),
      failures(event.failures),
      level(event.level),
      error(event.error),
      outcome(event.outcome),
      recoveryEnabled(event.recoveryEnabled),
      startedAgeMs(event.startedAgeMs),
      firstFrameDelayMs(event.firstFrameDelayMs),
      durationMs(event.durationMs),
      operationMs(event.operationMs),
      deferred(event.deferred),
      corrections(event.corrections),
      totalIncidents(event.totalIncidents),
      totalRecovered(event.totalRecovered),
      totalCancelled(event.totalCancelled),
      droppedEvents(event.droppedEvents),
      faultLocation(event.faultLocation),
      faultDetail(event.faultDetail) {}

}  // namespace dai
