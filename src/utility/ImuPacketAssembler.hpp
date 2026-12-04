#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

#include "depthai/pipeline/datatype/IMUData.hpp"

namespace dai {
namespace utility {

class ImuPacketAssembler {  // The RVC2 and RVC4 firmware put IMU samples into packets with it, as node::IMU::out describes
   public:
    enum class Report : std::uint8_t { ACCELEROMETER, GYROSCOPE, MAGNETOMETER, ROTATION_VECTOR };

    void clear() {
        *this = ImuPacketAssembler();
    }

    void enable(Report report, std::uint32_t rateHz) {  // The requested rate; call before the first sample
        Slot& slot = slots[index(report)];
        slot.enabled = true;
        slot.rateHz = rateHz;
        maxRateHz = 0;
        for(const auto& s : slots) {
            if(s.enabled && s.rateHz > maxRateHz) maxRateHz = s.rateHz;
        }
    }

    bool isEnabled(Report report) const {
        return slots[index(report)].enabled;
    }

    std::uint32_t rateHz(Report report) const {
        const Slot& slot = slots[index(report)];
        return slot.enabled ? slot.rateHz : 0;
    }

    template <typename Send>
    void add(const IMUReportAccelerometer& sample, Send send) {  // Calls send(const IMUPacket&) for each packet that it completes: 0, 1 or 2
        addSample(Report::ACCELEROMETER, packetValue.acceleroMeter, sample, send);
    }
    template <typename Send>
    void add(const IMUReportGyroscope& sample, Send send) {
        addSample(Report::GYROSCOPE, packetValue.gyroscope, sample, send);
    }
    template <typename Send>
    void add(const IMUReportMagneticField& sample, Send send) {
        addSample(Report::MAGNETOMETER, packetValue.magneticField, sample, send);
    }
    template <typename Send>
    void add(const IMUReportRotationVectorWAcc& sample, Send send) {
        addSample(Report::ROTATION_VECTOR, packetValue.rotationVector, sample, send);
    }

    const IMUPacket& packet() const {
        return packetValue;
    }

   private:
    struct Slot {
        bool enabled = false;
        bool sampled = false;  // Has had a sample since enable()
        bool unsent = false;   // The packet has a sample of it that no complete packet had
        std::uint32_t rateHz = 0;
        std::uint64_t samples = 0;  // Since each enabled report has started
    };
    static constexpr std::size_t NUM_REPORTS = 4;
    static constexpr std::uint64_t MEASURED_AFTER_SAMPLES = 32;

    std::array<Slot, NUM_REPORTS> slots{};
    std::uint32_t maxRateHz = 0;
    std::uint64_t maxSamples = 0;
    IMUPacket packetValue;

    static std::size_t index(Report report) {
        return static_cast<std::size_t>(report);
    }

    bool allSampled() const {
        return std::all_of(slots.begin(), slots.end(), [](const Slot& s) { return !s.enabled || s.sampled; });
    }

    bool completesPacket(const Slot& slot) const {
        if(!slot.enabled) return false;
        if(maxSamples < MEASURED_AFTER_SAMPLES) {  // Above half the highest rate: a sensor rounds a rate up by less than 2x, so the two can be equal
            return slot.rateHz == maxRateHz || 2 * static_cast<std::uint64_t>(slot.rateHz) > maxRateHz;
        }
        return 10 * slot.samples >= 9 * maxSamples;  // Then the reports that the sensor delivers at about the highest rate
    }

    bool fastestUnsent() const {
        return std::all_of(slots.begin(), slots.end(), [this](const Slot& s) { return !completesPacket(s) || s.unsent; });
    }

    template <typename Send>
    void complete(Send& send) {
        send(static_cast<const IMUPacket&>(packetValue));
        for(auto& s : slots) s.unsent = false;
    }

    template <typename T, typename Send>
    void addSample(Report report, T& field, const T& sample, Send& send) {
        Slot& slot = slots[index(report)];
        if(!slot.enabled) {
            field = sample;
            return;
        }
        if(slot.unsent && allSampled()) complete(send);  // Before each report has started, a newer sample replaces the older one
        field = sample;
        slot.sampled = true;
        slot.unsent = true;
        if(!allSampled()) return;
        slot.samples++;
        if(slot.samples > maxSamples) maxSamples = slot.samples;
        if(fastestUnsent()) complete(send);
    }
};

}  // namespace utility
}  // namespace dai
