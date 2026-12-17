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
    static constexpr std::uint64_t ABSENT_AFTER_SECONDS = 2;  // The packets go on without an absent report (isAbsent()) until its first sample

    void clear() {
        *this = ImuPacketAssembler();
    }

    void enable(Report report, std::uint32_t rateHz) {  // The requested rate; call before the first sample
        Slot& slot = slots[index(report)];
        slot.enabled = true;
        slot.rateHz = rateHz;
    }

    bool isEnabled(Report report) const {
        return slots[index(report)].enabled;
    }

    bool isAbsent(Report report) const {  // Enabled, but without a sample while another report delivered ABSENT_AFTER_SECONDS of them
        return slots[index(report)].absent;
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
        bool absent = false;   // See isAbsent()
        bool unsent = false;   // The packet has a sample of it that no complete packet had
        std::uint32_t rateHz = 0;
        std::uint64_t samples = 0;        // Since each enabled report has started or is absent
        std::uint64_t samplesBefore = 0;  // Before that
    };
    static constexpr std::size_t NUM_REPORTS = 4;
    static constexpr std::uint64_t MEASURED_AFTER_SAMPLES = 32;
    static constexpr std::uint64_t ABSENT_AFTER_SAMPLES_MIN = 8;  // When the rate of the delivering report is unknown

    std::array<Slot, NUM_REPORTS> slots{};
    std::uint64_t maxSamples = 0;
    IMUPacket packetValue;

    static std::size_t index(Report report) {
        return static_cast<std::size_t>(report);
    }

    static bool active(const Slot& slot) {  // Takes part in the packets
        return slot.enabled && !slot.absent;
    }

    std::uint32_t maxRateHz() const {
        std::uint32_t result = 0;
        for(const auto& s : slots) {
            if(active(s) && s.rateHz > result) result = s.rateHz;
        }
        return result;
    }

    bool allSampled() const {
        return std::all_of(slots.begin(), slots.end(), [](const Slot& s) { return !active(s) || s.sampled; });
    }

    bool completesPacket(const Slot& slot) const {
        if(!active(slot)) return false;
        if(maxSamples < MEASURED_AFTER_SAMPLES) {  // Above half the highest rate: a sensor rounds a rate up by less than 2x, so the two can be equal
            const std::uint32_t maxRate = maxRateHz();
            return slot.rateHz == maxRate || 2 * static_cast<std::uint64_t>(slot.rateHz) > maxRate;
        }
        return 10 * slot.samples >= 9 * maxSamples;  // Then the reports that the sensor delivers at about the highest rate
    }

    void markAbsent(const Slot& delivering) {  // The reports without a sample, once `delivering` has delivered ABSENT_AFTER_SECONDS of samples
        const std::uint64_t after = std::max<std::uint64_t>(ABSENT_AFTER_SECONDS * delivering.rateHz, ABSENT_AFTER_SAMPLES_MIN);
        if(delivering.samplesBefore < after) return;
        for(auto& s : slots) {
            if(s.enabled && !s.sampled) s.absent = true;
        }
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
        slot.absent = false;
        slot.unsent = true;
        if(!allSampled()) {
            slot.samplesBefore++;
            markAbsent(slot);
            if(!allSampled()) return;
        }
        slot.samples++;
        if(slot.samples > maxSamples) maxSamples = slot.samples;
        if(fastestUnsent()) complete(send);
    }
};

}  // namespace utility
}  // namespace dai
