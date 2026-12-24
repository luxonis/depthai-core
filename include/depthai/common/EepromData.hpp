#pragma once
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/CameraInfo.hpp"
#include "depthai/common/DistortionRefinement.hpp"
#include "depthai/common/Extrinsics.hpp"
#include "depthai/common/ImuParameters.hpp"
#include "depthai/common/Point3f.hpp"
#include "depthai/common/StereoRectification.hpp"
#include "depthai/utility/Serialization.hpp"

namespace dai {
/**
 * EepromData structure
 *
 * Contains the Calibration and Board data stored on device
 */
struct EepromData {
    uint32_t version = 7;
    std::string productName, boardCustom, boardName, boardRev, boardConf, hardwareConf, deviceName;
    /**
     * @deprecated Legacy field retained for compatibility with serialized calibration data.
     * Not used or stored in EEPROM. Use an empty string.
     */
    std::string batchName;
    uint64_t batchTime{0};
    uint32_t boardOptions{0};
    std::unordered_map<CameraBoardSocket, CameraInfo> cameraData;
    StereoRectification stereoRectificationData;
    Extrinsics imuExtrinsics;
    Extrinsics housingExtrinsics;
    /**
     * Legacy field retained for compatibility with serialized calibration data.
     *
     * On RVC2, Device::flashCalibration() does not persist this field and
     * Device::readCalibration() returns it as an empty vector (an empty list in Python).
     * This field is not supported for custom user data storage on RVC2.
     */
    std::vector<uint8_t> miscellaneousData;
    bool stereoUseSpecTranslation{true};
    bool stereoEnableDistortionCorrection{false};
    CameraBoardSocket verticalCameraSocket = dai::CameraBoardSocket::AUTO;
    ImuCalibrationParams imuCalibrationParams;
    /// Optional distortion refinement per camera, on top of the OpenCV model in cameraData
    std::unordered_map<CameraBoardSocket, DistortionRefinement> distortionRefinements;
};

DEPTHAI_SERIALIZE_OPTIONAL_EXT_DECL(EepromData,
                                    version,
                                    boardCustom,
                                    boardName,
                                    boardRev,
                                    boardConf,
                                    hardwareConf,
                                    productName,
                                    deviceName,
                                    batchName,
                                    batchTime,
                                    boardOptions,
                                    cameraData,
                                    stereoRectificationData,
                                    imuExtrinsics,
                                    housingExtrinsics,
                                    miscellaneousData,
                                    stereoUseSpecTranslation,
                                    stereoEnableDistortionCorrection,
                                    verticalCameraSocket,
                                    imuCalibrationParams,
                                    distortionRefinements);

}  // namespace dai

namespace nop {

template <>
struct Encoding<dai::EepromData> : EncodingIO<dai::EepromData> {
   private:
    using Type = dai::EepromData;
    using Members = MemberListTraits<Type>::MemberList;
    static constexpr SizeType LegacyMemberCount = 20;
    using LegacyIndices = std::make_index_sequence<LegacyMemberCount>;
    using RefinementMap = decltype(Type::distortionRefinements);

    static_assert(Members::Count == LegacyMemberCount + 1);
    static_assert(std::is_same_v<Members::At<LegacyMemberCount>, MemberPointer<decltype(&Type::distortionRefinements), &Type::distortionRefinements>>);

    static SizeType memberCount(const Type& value) {
        return value.distortionRefinements.empty() ? LegacyMemberCount : Members::Count;
    }

    template <std::size_t... Indices>
    static std::size_t legacySize(const Type& value, std::index_sequence<Indices...>) {
        return (Members::At<Indices>::Size(value) + ...);
    }

    template <typename Visit, std::size_t... Indices>
    static Status<void> visitLegacyMembers(Visit visit, std::index_sequence<Indices...>) {
        Status<void> status;
        static_cast<void>(((status = visit(Members::At<Indices>{})) && ...));
        return status;
    }

   public:
    static constexpr EncodingByte Prefix(const Type&) {
        return EncodingByte::Structure;
    }

    static constexpr bool Match(EncodingByte prefix) {
        return prefix == EncodingByte::Structure;
    }

    static std::size_t Size(const Type& value) {
        const auto count = memberCount(value);
        const auto refinementSize = count == LegacyMemberCount ? 0 : Encoding<RefinementMap>::Size(value.distortionRefinements);
        return BaseEncodingSize(Prefix(value)) + Encoding<SizeType>::Size(count) + legacySize(value, LegacyIndices{}) + refinementSize;
    }

    template <typename Writer>
    static Status<void> WritePayload(EncodingByte, const Type& value, Writer* writer) {
        const auto count = memberCount(value);
        auto status = Encoding<SizeType>::Write(count, writer);
        if(!status) return status;
        status = visitLegacyMembers([&](auto member) { return member.Write(value, writer, Members{}); }, LegacyIndices{});
        if(!status || count == LegacyMemberCount) return status;
        return Encoding<RefinementMap>::Write(value.distortionRefinements, writer);
    }

    template <typename Reader>
    static Status<void> ReadPayload(EncodingByte, Type* value, Reader* reader) {
        SizeType count{};
        auto status = Encoding<SizeType>::Read(&count, reader);
        if(!status) return status;
        if(count != LegacyMemberCount && count != Members::Count) return ErrorStatus::InvalidMemberCount;
        status = visitLegacyMembers([&](auto member) { return member.Read(value, reader, Members{}); }, LegacyIndices{});
        if(!status) return status;
        if(count == Members::Count) return Encoding<RefinementMap>::Read(&value->distortionRefinements, reader);
        value->distortionRefinements.clear();
        return {};
    }
};

}  // namespace nop
