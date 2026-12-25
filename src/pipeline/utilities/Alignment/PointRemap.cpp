#include "pipeline/utilities/Alignment/PointRemap.hpp"

#include <limits>
#include <stdexcept>

#include "depthai/utility/matrixOps.hpp"
#include "pipeline/utilities/Alignment/AlignmentUtilities.hpp"

namespace dai {
namespace impl {
namespace {

using Matrix = std::array<std::array<float, 3>, 3>;

imgproc::PointRemapParams::Matrix flat(const Matrix& m) {
    return {m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1], m[2][2]};
}

float at(const std::vector<float>& coefficients, std::size_t i) {
    return i < coefficients.size() ? coefficients[i] : 0.0f;
}

imgproc::PointRemapParams::Coefficients padded(const std::vector<float>& coefficients) {
    imgproc::PointRemapParams::Coefficients out{};
    for(std::size_t i = 0; i < out.size(); ++i) out[i] = at(coefficients, i);
    return out;
}

bool model(CameraModel cameraModel, const std::vector<float>& coefficients, imgproc::PointModel& out) {
    const bool distorted = !coefficients.empty() && hasNonZeroDistortion(coefficients);
    switch(cameraModel) {
        case CameraModel::Perspective:
            out = distorted ? imgproc::PointModel::Perspective : imgproc::PointModel::Pinhole;
            return true;
        case CameraModel::Fisheye:
            out = distorted ? imgproc::PointModel::Fisheye : imgproc::PointModel::Pinhole;
            return true;
        case CameraModel::RadialDivision:
            out = imgproc::PointModel::Pinhole;
            return !distorted;
        case CameraModel::Equirectangular:
            out = imgproc::PointModel::Equirectangular;
            return true;
        case CameraModel::Cylindrical:
            out = imgproc::PointModel::Cylindrical;
            return true;
    }
    return false;
}

}  // namespace

PointRemap::PointRemap(const ImgTransformation& from, const ImgTransformation& to) : from(from), to(to) {
    params.fromInverse = flat(from.getMatrixInv());
    params.to = flat(to.getMatrix());
    params.fromSize = {static_cast<float>(from.getSize().first), static_cast<float>(from.getSize().second)};
    params.toSize = {static_cast<float>(to.getSize().first), static_cast<float>(to.getSize().second)};
    models.same = from.isEqualTransformation(to);
    if(models.same) {
        kernel = true;
        return;
    }
    const auto fromCoefficients = from.getDistortionCoefficients(), toCoefficients = to.getDistortionCoefficients();
    if(!model(from.getDistortionModel(), fromCoefficients, models.from) || !model(to.getDistortionModel(), toCoefficients, models.to)) return;
    Matrix rotation = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    const auto fromExtrinsics = from.getExtrinsics(), toExtrinsics = to.getExtrinsics();
    if(fromExtrinsics.toCameraSocket != CameraBoardSocket::AUTO && toExtrinsics.toCameraSocket != CameraBoardSocket::AUTO) {
        try {
            rotation = matrix::getRotationMatrixFromProjection4x4(fromExtrinsics.getExtrinsicsTransformationTo(toExtrinsics));
        } catch(const std::exception&) {
            return;
        }
    }
    params.rotation = flat(rotation);
    params.fromIntrinsicsInverse = flat(from.getSourceIntrinsicMatrixInv());
    params.fromCoefficients = padded(fromCoefficients);
    const float fromTauX = at(fromCoefficients, 12), fromTauY = at(fromCoefficients, 13);
    if(models.from == imgproc::PointModel::Perspective) {
        params.fromInverseTilt = flat(makeInvTiltMatrix(fromTauX, fromTauY));
        models.fromTilted = !(fromTauX == 0.0f && fromTauY == 0.0f);
        if(models.fromTilted) params.fromTilt = flat(makeTiltMatrix(fromTauX, fromTauY));
    }
    params.toIntrinsics = flat(to.getSourceIntrinsicMatrix());
    params.toCoefficients = padded(toCoefficients);
    const float toTauX = at(toCoefficients, 12), toTauY = at(toCoefficients, 13);
    models.toTilted = models.to == imgproc::PointModel::Perspective && !(toTauX == 0.0f && toTauY == 0.0f);
    if(models.toTilted) params.toTilt = flat(makeTiltMatrix(toTauX, toTauY));
    kernel = true;
}

void PointRemap::map(const float* xy, float* out, std::size_t count, bool normalized) const {
    if(count == 0) return;
    if(!kernel) {
        for(std::size_t i = 0; i < count; ++i) {
            const auto p = from.remapPointTo(to, Point2f(xy[2 * i], xy[2 * i + 1], normalized));
            out[2 * i] = p.x;
            out[2 * i + 1] = p.y;
        }
        return;
    }
    const auto bytes = count * 2 * sizeof(float);
    const auto src = imgproc::ConstImageView::wrap(xy, bytes, static_cast<int>(count), 1, static_cast<std::int64_t>(bytes), imgproc::Elem::F32, 2);
    const auto dst = imgproc::ImageView::wrap(out, bytes, static_cast<int>(count), 1, static_cast<std::int64_t>(bytes), imgproc::Elem::F32, 2);
    if(imgproc::remapPoints(src, dst, params, models, normalized) != std::numeric_limits<std::uint64_t>::max())
        throw std::runtime_error("Cannot dehomogenize point with z close to zero.");
}

}  // namespace impl
}  // namespace dai
