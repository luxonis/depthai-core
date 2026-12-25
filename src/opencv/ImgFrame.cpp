#include "depthai/pipeline/datatype/ImgFrame.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <opencv2/core/base.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <stdexcept>
#include <string>
#include <utility>

#include "imgproc/Color.hpp"
#include "imgproc/Convert.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/Runtime.hpp"
#include "utility/CvMatViews.hpp"
#include "utility/ImgFrameView.hpp"

namespace dai {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wswitch-enum"
ImgFrame& ImgFrame::setFrame(const cv::Mat frame) {
    std::vector<uint8_t> dataVec;
    dataVec.reserve(frame.total() * frame.elemSize());
    if(!frame.isContinuous()) {
        for(int i = 0; i < frame.rows; i++) {
            dataVec.insert(dataVec.end(), frame.ptr(i), frame.ptr(i) + frame.cols * frame.elemSize());
        }
    } else {
        dataVec.insert(dataVec.begin(), frame.data, frame.data + frame.total() * frame.elemSize());
    }
    setData(std::move(dataVec));
    return *this;
}

namespace {
using imgproc::ConstImageView;
using imgproc::Elem;
using imgproc::ImageView;

class FrameMemoryHolder : public cv::MatAllocator {  // keeps the frame Memory until the last cv::Mat header of the view is gone
   public:
    explicit FrameMemoryHolder(std::shared_ptr<Memory> memory) : memory(std::move(memory)) {}
    cv::UMatData* allocate(int dims, const int* sizes, int type, void* data, size_t* step, cv::AccessFlag flags, cv::UMatUsageFlags usageFlags) const override {
        return cv::Mat::getStdAllocator()->allocate(dims, sizes, type, data, step, flags, usageFlags);
    }
    bool allocate(cv::UMatData* u, cv::AccessFlag accessFlags, cv::UMatUsageFlags usageFlags) const override {
        return cv::Mat::getStdAllocator()->allocate(u, accessFlags, usageFlags);
    }
    void deallocate(cv::UMatData* u) const override {
        delete u;
        delete this;
    }

   private:
    std::shared_ptr<Memory> memory;
};

void holdMemory(cv::Mat& mat, const std::shared_ptr<Memory>& data) {
    auto holder = std::make_unique<FrameMemoryHolder>(data);
    mat.u = new cv::UMatData(holder.get());
    holder.release();
    mat.u->data = mat.u->origdata = mat.data;
    mat.u->size = mat.dataend - mat.datastart;
    mat.addref();
}

void requireData(const ImgFrame& frame, int64_t requiredSize) {
    const auto actualSize = static_cast<int64_t>(frame.data->getSize());
    if(actualSize < requiredSize) {
        throw std::runtime_error("ImgFrame doesn't have enough data to encode specified frame, required " + std::to_string(requiredSize) + ", actual "
                                 + std::to_string(actualSize) + ". Maybe metadataOnly transfer was made?");
    }
    if(frame.getWidth() <= 0 || frame.getHeight() <= 0) {
        throw std::runtime_error("ImgFrame metadata not valid (width or height = 0)");
    }
}

using utility::constView;
using utility::elemOfDepth;
using utility::mutableView;

ConstImageView planeAt(const std::uint8_t* data, std::size_t bytes, std::size_t offset, int width, int height, std::int64_t stride, Elem elem, int channels) {
    if(offset > bytes)
        throw std::runtime_error("ImgFrame: plane offset " + std::to_string(offset) + " is outside the " + std::to_string(bytes) + " bytes of data");
    return ConstImageView::wrap(data + offset, bytes - offset, width, height, stride, elem, channels);
}

void tallYuv420pToBgr(const ConstImageView& tall, const ImageView& dst) {
    const int w = dst.width();
    const int h = dst.height();
    const std::int64_t step = tall.stride();
    const auto halfRow = [&](int r) {
        return static_cast<std::size_t>(r / 2) * static_cast<std::size_t>(step) + static_cast<std::size_t>(r % 2) * static_cast<std::size_t>(w / 2);
    };
    const ConstImageView y = tall.roi({0, 0, w, h});
    if(step == w) {
        const auto u = planeAt(tall.data(), tall.spanBytes(), halfRow(2 * h), w / 2, h / 2, w / 2, Elem::U8, 1);
        const auto v = planeAt(tall.data(), tall.spanBytes(), halfRow(2 * h + h / 2), w / 2, h / 2, w / 2, Elem::U8, 1);
        imgproc::yuv420pToBgr(y, u, v, {dst});
        return;
    }
    constexpr int band = 16;
    const int chromaRows = h / 2;
    imgproc::parallelFor((chromaRows + band - 1) / band, static_cast<double>(w) * h * 0.5, [&](int b) {
        for(int j = b * band; j < std::min(chromaRows, (b + 1) * band); ++j) {
            const auto u = planeAt(tall.data(), tall.spanBytes(), halfRow(2 * h + j), w / 2, 1, w / 2, Elem::U8, 1);
            const auto v = planeAt(tall.data(), tall.spanBytes(), halfRow(2 * h + h / 2 + j), w / 2, 1, w / 2, Elem::U8, 1);
            imgproc::yuv420pToBgr(y.roi({0, 2 * j, w, 2}), u, v, {dst.roi({0, 2 * j, w, 2})});
        }
    });
}

class NewFrameData {
   public:
    explicit NewFrameData(std::size_t bytes) : memory(std::make_shared<imgproc::UninitMemory>(bytes)) {}
    ImageView plane(std::size_t offset, int width, int height, std::int64_t stride, Elem elem, int channels) const {
        const auto data = memory->getData();
        return ImageView::wrap(data.data() + offset, data.size() - offset, width, height, stride, elem, channels);
    }
    std::shared_ptr<Memory> take() {
        return std::move(memory);
    }

   private:
    std::shared_ptr<imgproc::UninitMemory> memory;
};

ConstImageView inputAs(const cv::Mat& mat, Elem elem, imgproc::Image& converted) {
    imgproc::Image unaligned;
    const ConstImageView in = imgproc::alignedView(constView(mat), elemOfDepth(mat.depth()) == elem ? converted : unaligned);
    if(in.elem() == elem) return in;
    converted = imgproc::Image(mat.cols, mat.rows, elem, mat.channels());
    imgproc::convertScale(in, converted.view());
    return converted.view();
}

template <typename Kernel>
void writeInto(cv::Mat& output, Kernel&& kernel) {
    const imgproc::AlignedTarget target(mutableView(output));
    kernel(target.view());
    target.commit();
}
}  // namespace

cv::Mat ImgFrame::getFrame(bool deepCopy) {
    cv::Size size = {0, 0};
    int type = 0;
    switch(getType()) {
        case Type::RGB888i:
        case Type::BGR888i:
            size = cv::Size(getWidth(), getHeight());
            type = CV_8UC3;
            break;
        case Type::BGR888p:
        case Type::RGB888p:
            size = cv::Size(getWidth(), getHeight() * 3);
            type = CV_8UC1;
            break;
        case Type::YUV420p:
        case Type::NV12:
        case Type::NV21:
            size = cv::Size(getWidth(), getPlaneHeight() * 3 / 2);
            type = CV_8UC1;
            break;

        case Type::YUV422i:
            size = cv::Size(getWidth(), getHeight());
            type = CV_8UC2;
            break;

        case Type::RAW8:
        case Type::GRAY8:
            size = cv::Size(getWidth(), getHeight());
            type = CV_8UC1;
            break;

        case Type::GRAYF16:
            size = cv::Size(getWidth(), getHeight());
            type = CV_16FC1;
            break;

        case Type::RAW16:
        case Type::RAW14:
        case Type::RAW12:
        case Type::RAW10:
            size = cv::Size(getWidth(), getHeight());
            type = CV_16UC1;
            break;

        case Type::RAW32:
            size = cv::Size(getWidth(), getHeight());
            type = CV_32SC1;
            break;
        case Type::RGB161616:
            size = cv::Size(getWidth(), getHeight());
            type = CV_16UC3;
            break;
        case Type::RGBF16F16F16i:
        case Type::BGRF16F16F16i:
            size = cv::Size(getWidth(), getHeight());
            type = CV_16FC3;
            break;
        case Type::RGBF16F16F16p:
        case Type::BGRF16F16F16p:
            size = cv::Size(getWidth(), getHeight() * 3);
            type = CV_16FC1;
            break;

        case Type::BITSTREAM:
        default:
            size = cv::Size(static_cast<int>(getData().size()), 1);
            type = CV_8UC1;
            break;
    }

    const int64_t rowBytes = static_cast<int64_t>(CV_ELEM_SIZE(type)) * size.width;
    const bool ignoreShortStride = deepCopy || getType() == Type::BITSTREAM;  // BITSTREAM frames keep the stride of the encoder input
    const int64_t step = fb.stride == 0 || (ignoreShortStride && fb.stride < rowBytes) ? rowBytes : fb.stride;
    requireData(*this, step * (size.height - 1) + rowBytes);  // the last row needs no padding

    cv::Mat mat(size, type, data->getData().data(), step);
    if(deepCopy) return mat.clone();
    holdMemory(mat, data);
    return mat;
}

cv::Mat ImgFrame::getCvFrame(cv::MatAllocator* allocator) {
    cv::Mat output;
    if(allocator != nullptr) {
        output.allocator = allocator;
    }

    const int width = static_cast<int>(getWidth());
    const int height = static_cast<int>(getHeight());
    if(getType() == Type::NV12 || getType() == Type::NV21) {
        if(width <= 0 || height <= 0 || width % 2 != 0 || height % 2 != 0) {
            requireData(*this, static_cast<int64_t>(getPlaneStride()) + static_cast<int64_t>(getStride()) * (height / 2 - 1) + width);
            CV_Assert(width % 2 == 0 && height % 2 == 0);
        }
        imgproc::planeView(static_cast<const ImgFrame&>(*this), 1);
        output.create(height, width, CV_8UC3);
        utility::convertFramePixels(*this, utility::FramePixels::Bgr, mutableView(output));
        return output;
    }

    const cv::Mat frame = getFrame();
    imgproc::Image unaligned;
    const ConstImageView src = frame.empty() ? ConstImageView() : imgproc::alignedView(constView(frame), unaligned);

    switch(getType()) {
        case Type::RGB888i:
        case Type::RGB888p:
        case Type::BGR888p:
            output.create(height, width, CV_8UC3);
            utility::convertFramePixels(*this, utility::FramePixels::Bgr, mutableView(output));
            break;

        case Type::BGR888i:
            frame.copyTo(output);
            break;

        case Type::RGBF16F16F16i:
            output.create(frame.size(), CV_16FC3);
            writeInto(output, [&](const ImageView& dst) { imgproc::convertScale(src, dst, 1.0, 0.0, imgproc::ChannelSwap::Reverse); });
            break;

        case Type::RGBF16F16F16p:
        case Type::BGRF16F16F16p: {
            const auto p = imgproc::planes(static_cast<const ImgFrame&>(*this));
            const bool rgb = getType() == Type::RGBF16F16F16p;
            output.create(height, width, CV_16FC3);
            writeInto(output, [&](const ImageView& dst) { imgproc::merge({p.view[rgb ? 2 : 0], p.view[1], p.view[rgb ? 0 : 2]}, dst); });
        } break;

        case Type::YUV420p:
            CV_Assert(frame.cols % 2 == 0 && frame.rows % 3 == 0);
            output.create(frame.rows * 2 / 3, frame.cols, CV_8UC3);
            tallYuv420pToBgr(src, mutableView(output));
            break;

        case Type::YUV422i:
            CV_Assert(frame.cols % 2 == 0);
            output.create(frame.size(), CV_8UC3);
            utility::convertFramePixels(*this, utility::FramePixels::Bgr, mutableView(output));
            break;

        case Type::RAW8:
        case Type::RAW16:
        case Type::RAW14:
        case Type::RAW12:
        case Type::RAW10:
        case Type::GRAY8:
        case Type::GRAYF16:
            frame.copyTo(output);
            break;

        default:
            frame.copyTo(output);
            break;
    }

    return output;
}

ImgFrame& ImgFrame::setCvFrame(const cv::Mat mat, Type type) {
    setType(type);
    setSize(mat.cols, mat.rows);
    unsigned int size = mat.cols * mat.rows;
    imgproc::Image converted;

    auto writeInterleaved = [&](Elem elem, imgproc::ChannelSwap swap) {
        CV_Assert(!mat.empty() || swap == imgproc::ChannelSwap::None);
        if(mat.empty()) {
            setData(std::vector<uint8_t>{});
            return;
        }
        const auto rowBytes = static_cast<std::int64_t>(mat.cols) * mat.channels() * static_cast<std::int64_t>(imgproc::elemSize(elem));
        NewFrameData out(static_cast<size_t>(rowBytes) * mat.rows);
        imgproc::convertScale(
            imgproc::alignedView(constView(mat), converted), out.plane(0, mat.cols, mat.rows, rowBytes, elem, mat.channels()), 1.0, 0.0, swap);
        data = out.take();
    };

    auto writePlanar = [&](Elem elem, bool rgb) {
        const std::size_t planeBytes = static_cast<std::size_t>(fb.p2Offset);
        NewFrameData out(planeBytes * 3);
        if(mat.empty()) {
            data = out.take();
            return;
        }
        const ConstImageView input = inputAs(mat, elem, converted);
        std::array<ImageView, 3> planes{out.plane(0, mat.cols, mat.rows, fb.stride, elem, 1),
                                        out.plane(planeBytes, mat.cols, mat.rows, fb.stride, elem, 1),
                                        out.plane(planeBytes * 2, mat.cols, mat.rows, fb.stride, elem, 1)};
        if(rgb) std::swap(planes[0], planes[2]);
        if(input.channels() == 3) {
            imgproc::split(input, {planes[0], planes[1], planes[2]});
        } else if(input.channels() > 4) {
            for(std::size_t p = 0; p < 3; ++p)
                for(int r = 0; r < input.height(); ++r)
                    for(int x = 0; x < input.width(); ++x)
                        planes[p].row<std::uint8_t>(r)[x] = input.row<std::uint8_t>(r)[x * input.channels() + static_cast<int>(p)];
        } else {
            static constexpr std::array<int, 3> identity{0, 1, 2};
            const int count = std::min(input.channels(), 3);
            for(int p = count; p < 3; ++p) {
                const auto& plane = planes[static_cast<std::size_t>(p)];
                for(int r = 0; r < plane.height(); ++r) std::fill_n(plane.row<std::uint8_t>(r), plane.rowBytes(), std::uint8_t{0});
            }
            imgproc::moveChannels(&input, 1, planes.data(), count, identity.data());
        }
        data = out.take();
    };

    switch(type) {
        case Type::RGB888i: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 3;
            writeInterleaved(Elem::U8, imgproc::ChannelSwap::Reverse);
        } break;

        case Type::BGR888i: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 3;
            writeInterleaved(Elem::U8, imgproc::ChannelSwap::None);
        } break;

        case Type::RGB161616: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 6;
            writeInterleaved(Elem::U16, imgproc::ChannelSwap::Reverse);
        } break;

        case Type::RGBF16F16F16i: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 6;
            writeInterleaved(Elem::F16, imgproc::ChannelSwap::Reverse);
        } break;

        case Type::BGRF16F16F16i: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 3 * 2;
            writeInterleaved(Elem::F16, imgproc::ChannelSwap::None);
        } break;

        case Type::RGB888p: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols;
            fb.p1Offset = 0;
            fb.p2Offset = size;
            fb.p3Offset = size * 2;
            writePlanar(Elem::U8, true);  // R channel is first == 0 offset
        } break;

        case Type::RGBF16F16F16p: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 2;
            fb.p1Offset = 0;
            fb.p2Offset = size * 2;
            fb.p3Offset = size * 4;
            writePlanar(Elem::F16, true);  // R channel is first == 0 offset
        } break;

        case Type::BGR888p: {
            fb.stride = mat.cols;
            fb.p1Offset = 0;
            fb.p2Offset = size;
            fb.p3Offset = size * 2;
            writePlanar(Elem::U8, false);  // B channel is first
        } break;

        case Type::BGRF16F16F16p: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 2;
            fb.p1Offset = 0;
            fb.p2Offset = size * 2;
            fb.p3Offset = size * 4;
            writePlanar(Elem::F16, false);  // B channel is first
        } break;

        case Type::YUV420p: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols;
            fb.p1Offset = 0;
            fb.p2Offset = size;
            fb.p3Offset = fb.p2Offset + size / 4;
            CV_Assert(!mat.empty() && mat.depth() == CV_8U && mat.cols % 2 == 0 && mat.rows % 2 == 0);
            NewFrameData out(static_cast<size_t>(size) * 3 / 2);
            const int cw = mat.cols / 2;
            const int ch = mat.rows / 2;
            imgproc::bgrToYuv420p({constView(mat)},
                                  out.plane(0, mat.cols, mat.rows, mat.cols, Elem::U8, 1),
                                  out.plane(fb.p2Offset, cw, ch, cw, Elem::U8, 1),
                                  out.plane(fb.p3Offset, cw, ch, cw, Elem::U8, 1));
            data = out.take();
        } break;

        case Type::NV12:
        case Type::NV21: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols;
            fb.p1Offset = 0;
            fb.p2Offset = size;
            fb.p3Offset = size;
            CV_Assert(!mat.empty() && mat.depth() == CV_8U && mat.cols % 2 == 0 && mat.rows % 2 == 0);
            NewFrameData out(static_cast<size_t>(size) * 3 / 2);
            imgproc::bgrToYuv420sp({constView(mat)},
                                   out.plane(0, mat.cols, mat.rows, mat.cols, Elem::U8, 1),
                                   out.plane(size, mat.cols / 2, mat.rows / 2, mat.cols, Elem::U8, 2),
                                   type == Type::NV12 ? imgproc::ChromaOrder::UV : imgproc::ChromaOrder::VU);
            data = out.take();
        } break;

        case Type::YUV422i: {
            CV_Assert(mat.cols % 2 == 0);
            fb.stride = mat.cols * 2;
            fb.p1Offset = fb.p2Offset = fb.p3Offset = 0;
            if(mat.channels() == 2) {
                CV_Assert(mat.depth() == CV_8U);
                setFrame(mat);
                break;
            }
            CV_Assert(mat.channels() == 3);
            NewFrameData out(static_cast<size_t>(fb.stride) * mat.rows);
            if(!mat.empty()) imgproc::bgrToYuyv(inputAs(mat, Elem::U8, converted), out.plane(0, mat.cols, mat.rows, fb.stride, Elem::U8, 2));
            data = out.take();
        } break;

        case Type::RAW8:
        case Type::GRAY8: {
            fb.stride = mat.cols;
            if(mat.channels() == 3 && !(mat.empty() && mat.depth() != CV_8U)) {
                CV_Assert(!mat.empty());
                NewFrameData out(static_cast<size_t>(size));
                imgproc::bgrToGray(inputAs(mat, Elem::U8, converted), out.plane(0, mat.cols, mat.rows, mat.cols, Elem::U8, 1));
                data = out.take();
            } else {
                writeInterleaved(Elem::U8, imgproc::ChannelSwap::None);
            }
        } break;
        case Type::RAW14:
        case Type::RAW12:
        case Type::RAW10:
        case Type::RAW16: {
            fb.stride = mat.cols * 2;
            if(mat.channels() == 3 && !(mat.empty() && mat.depth() != CV_16U)) {
                CV_Assert(!mat.empty());
                NewFrameData out(static_cast<size_t>(size) * 2);
                imgproc::bgrToGray(inputAs(mat, Elem::U16, converted), out.plane(0, mat.cols, mat.rows, mat.cols * 2, Elem::U16, 1));
                data = out.take();
            } else {
                writeInterleaved(Elem::U16, imgproc::ChannelSwap::None);
            }
        } break;

        case Type::RAW32: {
            CV_Assert(mat.channels() == 1);
            fb.stride = mat.cols * 4;
            writeInterleaved(Elem::S32, imgproc::ChannelSwap::None);
        } break;

        case Type::GRAYF16: {
            CV_Assert(mat.channels() == 1);
            fb.stride = mat.cols * 2;
            writeInterleaved(Elem::F16, imgproc::ChannelSwap::None);
        } break;

        default:
            setFrame(mat);
            break;
    }
    return *this;
}
#pragma GCC diagnostic pop

}  // namespace dai
