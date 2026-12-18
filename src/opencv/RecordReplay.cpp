#include <cstdint>
#include <fstream>
#include <limits>
#include <opencv2/videoio.hpp>
#include <stdexcept>

#include "../utility/RecordReplayImpl.hpp"

namespace dai {
namespace utility {

VideoRecorder::~VideoRecorder() {
    try {
        close();
    } catch(const std::exception&) {
    }
}

void VideoRecorder::init(const std::string& filePath, unsigned int width, unsigned int height, double fps, VideoCodec codec) {
    if(initialized) {
        throw std::runtime_error("VideoRecorder already initialized");
    }
    if(filePath.empty()) {
        throw std::runtime_error("VideoRecorder file path is empty");
    }
    if(width <= 0 || height <= 0) {
        throw std::runtime_error("VideoRecorder width or height is invalid");
    }
    if(!(fps > 0.0)) {
        throw std::runtime_error("VideoRecorder fps is invalid");
    }
    std::filesystem::path pathObj(filePath);
    this->codec = codec;
    this->fps = fps;
    this->width = width;
    this->height = height;
    switch(codec) {
        case VideoCodec::H264:
        case VideoCodec::MJPEG:
            encodedWriter = std::make_unique<EncodedVideoRecorder>();
            encodedWriter->init(filePath, width, height, fps, codec == VideoCodec::MJPEG);
            break;
        case VideoCodec::RAW:
            if(pathObj.extension() != ".avi" && pathObj.extension() != ".mkv") {
                throw std::runtime_error("Raw video can only be recorded in .avi or .mkv format");
            }
            cvWriter = std::make_unique<cv::VideoWriter>();
            cvWriter->open(filePath, cv::VideoWriter::fourcc('F', 'F', 'V', '1'), fps, cv::Size(width, height));
            assert(cvWriter->isOpened());
            break;
    }
    initialized = true;
}

void VideoRecorder::setH264ParameterSets(span<const std::uint8_t> sps, span<const std::uint8_t> pps) {
    if(!encodedWriter) throw std::runtime_error("VideoRecorder has no H264 writer");
    encodedWriter->setH264ParameterSets(sps, pps);
}

bool VideoRecorder::write(span<uint8_t>& data, const uint32_t stride) {
    if(!initialized) {
        throw std::runtime_error("VideoRecorder not initialized");
    }
    switch(this->codec) {
        case VideoCodec::H264:
        case VideoCodec::MJPEG:
            return encodedWriter->write(data);
        case VideoCodec::RAW: {
            if(!cvWriter->isOpened()) {
                throw std::runtime_error("VideoRecorder OpenCV writer is not initialized");
            }
            const auto area = static_cast<uint64_t>(height) * static_cast<uint64_t>(width);
            if(area > std::numeric_limits<uint64_t>::max() / 3 || static_cast<uint64_t>(data.size()) < area * 3) {
                throw std::runtime_error("VideoRecorder frame is smaller than width * height * 3");
            }
            if(stride > 0) {
                cv::Mat img(height, width, CV_8UC3, (void*)data.data(), stride);
                cvWriter->write(img);
            } else {
                cv::Mat img(height, width, CV_8UC3, (void*)data.data());
                cvWriter->write(img);
            }
            break;
        }
    }
    return true;
}

void VideoRecorder::close() {
    if(encodedWriter) {
        encodedWriter->close();
        encodedWriter.reset();
    }
    if(cvWriter && cvWriter->isOpened()) {
        cvWriter->release();
    }
    initialized = false;
}

std::tuple<size_t, size_t, double> getVideoSize(const std::string& filePath) {
    cv::VideoCapture cvReader;
    cvReader.open(filePath, cv::CAP_FFMPEG);
    if(!cvReader.isOpened()) {
        throw std::runtime_error("Failed to open video file");
    }
    auto width = cvReader.get(cv::CAP_PROP_FRAME_WIDTH);
    auto height = cvReader.get(cv::CAP_PROP_FRAME_HEIGHT);
    auto fps = cvReader.get(cv::CAP_PROP_FPS);
    cvReader.release();
    return {width, height, fps};
}

}  // namespace utility
}  // namespace dai
