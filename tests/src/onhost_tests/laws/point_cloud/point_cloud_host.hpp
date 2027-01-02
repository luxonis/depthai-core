#pragma once
#include <mutex>
#include <optional>

#include "point_cloud_scene.hpp"

namespace {
std::shared_ptr<dai::ImgFrame> rawFrame(const cv::Mat& m, dai::ImgFrame::Type type) {
    auto f = std::make_shared<dai::ImgFrame>();
    f->setType(type).setSize(m.cols, m.rows).setStride(static_cast<unsigned>(m.step[0]));
    f->setData(std::vector<uint8_t>(m.data, m.data + m.total() * m.elemSize()));
    return f;
}
dai::ImgTransformation transformationOf(const Scene& s, const dai::Extrinsics& extrinsics) {
    Mat3 k, m;
    for(int i = 0; i < 9; ++i) k[i / 3][i % 3] = static_cast<float>(s.lensMatrix.val[i]), m[i / 3][i % 3] = static_cast<float>(s.change.val[i]);
    dai::ImgTransformation t(s.w, s.h, k, s.fisheye ? dai::CameraModel::Fisheye : dai::CameraModel::Perspective, s.lens, extrinsics);
    return t.addTransformation(m);
}
dai::Extrinsics extrinsicsOf(const Matx44d& mm, Socket to, const std::string& device) {
    dai::Extrinsics e(toMat4(mm), to, Unit::MILLIMETER);
    e.toDeviceId = device;
    return e;
}

struct Logs {
    struct State {
        std::mutex mtx;
        std::vector<dai::LogMessage> all;
    };
    std::shared_ptr<State> state = std::make_shared<State>();
    int id = dai::addLogCallback([state = state](dai::LogMessage m) {
        std::lock_guard<std::mutex> lock(state->mtx);
        state->all.push_back(std::move(m));
    });
    ~Logs() {
        dai::removeLogCallback(id);
    }
    int count(const std::string& part) const {
        std::lock_guard<std::mutex> lock(state->mtx);
        return static_cast<int>(std::count_if(state->all.begin(), state->all.end(), [&](const auto& m) { return m.payload.find(part) != std::string::npos; }));
    }
    void wait(const std::string& part, int n = 1) const {
        REQUIRE(soon([&] { return count(part) >= n; }));
    }
};

struct Input {
    std::string stream;
    Scene scene;
    dai::Extrinsics extrinsics;
    std::shared_ptr<dai::ImgFrame> color = nullptr;
    size_t missingBytes = 0;
    std::optional<dai::ImgTransformation> transformation = {};
    dai::ImgFrame::Type type = dai::ImgFrame::Type::RAW16;
};

struct Host {
    dai::Pipeline pipeline{false};
    std::shared_ptr<Cloud> node;
    std::shared_ptr<dai::MessageQueue> clouds, passed;
    std::map<std::string, std::shared_ptr<dai::InputQueue>> depth, color;
    std::vector<std::shared_ptr<dai::ImgFrame>> sent;
    int64_t frames = 0;
    explicit Host(const std::vector<std::shared_ptr<dai::Device>>& devices = {}) {
        for(const auto& device : devices) pipeline.addDevice(device);
        node = devices.empty() ? pipeline.create<Cloud>() : pipeline.create<Cloud>(devices.back());
        node->setRunOnHost(true);
        node->setLogLevel(dai::LogLevel::ERR);
        clouds = node->outputPointCloud.createOutputQueue();
        passed = node->passthroughDepth.createOutputQueue();
    }
    ~Host() {
        pipeline.stop();
        pipeline.wait();
    }
    void send(const std::vector<Input>& inputs) {
        for(const auto& in : inputs) {
            if(!depth[in.stream]) depth[in.stream] = node->getDepthInput(in.stream).createInputQueue();
            if(in.color && !color[in.stream]) color[in.stream] = node->getColorInput(in.stream).createInputQueue();
        }
        if(!pipeline.isRunning()) pipeline.start();
        sent.clear();
        const auto now = std::chrono::steady_clock::now();
        for(const auto& in : inputs) {
            auto frame = rawFrame(in.scene.depth, dai::ImgFrame::Type::RAW16);
            frame->setTransformation(transformationOf(in.scene, in.extrinsics));
            if(in.missingBytes) frame->setData(std::vector<uint8_t>(frame->getData().size() - in.missingBytes));
            if(in.transformation) frame->setTransformation(*in.transformation);
            frame->setType(in.type);
            frame->setTimestamp(now + std::chrono::milliseconds(sent.size()));
            frame->setSequenceNum(++frames);
            frame->setInstanceNum(static_cast<unsigned>(frames % 7));
            depth[in.stream]->send(frame);
            if(in.color) {
                auto copy = std::make_shared<dai::ImgFrame>(*in.color);
                copy->setTimestamp(now);
                color[in.stream]->send(copy);
            }
            sent.push_back(frame);
        }
    }
    std::shared_ptr<dai::PointCloudData> cloud(const std::vector<Input>& inputs) {
        send(inputs);
        bool timedOut = false;
        auto out = clouds->get<dai::PointCloudData>(std::chrono::seconds(20), timedOut);
        REQUIRE(out != nullptr);
        return out;
    }
};

int wrongPoints(const std::vector<Input>& inputs,
                const dai::PointCloudData& cloud,
                const std::vector<Matx44d>& poses,
                double unit,
                bool organized,
                double low = 0,
                double high = 65535) {
    const auto compare = [&](const auto& points) {
        size_t i = 0;
        int wrong = 0;
        for(size_t n = 0; n < inputs.size(); ++n) wrong += inputs[n].scene.wrongPoints(points, i, scaled(poses[n], unit), unit, organized, low, high);
        return wrong + static_cast<int>(points.size() - i);
    };
    return cloud.isColor() ? compare(cloud.getPointsRGB()) : compare(cloud.getPoints());
}
}  // namespace
