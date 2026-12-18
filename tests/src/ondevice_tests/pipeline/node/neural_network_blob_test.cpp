#include <algorithm>
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstdint>
#include <depthai/depthai.hpp>
#include <memory>
#include <string>
#include <vector>

TEST_CASE("RVC2NG returns the same YOLO outputs for a blob and a SuperBlob archive") {
    const auto infer = [](auto loadModel) {
        dai::Pipeline pipeline;
        REQUIRE(pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2NG);
        auto nn = pipeline.create<dai::node::NeuralNetwork>();
        loadModel(*nn);
        auto input = nn->input.createInputQueue();
        auto output = nn->out.createOutputQueue();
        pipeline.start();

        constexpr unsigned width = 512, height = 288;
        std::array<std::shared_ptr<dai::NNData>, 2> results;
        for(std::size_t index = 0; index < results.size(); ++index) {
            CAPTURE(index);
            auto frame = std::make_shared<dai::ImgFrame>(std::size_t{3} * width * height);
            frame->setType(dai::ImgFrame::Type::BGR888p).setSize(width, height);
            frame->setSequenceNum(100 + index);
            auto pixels = frame->getData();
            for(std::size_t i = 0; i < pixels.size(); ++i) {
                pixels[i] = static_cast<std::uint8_t>(i % width + i / width + 127 * index);
            }
            input->send(frame);
            bool timedOut = false;
            auto result = output->get<dai::NNData>(std::chrono::seconds(10), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(result != nullptr);
            REQUIRE(result->getSequenceNum() == frame->getSequenceNum());
            REQUIRE(result->tensors.size() == 3);
            results[index] = result;
        }
        return results;
    };

    const auto blob = infer([](auto& nn) { nn.setBlob(dai::NNArchive(BLOB_ARCHIVE_PATH).getBlob().value()); });
    const auto superBlob = infer([](auto& nn) { nn.setNNArchive(dai::NNArchive(SUPERBLOB_ARCHIVE_PATH)); });

    const auto checkHead = [&](const std::string& name, unsigned height, unsigned width) {
        CAPTURE(name);
        const auto bytes = [&](const dai::NNData& output) {
            const auto info = output.getTensorInfo(name);
            REQUIRE(info.has_value());
            REQUIRE(info->dataType == dai::TensorInfo::DataType::FP16);
            REQUIRE(info->dims == std::vector<unsigned>{1, 85, height, width});
            const auto size = sizeof(std::uint16_t) * 85 * height * width;
            REQUIRE(info->offset + size <= output.getData().size());
            return output.getData().subspan(info->offset, size);
        };
        const auto first = bytes(*blob[0]);
        const auto second = bytes(*blob[1]);
        const auto archivedFirst = bytes(*superBlob[0]);
        const auto archivedSecond = bytes(*superBlob[1]);
        REQUIRE(std::equal(first.begin(), first.end(), archivedFirst.begin()));
        REQUIRE(std::equal(second.begin(), second.end(), archivedSecond.begin()));
        REQUIRE_FALSE(std::equal(first.begin(), first.end(), second.begin()));
    };
    checkHead("output1_yolov6r2", 36, 64);
    checkHead("output2_yolov6r2", 18, 32);
    checkHead("output3_yolov6r2", 9, 16);
}
