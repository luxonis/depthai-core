#include <catch2/catch_all.hpp>
#include <depthai/depthai.hpp>

TEST_CASE("ImageOutputParser respects RGB and BGR channel order on 3-channel tensors") {
    for(const bool isBgr : {false, true}) {
        CAPTURE(isBgr);
        dai::Pipeline pipeline(false);
        auto parser = pipeline.create<dai::beta::node::ImageOutputParser>();
        parser->setRunOnHost(true);
        parser->setBGROutput(isBgr);
        auto inQ = parser->input.createInputQueue();
        auto outQ = parser->out.createOutputQueue();

        // HWC 2x2x3 tensor: pixels in column 0 = (1.0, 0.5, 0.0), column 1 = (0.0, 0.5, 1.0)
        xt::xarray<float> tensor = xt::xarray<float>::from_shape({2, 2, 3});
        for(std::size_t y = 0; y < 2; ++y) {
            tensor(y, 0, 0) = 1.0f;
            tensor(y, 0, 1) = 0.5f;
            tensor(y, 0, 2) = 0.0f;
            tensor(y, 1, 0) = 0.0f;
            tensor(y, 1, 1) = 0.5f;
            tensor(y, 1, 2) = 1.0f;
        }

        auto nn = std::make_shared<dai::NNData>();
        nn->addTensor("image", tensor, dai::TensorInfo::DataType::FP32, dai::TensorInfo::StorageOrder::HWC);

        pipeline.start();
        inQ->send(nn);
        bool timedOut = false;
        auto frame = outQ->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
        pipeline.stop();

        REQUIRE_FALSE(timedOut);
        REQUIRE(frame != nullptr);
        REQUIRE(frame->getType() == dai::ImgFrame::Type::BGR888i);
        const auto bytes = frame->getData();
        REQUIRE(bytes.size() == 12);
        if(isBgr) {
            CHECK(bytes[0] == 255);
            CHECK(bytes[2] == 0);
            CHECK(bytes[3] == 0);
            CHECK(bytes[5] == 255);
        } else {
            CHECK(bytes[0] == 0);
            CHECK(bytes[2] == 255);
            CHECK(bytes[3] == 255);
            CHECK(bytes[5] == 0);
        }
    }
}
