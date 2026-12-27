#include <spdlog/async.h>
#include <spdlog/sinks/null_sink.h>

#include <catch2/catch_all.hpp>
#include <cstring>
#include <vector>

#include "depthai/pipeline/datatype/NNData.hpp"
#include "pipeline/utilities/SegmentationParser/SegmentationParserUtils.hpp"

namespace {

using DataType = dai::TensorInfo::DataType;
using Order = dai::TensorInfo::StorageOrder;

dai::NNData tensor(DataType type, Order order, std::vector<unsigned> dims, std::size_t elemSize, const std::vector<std::uint8_t>& bytes) {
    dai::TensorInfo info;
    info.name = "t";
    info.dataType = type;
    info.order = order;
    info.numDimensions = static_cast<unsigned>(dims.size());
    info.dims = dims;
    info.strides.resize(dims.size());
    std::size_t stride = elemSize;
    for(std::size_t k = dims.size(); k-- > 0;) {
        info.strides[k] = static_cast<unsigned>(stride);
        stride *= dims[k];
    }
    REQUIRE(bytes.size() == stride);
    dai::NNData data(stride + 64);
    data.data->setSize(0);
    auto span = data.emplaceTensor(info);
    std::memcpy(span.data(), bytes.data(), bytes.size());
    return data;
}

std::vector<std::uint8_t> mask(const dai::NNData& data, unsigned step, bool backgroundClass = false, bool singleLayer = false) {
    auto pool = std::make_shared<spdlog::details::thread_pool>(8, 1);
    auto logger = std::make_shared<spdlog::async_logger>("test", std::make_shared<spdlog::sinks::null_sink_mt>(), pool);
    dai::SegmentationParserConfig config;
    config.setStepSize(step);
    auto info = *data.getTensorInfo("t");
    dai::SegmentationMask out;
    if(singleLayer) {
        auto copy = data;
        dai::utilities::SegmentationParserUtils::copySingleLayerMaskData(out, copy, info, config, logger);
    } else {
        dai::utilities::SegmentationParserUtils::computeSegmentationMask(out, data, info, config, backgroundClass, logger);
    }
    REQUIRE(out.getWidth() == static_cast<std::size_t>(info.getWidth() / step));
    REQUIRE(out.getHeight() == static_cast<std::size_t>(info.getHeight() / step));
    return out.getMaskData();
}

}  // namespace

TEST_CASE("Segmentation argmax with a size that is not a multiple of the step uses only the pixels of the mask") {
    // 2 classes, 4 rows, 3 columns, step 2: the mask is 1x2 and takes the pixels (row 0, col 0) and (row 2, col 0).
    // Column 2 is not in the mask: its high class 1 score must not reach the pixel (row 2, col 0), where class 0 wins.
    std::vector<std::uint8_t> nchw(2 * 4 * 3, 0);
    nchw[1 * 12 + 0 * 3 + 0] = 30;
    nchw[0 * 12 + 2 * 3 + 0] = 100;
    nchw[1 * 12 + 2 * 3 + 0] = 50;
    nchw[1 * 12 + 0 * 3 + 2] = 200;
    nchw[1 * 12 + 2 * 3 + 2] = 200;
    const std::vector<std::uint8_t> expected{1, 0};
    CHECK(mask(tensor(DataType::U8F, Order::NCHW, {1, 2, 4, 3}, 1, nchw), 2) == expected);

    std::vector<std::uint8_t> nhwc(nchw.size());
    for(int c = 0; c < 2; ++c)
        for(int p = 0; p < 12; ++p) nhwc[p * 2 + c] = nchw[c * 12 + p];
    CHECK(mask(tensor(DataType::U8F, Order::NHWC, {1, 4, 3, 2}, 1, nhwc), 2) == expected);

    std::vector<std::uint8_t> half(nchw.size() * 2);
    for(std::size_t i = 0; i < nchw.size(); ++i) {
        const std::uint16_t h = nchw[i] == 0 ? 0 : static_cast<std::uint16_t>(0x5000 + nchw[i]);
        std::memcpy(&half[2 * i], &h, 2);
    }
    CHECK(mask(tensor(DataType::FP16, Order::NCHW, {1, 2, 4, 3}, 2, half), 2) == expected);

    std::vector<std::uint8_t> classes(4 * 3 * 4, 0);
    const std::int32_t inMask = 7, outside = 9;
    std::memcpy(&classes[(2 * 3 + 0) * 4], &inMask, 4);
    std::memcpy(&classes[(0 * 3 + 2) * 4], &outside, 4);
    CHECK(mask(tensor(DataType::INT, Order::NCHW, {1, 1, 4, 3}, 4, classes), 2, false, true) == std::vector<std::uint8_t>{0, 7});
}

TEST_CASE("Segmentation argmax with a step larger than the tensor gives an empty mask") {
    CHECK(mask(tensor(DataType::U8F, Order::NCHW, {1, 2, 1, 1}, 1, {3, 5}), 2).empty());
    CHECK(mask(tensor(DataType::U8F, Order::NHWC, {1, 1, 1, 2}, 1, {3, 5}), 2).empty());
}

TEST_CASE("Segmentation parser rejects a tensor that does not fit in the NNData buffer") {
    using Catch::Matchers::ContainsSubstring;
    auto scores = tensor(DataType::U8F, Order::NCHW, {1, 2, 2, 2}, 1, std::vector<std::uint8_t>(8, 1));
    scores.data->setSize(scores.tensors[0].offset + 4);
    CHECK_THROWS_WITH(mask(scores, 1), ContainsSubstring("tensor 't'") && ContainsSubstring("needs 8 bytes") && ContainsSubstring("buffer has"));
    auto classes = tensor(DataType::INT, Order::NCHW, {1, 1, 2, 2}, 4, std::vector<std::uint8_t>(16, 1));
    classes.data->setSize(classes.tensors[0].offset + 4);
    CHECK_THROWS_WITH(mask(classes, 1, false, true), ContainsSubstring("tensor 't'") && ContainsSubstring("needs 16 bytes") && ContainsSubstring("buffer has"));
}
