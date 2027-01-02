#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <depthai/pipeline/datatype/NNData.hpp>

#include "depthai/common/TensorInfo.hpp"
#include "xtensor/misc/xmanipulation.hpp"

TEST_CASE("NNData float storage conversions") {
    dai::NNData nndata;
    xt::xarray<double, xt::layout_type::dynamic> tensorB1 = {1, 2, 3, 4, 5, 7};

    REQUIRE_THROWS(nndata.addTensor<double>("b", tensorB1, dai::TensorInfo::StorageOrder::CHW));
    REQUIRE_NOTHROW(nndata.addTensor<float>("b1", tensorB1, dai::TensorInfo::StorageOrder::C));

    REQUIRE(nndata.getTensor<double>("b1", dai::TensorInfo::StorageOrder::C).shape() == std::vector<size_t>{6});
    REQUIRE(nndata.getTensor<double>("b1", dai::TensorInfo::StorageOrder::NC).shape() == std::vector<size_t>{1, 6});
    REQUIRE(nndata.getTensor<double>("b1", dai::TensorInfo::StorageOrder::CN).shape() == std::vector<size_t>{6, 1});
    REQUIRE(nndata.getTensor<double>("b1", dai::TensorInfo::StorageOrder::NCHW).shape() == std::vector<size_t>{1, 6, 1, 1});

    REQUIRE(nndata.getTensor<double>("b1", dai::TensorInfo::StorageOrder::C) == tensorB1);
}

TEST_CASE("NNData double storage conversions") {
    dai::NNData nndata;
    xt::xarray<float, xt::layout_type::dynamic> tensorC1 = {{1, 2, 3, 4, 5, 7}};

    REQUIRE_THROWS(nndata.addTensor<float>("cc1", tensorC1, dai::TensorInfo::StorageOrder::CHW));
    REQUIRE_THROWS(nndata.addTensor<float>("cc1", tensorC1, dai::TensorInfo::StorageOrder::NHCW));

    REQUIRE_NOTHROW(nndata.addTensor<float>("c1", tensorC1, dai::TensorInfo::StorageOrder::NC));

    REQUIRE(nndata.getTensor<float>("c1", dai::TensorInfo::StorageOrder::NC).shape() == std::vector<size_t>{1, 6});
    REQUIRE(nndata.getTensor<float>("c1", dai::TensorInfo::StorageOrder::CN).shape() == std::vector<size_t>{6, 1});
    REQUIRE(nndata.getTensor<float>("c1", dai::TensorInfo::StorageOrder::C).shape() == std::vector<size_t>{6});
    REQUIRE(nndata.getTensor<float>("c1", dai::TensorInfo::StorageOrder::NCHW).shape() == std::vector<size_t>{1, 6, 1, 1});

    REQUIRE_THROWS_AS(nndata.getTensor<float>("c1", dai::TensorInfo::StorageOrder::W), std::runtime_error);

    REQUIRE(nndata.getTensor<float>("c1", dai::TensorInfo::StorageOrder::NC) == tensorC1);
}

TEST_CASE("TensorInfo axis getters and stride getters match the StorageOrder label bijection") {
    using Order = dai::TensorInfo::StorageOrder;
    const std::vector<Order> allOrders = {
        Order::NHWC,
        Order::NHCW,
        Order::NCHW,
        Order::HWC,
        Order::CHW,
        Order::WHC,
        Order::HCW,
        Order::WCH,
        Order::CWH,
        Order::NC,
        Order::CN,
        Order::C,
        Order::H,
        Order::W,
    };

    for(const auto order : allOrders) {
        std::ostringstream oss;
        oss << order;
        const std::string label = oss.str();
        CAPTURE(order, label);

        dai::TensorInfo info;
        info.order = order;
        info.dataType = dai::TensorInfo::DataType::FP32;
        info.numDimensions = static_cast<unsigned int>(label.size());
        info.dims.resize(label.size());
        info.strides.resize(label.size());

        constexpr std::array<unsigned int, 4> distinctDims = {2U, 3U, 5U, 7U};
        constexpr std::array<unsigned int, 4> distinctStrides = {11U, 13U, 17U, 19U};
        for(std::size_t i = 0; i < label.size(); ++i) {
            info.dims[i] = distinctDims[i];
            info.strides[i] = distinctStrides[i];
        }

        const auto expectedDim = [&](char axis) -> int {
            const auto pos = label.find(axis);
            return pos == std::string::npos ? 0 : static_cast<int>(info.dims[pos]);
        };
        const auto expectedStride = [&](char axis) -> std::size_t {
            const auto pos = label.find(axis);
            return pos == std::string::npos ? 0U : static_cast<std::size_t>(info.strides[pos]);
        };

        CHECK(info.getWidth() == expectedDim('W'));
        CHECK(info.getHeight() == expectedDim('H'));
        CHECK(info.getChannels() == expectedDim('C'));
        CHECK(info.getWidthStride() == expectedStride('W'));
        CHECK(info.getHeightStride() == expectedStride('H'));
        CHECK(info.getChannelStride() == expectedStride('C'));

        info.strides.pop_back();
        CHECK_THROWS_AS(info.getWidthStride(), std::runtime_error);
        CHECK_THROWS_AS(info.getHeightStride(), std::runtime_error);
        CHECK_THROWS_AS(info.getChannelStride(), std::runtime_error);
    }
}

TEST_CASE("TensorInfo::getTensorSize handles missing or zero strides safely") {
    dai::TensorInfo info;
    info.order = dai::TensorInfo::StorageOrder::CHW;
    info.dataType = dai::TensorInfo::DataType::FP32;
    info.numDimensions = 3;
    info.dims = {3, 4, 5};

    SECTION("Empty strides fall back to dense product times dtype size") {
        info.strides.clear();
        REQUIRE(info.getTensorSize() == std::size_t{3} * 4 * 5 * sizeof(float));
    }
    SECTION("All-zero strides fall back to dense product times dtype size") {
        info.strides = {0, 0, 0};
        REQUIRE(info.getTensorSize() == std::size_t{3} * 4 * 5 * sizeof(float));
    }
    SECTION("Large stride multiplication does not overflow 32-bit unsigned") {
        info.dims = {1024, 1024, 1024};
        info.strides = {1024U * 1024U * 8U, 1024U * 8U, 8U};
        REQUIRE(info.getTensorSize() == std::size_t{1024} * 1024 * 1024 * 8);
    }
}

TEST_CASE("NNData getTensor rejects a tensor that does not fit in the buffer") {
    using Catch::Matchers::ContainsSubstring;
    for(const auto type : {dai::TensorInfo::DataType::U8F, dai::TensorInfo::DataType::FP16, dai::TensorInfo::DataType::FP32}) {
        dai::NNData message;
        message.addTensor("t", std::vector<float>(64, 1.0f), type);
        message.data->setSize(message.tensors[0].offset + 1);
        const auto needed = std::to_string(64 * message.tensors[0].getDataTypeSize());
        REQUIRE_THROWS_WITH(message.getTensor<float>("t"), ContainsSubstring("Tensor t") && ContainsSubstring("needs " + needed + " bytes"));
    }
}
