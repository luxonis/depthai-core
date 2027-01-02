#include <cstring>
#include <map>
#include <numeric>
#include <typeinfo>

#include "../../../helpers/law_test.hpp"
#include "depthai/utility/OffsetMemory.hpp"
#include "depthai/utility/VectorMemory.hpp"
using Type = dai::TensorInfo::DataType;
using Order = dai::TensorInfo::StorageOrder;
using Bytes = std::vector<uint8_t>;

namespace {
struct TypeRow {
    Type type;
    size_t bytes;
    double lowest, highest;
    Bytes one;
};
const TypeRow TYPES[] = {{Type::FP16, 2, -2048, 2048, {0, 0x3C}},
                         {Type::FP32, 4, -16777216, 16777216, {0, 0, 0x80, 0x3F}},
                         {Type::FP64, 8, -2147483648., 2147483647, {0, 0, 0, 0, 0, 0, 0xF0, 0x3F}},
                         {Type::INT, 4, -2147483648., 2147483647, {1, 0, 0, 0}},
                         {Type::I8, 1, -128, 127, {1}},
                         {Type::U8F, 1, 0, 255, {1}},
                         {Type::U16F, 2, 0, 65535, {1, 0}}};
enum class Layout { ROW_MAJOR, COLUMN_MAJOR, PADDED, BROADCAST };

template <typename T>
double randomValue(Rand& r, const TypeRow& row) {
    const double exact = std::is_same<T, float>::value ? 16777216 : 4294967296.;
    const double lo = std::max({row.lowest, -exact, double(std::numeric_limits<T>::lowest())}),
                 hi = std::min({row.highest, exact, double(std::numeric_limits<T>::max())});
    const int kind = r.integer(0, 9);
    return kind == 0 ? lo : kind == 1 ? hi : std::floor(r.real(lo, hi));
}

template <typename T>
struct Source {
    xt::xarray<T> tensor;
    std::vector<double> values;
};
template <typename T>
Source<T> randomSource(Rand& r, const TypeRow& row, Layout layout) {
    using Tensor = xt::xarray<T>;
    typename Tensor::inner_shape_type shape;
    for(int i = r.integer(1, 4); i > 0; --i) shape.push_back(r.integer(0, 2) == 0 ? 1 : static_cast<size_t>(r.integer(2, 7)));
    typename Tensor::inner_strides_type strides(shape.size());
    size_t step = 1;
    for(size_t k = 0; k < shape.size(); ++k) {
        const size_t axis = layout == Layout::COLUMN_MAJOR ? k : shape.size() - 1 - k;
        const bool repeated = (layout == Layout::BROADCAST && axis == 0) || (layout == Layout::ROW_MAJOR && shape[axis] == 1);
        strides[axis] = repeated ? 0 : static_cast<std::ptrdiff_t>(step);
        step *= shape[axis] + (layout == Layout::PADDED && k == 0 ? 2 : 0);
    }
    typename Tensor::storage_type storage(step, T(99));
    Source<T> source;
    source.values.resize(std::accumulate(shape.begin(), shape.end(), static_cast<size_t>(1), std::multiplies<size_t>()));
    const size_t unique = layout == Layout::BROADCAST ? source.values.size() / shape[0] : source.values.size();
    for(size_t i = 0; i < source.values.size(); ++i) {
        size_t at = 0, rest = i;
        for(size_t axis = shape.size(); axis-- > 0; rest /= shape[axis]) at += rest % shape[axis] * size_t(strides[axis]);
        source.values[i] = i >= unique ? source.values[i - unique] : randomValue<T>(r, row);
        storage[at] = T(source.values[i]);
    }
    source.tensor = Tensor(std::move(storage), std::move(shape), std::move(strides));
    return source;
}

template <typename Tensor>
std::vector<double> valuesOf(const Tensor& t) {
    return {t.data(), t.data() + t.size()};
}
Bytes bytesOf(const dai::NNData& message) {
    const auto data = message.data->getData();
    return {data.begin(), data.end()};
}
}  // namespace

TEMPLATE_TEST_CASE("each tensor of a message comes back with its shape and its values", "", int, uint16_t, float, double, int8_t, uint8_t) {
    const auto seed = seeds(60);
    Rand r(seed);
    dai::NNData message;
    std::vector<Source<TestType>> sources;
    size_t end = 0;
    for(size_t k = 0; k < 7; ++k) {
        const auto& row = TYPES[(seed + k) % 7];
        const auto name = std::to_string(k);
        sources.push_back(randomSource<TestType>(r, row, Layout(k % 4)));
        const auto& shape = sources[k].tensor.shape();
        const Order byRank[] = {Order::C, Order::NC, Order::CHW, Order::NCHW};
        message.addTensor(name, sources[k].tensor, row.type);
        const auto info = message.getTensorInfo(name).value();
        CAPTURE(row.type, k);
        CHECK(info.dataType == row.type);
        CHECK(info.order == byRank[shape.size() - 1]);
        CHECK(info.numDimensions == shape.size());
        CHECK(std::equal(shape.begin(), shape.end(), info.dims.begin(), info.dims.end()));
        size_t stride = row.bytes;
        for(size_t axis = shape.size(); axis-- > 0; stride *= shape[axis]) CHECK(info.strides.at(axis) == stride);
        CHECK(info.offset == (end + 63) / 64 * 64);
        end = info.offset + stride;
        CHECK(message.getData().size() == end);
        CHECK(info.getTensorSize() == stride);
    }
    for(size_t k = 0; k < 7; ++k) {
        const auto name = std::to_string(k);
        CAPTURE(k);
        const auto back = message.getTensor<double>(name);
        const auto& shape = sources[k].tensor.shape();
        CHECK(std::equal(shape.begin(), shape.end(), back.shape().begin(), back.shape().end()));
        CHECK(valuesOf(back) == sources[k].values);
        CHECK(valuesOf(message.getTensor<TestType>(name)) == sources[k].values);
        auto& info = message.tensors[k];
        info.qpZp = static_cast<float>(r.integer(-9, 9));
        info.qpScale = static_cast<float>(r.integer(1, 7)) / 8.f;
        CHECK(valuesOf(message.getTensor<double>(name, true)) == sources[k].values);
        info.quantization = true;
        auto real = sources[k].values;
        for(auto& v : real) v = (v - info.qpZp) * info.qpScale;
        CHECK(valuesOf(message.getTensor<double>(name, true)) == real);
        CHECK(valuesOf(message.getTensor<double>(name, info.order, true)) == real);
        CHECK(valuesOf(message.getTensor<double>(name)) == sources[k].values);
    }
    CHECK(valuesOf(message.getFirstTensor<double>()) == sources[0].values);
}

TEST_CASE("a message finds each of its tensors by the name, and no other one") {
    dai::NNData message;
    for(size_t k = 0; k < 7; ++k) message.addTensor(std::to_string(k), std::vector<int>{1}, TYPES[k].type);
    CHECK(message.getAllLayerNames() == std::vector<std::string>{"0", "1", "2", "3", "4", "5", "6"});
    CHECK(message.getFirstTensorDatatype() == TYPES[0].type);
    for(size_t k = 0; k < 8; ++k) {
        const auto name = std::to_string(k);
        dai::TensorInfo info;
        Type type = Type::I8;
        const bool exists = k < 7;
        CHECK(message.hasLayer(name) == exists);
        CHECK(message.getLayer(name, info) == exists);
        CHECK(message.getLayerDatatype(name, type) == exists);
        CHECK(info.name == (exists ? name : ""));
        CHECK(type == (exists ? TYPES[k].type : Type::I8));
        CHECK(message.getTensorInfo(name).has_value() == exists);
        if(exists) CHECK(message.getTensorDatatype(name) == TYPES[k].type);
    }
    CHECK_THROWS_AS(message.getTensor<int>("7"), std::runtime_error);
    CHECK_THROWS_AS(message.getTensorDatatype("7"), std::runtime_error);
    CHECK_THROWS_AS(dai::NNData().getFirstTensorDatatype(), std::runtime_error);
    CHECK(dai::NNData().getFirstTensor<int>().shape().empty());
    CHECK(dai::NNData().getFirstTensor<int>(Order::NC).shape().empty());
}

TEST_CASE("a tensor can be added to a message whose data is in another kind of memory") {
    dai::NNData message;
    message.addTensor("first", std::vector<int>{1, 2});
    message.data = std::make_shared<dai::ConvertedOffsetMemory>(std::make_shared<dai::VectorMemory>(bytesOf(message)));
    message.addTensor("second", std::vector<int>{3});
    CHECK(valuesOf(message.getTensor<double>("first")) == std::vector<double>{1, 2});
    CHECK(valuesOf(message.getTensor<double>("second")) == std::vector<double>{3});
}

TEST_CASE("a message and its copy share one memory, and no tensor of one overwrites a tensor of the other") {
    Rand r(seeds(20));
    std::array<dai::NNData, 2> messages;
    messages[0].addTensor("first", std::vector<int>{1, 2});
    messages[1] = messages[0];
    std::array<std::map<std::string, std::vector<double>>, 2> expected;
    for(int i = 0; i < 10; ++i) {
        const auto to = static_cast<size_t>(i < 2 ? i : r.integer(0, 1)), length = static_cast<size_t>(r.integer(1, 40));
        const auto name = std::to_string(i);
        messages[to].addTensor(name, std::vector<int>(length, i));
        expected[to][name] = std::vector<double>(length, i);
        CHECK(messages[0].data == messages[1].data);
        for(size_t k = 0; k < 2; ++k) {
            for(const auto& [tensor, values] : expected[k]) CHECK(valuesOf(messages[k].getTensor<double>(tensor)) == values);
        }
    }
}

TEST_CASE("the number 1 has the bytes of its data type in the message") {
    for(const auto& row : TYPES) {
        CAPTURE(row.type);
        dai::NNData message;
        message.addTensor("t", std::vector<int>{1}, row.type);
        CHECK(bytesOf(message) == row.one);
    }
}

TEST_CASE("a tensor that is refused changes nothing in the message") {
    using Tensor = xt::xarray<float>;
    constexpr size_t K = 1 << 10, MAX = std::numeric_limits<unsigned>::max();
    struct Row {
        Tensor::inner_shape_type shape;
        Type type;
        std::optional<Order> order;
        const std::type_info& error;
    };
    const Row rows[] = {{{2 * K * K, K * K, K * K}, Type::FP64, {}, typeid(std::overflow_error)},
                        {{4 * K * K, 2 * K * K, 2 * K * K}, Type::FP64, {}, typeid(std::overflow_error)},
                        {{MAX + 1, 1}, Type::U8F, {}, typeid(std::overflow_error)},
                        {{MAX, Bytes().max_size() / MAX + 1}, Type::U8F, {}, typeid(std::length_error)},
                        {{2, 3}, Type::FP32, Order::NCHW, typeid(std::runtime_error)},
                        {{6}, Type::FP32, Order::CHW, typeid(std::runtime_error)},
                        {{1, 1, 1, 1, 1}, Type::FP32, {}, typeid(std::runtime_error)},
                        {{1}, Type(7), {}, typeid(std::invalid_argument)}};
    dai::NNData message;
    const Bytes existing{7};
    message.addTensor("existing", existing);
    const auto before = dai::utility::serialize(message);
    for(const auto& row : rows) {
        CAPTURE(row.shape, int(row.type));
        const Tensor tensor(Tensor::storage_type{1}, Tensor::inner_shape_type(row.shape), Tensor::inner_strides_type(row.shape.size(), 0));
        try {
            row.order ? message.addTensor("refused", tensor, row.type, *row.order) : message.addTensor("refused", tensor, row.type);
            FAIL_CHECK("no error");
        } catch(const std::exception& e) {
            CHECK(typeid(e) == row.error);
            CHECK_THAT(e.what(), Catch::Matchers::ContainsSubstring("ensor"));
        }
        CHECK(bytesOf(message) == existing);
        CHECK(dai::utility::serialize(message) == before);
    }
    CHECK_THROWS_AS(message.addTensor("refused", std::vector<std::string>{"text"}), std::runtime_error);
    CHECK(dai::utility::serialize(message) == before);
    message.addTensor("next", Bytes{8});
    CHECK(message.getTensor<int>("existing")(0, 0) == 7);
    CHECK(message.getTensor<int>("next")(0, 0) == 8);
}

namespace {
template <typename T>
void checkOverloads(const std::vector<T>& x, std::optional<Type> type) {
    dai::NNData message;
    const xt::xarray<T> array = xt::adapt(x, std::vector<size_t>{2, x.size() / 2});
    message.addTensor("vector", x);
    message.addTensor("array", array);
    message.template addTensor<T>("vector, template", x);
    message.template addTensor<T>("array, template", array);
    if(type) message.addTensor("vector, type", x, *type), message.addTensor("array, type", array, *type);
    for(const auto& t : message.getAllLayers()) {
        CAPTURE(t.name);
        if(type) CHECK(t.dataType == *type);
        const auto columns = unsigned(x.size());
        CHECK(t.dims == (t.name[0] == 'v' ? std::vector<unsigned>{1, columns} : std::vector<unsigned>{2, columns / 2}));
        const auto back = message.getTensor<T>(t.name);
        CHECK(std::vector<T>(back.begin(), back.end()) == x);
    }
}
template <typename T>
void checkDefaultType(Type expected) {
    using Limits = std::numeric_limits<T>;
    checkOverloads<T>({0, 1, 42, T(Limits::max() / 2), Limits::max(), Limits::lowest()}, expected);
}
}  // namespace

TEST_CASE("a tensor that is added without a data type loses no value") {
    checkDefaultType<int>(Type::INT);
    checkDefaultType<float>(Type::FP32);
    checkDefaultType<double>(Type::FP64);
    checkDefaultType<int8_t>(Type::I8);
    checkDefaultType<uint8_t>(Type::U8F);
    checkOverloads<uint16_t>({0, 1, 2, 42, 2047, 2048}, {});
}

TEST_CASE("a uint16_t tensor keeps each value with the data type U16F") {
    const std::vector<uint16_t> x{0, 2049, 4097, 42, 8191, 65535};
    dai::NNData message;
    message.addTensor("vector", x, Type::U16F);
    message.addTensor("array", xt::xarray<uint16_t>(xt::adapt(x, std::vector<size_t>{2, 3})), Type::U16F);
    for(const auto& t : message.getAllLayers()) {
        CHECK(t.dataType == Type::U16F);
        CHECK(t.dims == (t.name == "vector" ? std::vector<unsigned>{1, 6} : std::vector<unsigned>{2, 3}));
        CHECK(valuesOf(message.getTensor<uint16_t>(t.name)) == std::vector<double>(x.begin(), x.end()));
    }
}

TEST_CASE("getTensor reads the memory of emplaceTensor, between the tensors that are added before and after it") {
    const std::vector<float> x = {1, 2, 3, 4, 5, 6};
    dai::NNData message;
    message.addTensor("before", Bytes(64, 7));
    dai::TensorInfo info;
    info.name = "t", info.order = Order::NC, info.dataType = Type::FP32, info.dims = {2, 3}, info.strides = {12, 4};
    auto memory = message.emplaceTensor(info);
    REQUIRE(memory.size() == 24);
    for(size_t i = 0; i < x.size(); ++i) std::memcpy(memory.data() + 4 * i, &x[i], 4);
    message.addTensor("after", Bytes{8, 9});
    CHECK(valuesOf(message.getTensor<double>("t")) == std::vector<double>(x.begin(), x.end()));
    CHECK(valuesOf(message.getTensor<double>("before")) == std::vector<double>(64, 7));
    CHECK(valuesOf(message.getTensor<double>("after")) == std::vector<double>{8, 9});
}
