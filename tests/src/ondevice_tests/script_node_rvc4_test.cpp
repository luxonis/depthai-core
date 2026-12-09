
#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <map>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/pipeline/InputQueue.hpp"

const std::string kNNDataRoundtripScript = R"(
while True:
    src = node.inputs["in"].get()
    if src is None:
        break

    node.outputs["out"].send(src)
    break
)";

void setCommonMessageFields(dai::NNData& msg, int seqNo, int timestampMs) {
    auto timestamp = std::chrono::steady_clock::now() + std::chrono::milliseconds{timestampMs};
    msg.setSequenceNum(seqNo);
    msg.setTimestamp(timestamp);
    msg.setTimestampDevice(timestamp + std::chrono::milliseconds{7});
    msg.batchSize = 3;

    dai::ImgTransformation transform(640, 400);
    transform.addCrop(14, 18, 320, 220).addScale(0.65F, 0.85F);
    msg.transformation = transform;
}

template <typename T>
std::shared_ptr<T> runTypedScriptRoundtrip(const std::shared_ptr<T>& input, const std::string& scriptText) {
    dai::Pipeline pipeline;
    auto script = pipeline.create<dai::node::Script>();
    script->setScript(scriptText);

    auto in = script->inputs["in"].createInputQueue();
    auto out = script->outputs["out"].createOutputQueue();

    pipeline.start();
    in->send(input);

    bool hasTimedOut = false;
    auto output = out->get<T>(std::chrono::seconds(1), hasTimedOut);
    REQUIRE_FALSE(hasTimedOut);
    REQUIRE(output != nullptr);
    return output;
}

void requireTensorInfoEqual(const dai::TensorInfo& expected, const dai::TensorInfo& actual) {
    REQUIRE(actual.order == expected.order);
    REQUIRE(actual.dataType == expected.dataType);
    REQUIRE(actual.numDimensions == expected.numDimensions);
    REQUIRE(actual.dims == expected.dims);
    REQUIRE(actual.strides == expected.strides);
    REQUIRE(actual.name == expected.name);
    REQUIRE(actual.offset == expected.offset);
    REQUIRE(actual.quantization == expected.quantization);
    REQUIRE(actual.qpScale == Catch::Approx(expected.qpScale));
    REQUIRE(actual.qpZp == Catch::Approx(expected.qpZp));
}

TEST_CASE("NNData roundtrip in Script node") {
    auto input = std::make_shared<dai::NNData>();
    setCommonMessageFields(*input, 301, 1434);

    xt::xarray<int> intTensor = {{1, -2, 3}, {4, 5, -6}};
    xt::xarray<uint16_t> u16Tensor = {{{1000U, 2049U}, {4097U, 65535U}}, {{7U, 8U}, {9U, 10U}}};
    xt::xarray<float> fp16Tensor = {0.25F, -1.5F, 3.75F, 9.0F};
    xt::xarray<float> fp32Tensor = {{1.25F, -2.5F}, {3.0F, 4.125F}};
    xt::xarray<double> fp64Tensor = {1.0, -2.25, 3.5, 8.75};
    xt::xarray<std::int8_t> i8Tensor = {{-128, -2, 3}, {4, 5, 127}};
    xt::xarray<std::uint8_t> u8Tensor = {0U, 1U, 127U, 255U};

    const std::vector<std::pair<std::string, dai::TensorInfo::DataType>> expectedDatatypes = {
        {"int_tensor", dai::TensorInfo::DataType::INT},
        {"u16_tensor", dai::TensorInfo::DataType::U16F},
        {"fp16_tensor", dai::TensorInfo::DataType::FP16},
        {"fp32_tensor", dai::TensorInfo::DataType::FP32},
        {"fp64_tensor", dai::TensorInfo::DataType::FP64},
        {"i8_tensor", dai::TensorInfo::DataType::I8},
        {"u8_tensor", dai::TensorInfo::DataType::U8F},
    };

    input->addTensor("int_tensor", intTensor, dai::TensorInfo::DataType::INT, dai::TensorInfo::StorageOrder::NC);
    input->addTensor("u16_tensor", u16Tensor, dai::TensorInfo::DataType::U16F, dai::TensorInfo::StorageOrder::HCW);
    input->addTensor("fp16_tensor", fp16Tensor, dai::TensorInfo::DataType::FP16, dai::TensorInfo::StorageOrder::C);
    input->addTensor("fp32_tensor", fp32Tensor, dai::TensorInfo::DataType::FP32, dai::TensorInfo::StorageOrder::NC);
    input->addTensor("fp64_tensor", fp64Tensor, dai::TensorInfo::DataType::FP64, dai::TensorInfo::StorageOrder::C);
    input->addTensor("i8_tensor", i8Tensor, dai::TensorInfo::DataType::I8, dai::TensorInfo::StorageOrder::NC);
    input->addTensor("u8_tensor", u8Tensor, dai::TensorInfo::DataType::U8F, dai::TensorInfo::StorageOrder::C);

    auto u16InfoIt = std::find_if(input->tensors.begin(), input->tensors.end(), [](const dai::TensorInfo& tensor) { return tensor.name == "u16_tensor"; });
    REQUIRE(u16InfoIt != input->tensors.end());
    u16InfoIt->quantization = true;
    u16InfoIt->qpScale = 0.5F;
    u16InfoIt->qpZp = 11.0F;

    auto output = runTypedScriptRoundtrip(input, kNNDataRoundtripScript);

    REQUIRE(output->getSequenceNum() == input->getSequenceNum());
    REQUIRE(output->getTimestamp() == input->getTimestamp());
    REQUIRE(output->getTimestampDevice() == input->getTimestampDevice());
    REQUIRE(output->batchSize == input->batchSize);

    REQUIRE(expectedDatatypes.size() == input->tensors.size());

    const auto expectedLayers = input->getAllLayers();
    const auto actualLayers = output->getAllLayers();
    REQUIRE(actualLayers.size() == expectedLayers.size());
    REQUIRE(actualLayers.size() == expectedDatatypes.size());
    for(const auto& [tensorName, expectedDatatype] : expectedDatatypes) {
        auto expectedInfo = input->getTensorInfo(tensorName);
        auto actualInfo = output->getTensorInfo(tensorName);
        REQUIRE(expectedInfo.has_value());
        REQUIRE(actualInfo.has_value());
        REQUIRE(actualInfo->dataType == expectedDatatype);
        requireTensorInfoEqual(*expectedInfo, *actualInfo);
    }
}

struct ConnectorPins {
    std::string usbDp;
    std::string det;
};

const std::map<std::string, ConnectorPins> pinsByConnectorType = {
    {"m8", {"3", "7"}},
    {"m16", {"G", "E"}},
};

std::string connectorTypeOf(const std::string& productName) {
    const bool oak4Max = productName.rfind("OAK4-MAX", 0) == 0 || productName.rfind("OAK-4-MAX", 0) == 0;
    return oak4Max ? "m16" : "m8";
}

// ISOLATED lets a device with an M8 cable on DET start without a MASTER. The GPIO checks use no FSYNC pin, so a refused ISOLATED only warns.
ConnectorPins isolatedConnectorPins(const std::shared_ptr<dai::Device>& device) {
    const auto productName = device->getProductName();
    UNSCOPED_INFO(productName);
    const auto [isolated, reason] = device->setExternalFrameSyncRole(dai::ExternalFrameSyncRole::ISOLATED);
    if(!isolated) {
        WARN("ISOLATED was refused, the GPIO checks run in the frame sync role the device has: " + reason);
    }
    return pinsByConnectorType.at(connectorTypeOf(productName));
}

std::string gpioScript(const ConnectorPins& pins, const std::string& body) {
    return "usb_dp_pin = \"aux-" + pins.usbDp + "\"\ndet_pin = \"aux-" + pins.det + "\"\n" + R"(
import GPIO

def send(text):
    message = Buffer()
    message.setData(list(text.encode()))
    node.outputs["out"].send(message)
)" + body;
}

std::string nextText(const std::shared_ptr<dai::MessageQueue>& out) {
    bool hasTimedOut = false;
    auto message = out->get<dai::Buffer>(std::chrono::seconds(10), hasTimedOut);
    REQUIRE_FALSE(hasTimedOut);
    REQUIRE(message != nullptr);
    auto data = message->getData();
    return std::string(data.begin(), data.end());
}

std::string setupRefusal(const std::string& label, const std::string& reason) {
    return "Cannot set up \"aux-" + label + "\": " + reason;
}

const std::string noDriver = "this device has no aux connector driver";

std::string detAttached(const std::string& label) {
    return "pin " + label + " is busy: something is attached to DET. Unplug it to use pin " + label + " as GPIO";
}

TEST_CASE("Script GPIO sets up connector pins by name and refuses with reasons") {
    dai::Pipeline pipeline;
    const auto pins = isolatedConnectorPins(pipeline.getDefaultDevice());
    auto script = pipeline.create<dai::node::Script>();
    script->setScript(gpioScript(pins, R"(
def refusal(name, **kwargs):
    try:
        GPIO.setup(name, GPIO.IN, **kwargs)
    except Exception as error:
        return str(error)
    GPIO.release(name)
    return "set up"

def input_round_trip(name):
    try:
        results = [GPIO.setup(name, GPIO.IN)]
    except Exception as error:
        return str(error)
    results += [GPIO.read(name), GPIO.setup(name, GPIO.IN), GPIO.read(name), refusal(name, pud=GPIO.PULL_DOWN), GPIO.read(name)]
    results += [GPIO.release(name), GPIO.read(name)]
    return "; ".join(str(result) for result in results)

for text in [refusal("aux-99"), refusal("aux-1", pud=GPIO.PULL_DOWN), refusal("1"), refusal(usb_dp_pin), input_round_trip(det_pin)]:
    send(text)
)"));
    auto out = script->outputs["out"].createOutputQueue();
    pipeline.start();

    auto noPin = nextText(out);
    INFO(noPin);
    REQUIRE((noPin == setupRefusal("99", "no pin 99 on this board") || noPin == setupRefusal("99", noDriver)));
    REQUIRE(nextText(out) == "Cannot set up \"aux-1\": connector pins have no pull-down");
    REQUIRE(nextText(out) == "Cannot set up \"1\": a connector pin is named \"aux-<label>\", such as \"aux-1\"");

    using Catch::Matchers::Equals;
    using Catch::Matchers::Matches;
    auto fixedPin = nextText(out);
    REQUIRE_THAT(fixedPin, Equals(setupRefusal(pins.usbDp, "pin " + pins.usbDp + " is a fixed pin (usb-dp)")) || Equals(setupRefusal(pins.usbDp, noDriver)));
    auto det = nextText(out);
    REQUIRE_THAT(det,
                 Matches("0; [01]; 0; [01]; " + setupRefusal(pins.det, "connector pins have no pull-down") + "; [01]; 0; -1")
                     || Equals(setupRefusal(pins.det, noDriver)) || Equals(setupRefusal(pins.det, detAttached(pins.det))));
}

TEST_CASE("Script GPIO drives a connector pin as an output and changes its direction while it is set up") {
    dai::Pipeline pipeline;
    const auto pins = isolatedConnectorPins(pipeline.getDefaultDevice());
    auto script = pipeline.create<dai::node::Script>();
    script->setScript(gpioScript(pins, R"(
def output_round_trip(name):
    try:
        results = [GPIO.setup(name, GPIO.IN)]
    except Exception as error:
        return str(error)
    results += [GPIO.setup(name, GPIO.OUT), GPIO.write(name, 1), GPIO.read(name), GPIO.write(name, 0), GPIO.read(name), GPIO.setup(name, GPIO.IN)]
    try:
        results.append(GPIO.write(name, 1))
    except Exception as error:
        results.append(str(error))
    results += [GPIO.release(name), GPIO.write(name, 1)]
    return "; ".join(str(result) for result in results)

send(output_round_trip(det_pin))
)"));
    auto out = script->outputs["out"].createOutputQueue();
    pipeline.start();

    using Catch::Matchers::Equals;
    auto det = nextText(out);
    REQUIRE_THAT(det,
                 Equals("0; 0; 0; 1; 0; 0; 0; Failed to write GPIO line value: Operation not permitted; 0; 1") || Equals(setupRefusal(pins.det, noDriver))
                     || Equals(setupRefusal(pins.det, detAttached(pins.det))));
}

TEST_CASE("Script GPIO pins that a session leaves set up are free in the next session") {
    using Catch::Matchers::Equals;
    using Catch::Matchers::Matches;
    std::string deviceId;
    ConnectorPins pins;
    {
        dai::Pipeline pipeline;
        deviceId = pipeline.getDefaultDevice()->getDeviceId();
        pins = isolatedConnectorPins(pipeline.getDefaultDevice());
        auto script = pipeline.create<dai::node::Script>();
        script->setScript(gpioScript(pins, R"(
try:
    send(str(GPIO.setup(det_pin, GPIO.OUT)))
except Exception as error:
    send(str(error))
)"));
        auto out = script->outputs["out"].createOutputQueue();
        pipeline.start();
        auto firstSession = nextText(out);
        REQUIRE_THAT(firstSession, Equals("0") || Equals(setupRefusal(pins.det, noDriver)) || Equals(setupRefusal(pins.det, detAttached(pins.det))));
    }

    auto device = std::make_shared<dai::Device>(dai::DeviceInfo(deviceId));
    isolatedConnectorPins(device);
    dai::Pipeline pipeline(device);
    auto script = pipeline.create<dai::node::Script>();
    script->setScript(gpioScript(pins, R"(
import time

def setup_when_free(name):
    deadline = time.monotonic() + 5
    while True:
        try:
            return GPIO.setup(name, GPIO.IN)
        except Exception as error:
            if " is held by process " not in str(error) or time.monotonic() > deadline:
                raise
        time.sleep(0.1)

try:
    results = [setup_when_free(det_pin)]
    results += [GPIO.read(det_pin), GPIO.release(det_pin)]
    send("; ".join(str(result) for result in results))
except Exception as error:
    send(str(error))
)"));
    auto out = script->outputs["out"].createOutputQueue();
    pipeline.start();
    auto secondSession = nextText(out);
    REQUIRE_THAT(secondSession, Matches("0; [01]; 0") || Equals(setupRefusal(pins.det, noDriver)) || Equals(setupRefusal(pins.det, detAttached(pins.det))));
}
