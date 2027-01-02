#include "depthai/pipeline/node/NeuralNetwork.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <magic_enum/magic_enum.hpp>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "capabilities/ImgFrameCapability.hpp"
#include "common/ModelType.hpp"
#include "depthai/depthai.hpp"
#include "depthai/modelzoo/Zoo.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/host/Replay.hpp"
#include "nn_archive/NNArchive.hpp"
#include "openvino/OpenVINO.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace node {

namespace {
constexpr const char* UDO_ASSET_PREFIX = "__udo/";

void clearModel(AssetManager& assetManager, NeuralNetworkProperties& properties) {
    for(const auto& asset : assetManager.getAll()) {  // By key: the public properties may have been edited
        if(asset->key.rfind(UDO_ASSET_PREFIX, 0) == 0) assetManager.remove(asset->key);
    }
    properties.udoPackages.clear();
    properties.udoLibraryUris.clear();
    assetManager.remove("__blob");
    assetManager.remove("__model");
    properties.blobUri.clear();
    properties.blobSize.reset();
    properties.modelUri.clear();
    properties.deviceModel.reset();
}

void checkRuntimeDependencies(const NNArchive& nnArchive) {
    if(nnArchive.getConfig<nn_archive::v1::Config>().model.runtimeDependencies) {
        DAI_CHECK(nnArchive.getModelType() == model::ModelType::DLC, "NNArchive runtime dependencies require an RVC4 SNPE DLC model");
    }
}
}  // namespace

NeuralNetwork::~NeuralNetwork() = default;

std::shared_ptr<NeuralNetwork> NeuralNetwork::build(Node::Output& input, const NNArchive& nnArchive) {
    setNNArchive(nnArchive);
    input.link(this->input);
    return std::static_pointer_cast<NeuralNetwork>(shared_from_this());
}

std::shared_ptr<NeuralNetwork> NeuralNetwork::build(const std::shared_ptr<Camera>& input,
                                                    const Model& model,
                                                    std::optional<float> fps,
                                                    std::optional<dai::ImgResizeMode> resizeMode) {
    decodeModel(model);
    DAI_CHECK(nnArchive.has_value(), "NeuralNetwork: the model did not set an NNArchive.");
    ImgFrameCapability cap = getFrameCapability(*nnArchive);
    if(fps.has_value()) cap.fps.value = *fps;
    if(resizeMode.has_value()) {
        cap.resizeMode = *resizeMode;
    } else {
        cap.resizeMode = nnArchive->getInputResizeMode().value_or(ImgResizeMode::CROP);
    }
    auto* camInput = input->requestOutput(cap, false);
    DAI_CHECK_V(camInput != nullptr, "Camera does not have output with requested capabilities");
    camInput->link(this->input);
    return std::static_pointer_cast<NeuralNetwork>(shared_from_this());
}

std::shared_ptr<NeuralNetwork> NeuralNetwork::build(const std::shared_ptr<Camera>& input, const Model& model, const ImgFrameCapability& capability) {
    decodeModel(model);
    DAI_CHECK(nnArchive.has_value(), "NeuralNetwork: the model did not set an NNArchive.");
    ImgFrameCapability cap = getFrameCapability(*nnArchive, capability);
    auto* camInput = input->requestOutput(cap, false);
    DAI_CHECK_V(camInput != nullptr, "Camera does not have output with requested capabilities");
    camInput->link(this->input);
    return std::static_pointer_cast<NeuralNetwork>(shared_from_this());
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
std::shared_ptr<NeuralNetwork> NeuralNetwork::build(const std::shared_ptr<ReplayVideo>& input, const Model& model, std::optional<float> fps) {
    decodeModel(model);
    DAI_CHECK(nnArchive.has_value(), "NeuralNetwork: the model did not set an NNArchive.");

    ImgFrameCapability cap;
    if(fps.has_value()) cap.fps.value = *fps;
    cap = getFrameCapability(*nnArchive, cap);
    DAI_CHECK(cap.type.has_value() && cap.size.value.has_value(), "NeuralNetwork: the model input has no frame type or size.");
    const auto outType = *cap.type;
    if(!ReplayVideo::isSupportedOutFrameType(outType)) {
        throw std::runtime_error(std::string("ReplayVideo output type is not supported: ") + std::string(magic_enum::enum_name(outType)));
    }
    input->setOutFrameType(outType);
    if(fps.has_value()) {
        input->setFps(*fps);
    }
    input->setSize(std::get<std::pair<unsigned int, unsigned int>>(*cap.size.value));
    input->out.link(this->input);
    return std::static_pointer_cast<NeuralNetwork>(shared_from_this());
}
#endif

void NeuralNetwork::decodeModel(const Model& model) {
    std::optional<NNArchive> nnArchive;

    if(const auto* s = std::get_if<std::string>(&model)) {
        NNModelDescription description;
        description.model = *s;
        nnArchive = createNNArchive(description);
    } else if(const auto* desc = std::get_if<NNModelDescription>(&model)) {
        NNModelDescription tmpDesc = *desc;
        nnArchive = createNNArchive(tmpDesc);
    } else if(const auto* archive = std::get_if<NNArchive>(&model)) {
        nnArchive = *archive;
    }

    DAI_CHECK_V(nnArchive.has_value(), "Unsupported model type passed to NeuralNetwork::build");
    setNNArchive(*nnArchive);
}

ImgFrameCapability NeuralNetwork::getFrameCapability(const NNArchive& nnArchive, const std::optional<ImgFrameCapability>& expectedCapability) {
    const auto& nnArchiveCfg = nnArchive.getVersionedConfig();

    DAI_CHECK_V(nnArchiveCfg.getVersion() == NNArchiveConfigVersion::V1, "Only V1 configs are supported for NeuralNetwork.build method");
    auto platform = getDevice()->getPlatform();
    auto supportedPlatforms = nnArchive.getSupportedPlatforms();
    bool platformSupported = std::find(supportedPlatforms.begin(), supportedPlatforms.end(), platform) != supportedPlatforms.end();
    DAI_CHECK_V(platformSupported, "Platform not supported by the neural network model");

    const auto& configV1 = nnArchiveCfg.getConfig<nn_archive::v1::Config>();
    DAI_CHECK_V(configV1.model.inputs.size() == 1, "Model has multiple inputs, it has to be linked manually");

    auto inputHeight = nnArchive.getInputHeight();
    auto inputWidth = nnArchive.getInputWidth();
    if(!inputHeight.has_value() || !inputWidth.has_value()) {
        DAI_CHECK_V(false, "Input height and width not specified in the model");
    }

    auto type = ImgFrame::Type::BGR888p;
    auto inputType = configV1.model.inputs[0].preprocessing.daiType;
    if(inputType.has_value()) {
        auto convertedInputType = magic_enum::enum_cast<ImgFrame::Type>(inputType.value());
        DAI_CHECK_V(convertedInputType.has_value(), "Unsupported input type: {}", inputType.value());
        type = convertedInputType.value();
    } else {
        if(platform == Platform::RVC2 || platform == Platform::RVC3) {
            type = ImgFrame::Type::BGR888p;
        } else if(platform == Platform::RVC4) {
            const auto& input = configV1.model.inputs[0];
            const bool hwc = input.layout == "NHWC";
            const bool chw = input.layout == "NCHW";
            const bool oneChannel = input.shape.size() == 4 && ((hwc && input.shape[3] == 1) || (chw && input.shape[1] == 1));
            type = oneChannel ? ImgFrame::Type::GRAY8 : ImgFrame::Type::BGR888i;
        } else {
            DAI_CHECK_V(false, "Unsupported platform");
        }
    }

    auto cap = ImgFrameCapability();
    if(expectedCapability.has_value()) {
        cap = *expectedCapability;
    }
    cap.size.value = std::pair(*inputWidth, *inputHeight);
    cap.type = type;

    return cap;
}

NNArchive NeuralNetwork::createNNArchive(NNModelDescription& modelDesc) {
    if(modelDesc.platform.empty()) {
        DAI_CHECK(getDevice() != nullptr, "Device is not set.");
        modelDesc.platform = getDevice()->getPlatformAsString();
    }
    auto path = getModelFromZoo(modelDesc);
    auto modelType = model::readModelType(path);
    DAI_CHECK(modelType == model::ModelType::NNARCHIVE,
              "Model from zoo is not NNArchive - it needs to be a NNArchive to use build(Camera, NNModelDescription, float) method");
    auto nnArchive = NNArchive(path);
    setNNArchive(nnArchive);
    return nnArchive;
}

std::optional<std::reference_wrapper<const NNArchive>> NeuralNetwork::getNNArchive() const {
    if(nnArchive) return std::cref(*nnArchive);
    return std::nullopt;
}

void NeuralNetwork::setNNArchive(const NNArchive& nnArchive) {
    constexpr int DEFAULT_SUPERBLOB_NUM_SHAVES = 8;
    const NNArchive archive = nnArchive;  // A copy: the argument may be the stored archive, which is replaced only once the model is set
    checkRuntimeDependencies(archive);
    switch(archive.getModelType()) {
        case model::ModelType::BLOB:
            setNNArchiveBlob(archive);
            break;
        case model::ModelType::SUPERBLOB:
            setNNArchiveSuperblob(archive, DEFAULT_SUPERBLOB_NUM_SHAVES);
            break;
        case model::ModelType::OTHER:
        case model::ModelType::DLC:
            setNNArchiveOther(archive);
            break;
        case model::ModelType::NNARCHIVE:
            DAI_CHECK_V(false, "NNArchive inside NNArchive is not supported. %s: %s", __FILE__, __LINE__);
            break;
    }
    this->nnArchive = archive;
}

void NeuralNetwork::setNNArchive(const NNArchive& nnArchive, int numShaves) {
    const NNArchive archive = nnArchive;  // A copy: the argument may be the stored archive, which is replaced only once the model is set
    checkRuntimeDependencies(archive);
    switch(archive.getModelType()) {
        case model::ModelType::SUPERBLOB:
            setNNArchiveSuperblob(archive, numShaves);
            break;
        case model::ModelType::BLOB:
        case model::ModelType::OTHER:
        case model::ModelType::DLC:
            DAI_CHECK_V(false, "NNArchive type is not SUPERBLOB. Use setNNArchive(const NNArchive& nnArchive) instead.");
            break;
        case model::ModelType::NNARCHIVE:
            DAI_CHECK_V(false, "NNArchive inside NNArchive is not supported. %s: %s", __FILE__, __LINE__);
            break;
    }
    this->nnArchive = archive;
}

void NeuralNetwork::setFromModelZoo(NNModelDescription description, bool useCached) {
    if(description.platform.empty()) {
        DAI_CHECK(getDevice() != nullptr, "Device is not set. Use setDevice(...) first.");
        description.platform = getDevice()->getPlatformAsString();
    }
    auto path = getModelFromZoo(description, useCached);
    setModelPath(path);
}

void NeuralNetwork::setNNArchiveBlob(const NNArchive& nnArchive) {
    DAI_CHECK_V(nnArchive.getModelType() == model::ModelType::BLOB, "NNArchive type is not BLOB");
    const auto blob = nnArchive.getBlob();
    DAI_CHECK_V(blob.has_value(), "NNArchive has no blob");
    setBlob(*blob);
}

void NeuralNetwork::setNNArchiveSuperblob(const NNArchive& nnArchive, int numShaves) {
    DAI_CHECK_V(nnArchive.getModelType() == model::ModelType::SUPERBLOB, "NNArchive type is not SUPERBLOB");
    auto superBlob = nnArchive.getSuperBlob();
    DAI_CHECK_V(superBlob.has_value(), "NNArchive has no superblob");
    OpenVINO::Blob blob = superBlob->getBlobWithNumShaves(numShaves);
    setBlob(blob);
}

void NeuralNetwork::setNNArchiveOther(const NNArchive& nnArchive) {
    DAI_CHECK_V(nnArchive.getModelType() == model::ModelType::DLC || nnArchive.getModelType() == model::ModelType::OTHER, "NNArchive type is not DLC or OTHER");
    auto otherModelFormat = nnArchive.getOtherModelFormat();
    DAI_CHECK_V(otherModelFormat.has_value(), "Expected model format for DLC/OTHER type");
    const auto& dependencies = nnArchive.getConfig<nn_archive::v1::Config>().model.runtimeDependencies;
    DAI_CHECK(!dependencies || !device || device->getPlatform() == Platform::RVC4, "NNArchive runtime dependencies require RVC4");

    std::vector<NeuralNetworkProperties::UDOPackage> packages;
    std::set<std::string> paths;
    std::map<std::string, std::string> libraryNames;
    const auto& libraries = nnArchive.getRuntimeLibraries();
    const auto addLibrary = [&](const std::string& path) {
        paths.insert(path);
        const auto name = path.substr(path.rfind('/') + 1);  // Not std::filesystem: it would re-encode the POSIX path on Windows
        const auto existing = libraryNames.emplace(name, path).first;
        DAI_CHECK_V(existing->second == path || libraries.at(existing->second) == libraries.at(path),
                    "Conflicting NNArchive UDO libraries {} and {}: the device needs distinct file names for different libraries",
                    existing->second,
                    path);
    };
    if(dependencies) {
        for(const auto& package : dependencies->snpeUdo) {
            NeuralNetworkProperties::UDOPackage udoPackage{package.registration, {}};
            for(const auto& implementation : package.implementations) {
                std::string runtime = implementation.runtime;
                std::transform(runtime.begin(), runtime.end(), runtime.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                if(runtime == "dsp") udoPackage.dspImplementations.push_back(implementation.path);  // The device runs UDOs on the DSP only
            }
            DAI_CHECK_V(
                !udoPackage.dspImplementations.empty(), "NNArchive UDO package {} has no implementation for the SNPE DSP runtime", package.registration);
            addLibrary(udoPackage.registration);
            for(const auto& path : udoPackage.dspImplementations) addLibrary(path);
            packages.push_back(std::move(udoPackage));
        }
    }

    setOtherModelFormat(std::move(*otherModelFormat));
    for(const auto& path : paths) {
        const auto asset = assetManager.set(UDO_ASSET_PREFIX + path, libraries.at(path));
        properties.udoLibraryUris.emplace(path, asset->getRelativeUri());
    }
    properties.udoPackages = std::move(packages);
}

void NeuralNetwork::setBlobPath(const std::filesystem::path& path) {
    setBlob(OpenVINO::Blob(path));
}

void NeuralNetwork::setBlob(const std::filesystem::path& path) {
    setBlobPath(path);
}

void NeuralNetwork::setBlob(OpenVINO::Blob blob) {
    if(device) {
        if(blob.device == OpenVINO::Device::VPUX && device->getPlatform() != Platform::RVC3) {
            throw std::runtime_error(fmt::format("Loaded model is for RVC3, but the device is {}", device->getPlatformAsString()));
        }
        if(blob.device == OpenVINO::Device::VPU && device->getPlatform() != Platform::RVC2) {
            throw std::runtime_error(fmt::format("Loaded model is for RVC2, but the device is {}", device->getPlatformAsString()));
        }
    }
    clearModel(assetManager, properties);
    auto asset = assetManager.set("__blob", std::move(blob.data));
    properties.blobUri = asset->getRelativeUri();
    properties.blobSize = static_cast<uint32_t>(asset->getSize());
    properties.modelSource = Properties::ModelSource::BLOB;
}

void NeuralNetwork::setOtherModelFormat(std::vector<uint8_t> otherModel) {
    clearModel(assetManager, properties);
    auto asset = assetManager.set("__model", std::move(otherModel));
    properties.modelUri = asset->getRelativeUri();
    properties.modelSource = Properties::ModelSource::CUSTOM_MODEL;
}

void NeuralNetwork::setOtherModelFormat(const std::filesystem::path& path) {
    std::error_code error;  // Checked before clearModel(); a directory also opens as a stream on POSIX
    DAI_CHECK_V(std::filesystem::is_regular_file(path, error) && std::ifstream(path, std::ios::binary).is_open(),
                "Cannot load model, file at path {} doesn't exist or is not a readable file.",
                path);
    clearModel(assetManager, properties);
    auto modelAsset = assetManager.setLazy("__model", path);
    properties.modelUri = modelAsset->getRelativeUri();
    properties.modelSource = Properties::ModelSource::CUSTOM_MODEL;
}

void NeuralNetwork::setModelPath(const std::filesystem::path& modelPath) {
    switch(model::readModelType(modelPath)) {
        case model::ModelType::BLOB:
            setBlob(OpenVINO::Blob(modelPath));
            break;
        case model::ModelType::SUPERBLOB:
            setBlob(OpenVINO::SuperBlob(modelPath).getBlobWithNumShaves(8));
            break;
        case model::ModelType::NNARCHIVE:
            setNNArchive(NNArchive(modelPath));
            break;
        case model::ModelType::DLC:
        case model::ModelType::OTHER:
            setOtherModelFormat(modelPath);
            break;
    }
}

void NeuralNetwork::setNumPoolFrames(int numFrames) {
    properties.numFrames = numFrames;
}

void NeuralNetwork::setNumInferenceThreads(int numThreads) {
    properties.numThreads = numThreads;
}

void NeuralNetwork::setNumNCEPerInferenceThread(int numNCEPerThread) {
    properties.numNCEPerThread = numNCEPerThread;
}

void NeuralNetwork::setNumShavesPerInferenceThread(int numShavesPerThread) {
    properties.numShavesPerThread = numShavesPerThread;
}

void NeuralNetwork::setBackend(const std::string& backend) {
    properties.backend = backend;
}

void NeuralNetwork::setBackendProperties(const std::map<std::string, std::string>& props) {
    properties.backendProperties = props;
}

int NeuralNetwork::getNumInferenceThreads() const {
    return properties.numThreads;
}

void NeuralNetwork::setModelFromDeviceZoo(DeviceModelZoo model) {
    clearModel(assetManager, properties);
    properties.deviceModel = model;
}

}  // namespace node
}  // namespace dai
