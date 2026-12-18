# Configuration for the device side model artifacts.
#
# The models are served by Artifact Keeper and read anonymously:
#   snapshot -> luxonis-rvc4-snapshot-local
#   release  -> luxonis-rvc4-release-local
# See cmake/DepthaiModelsKbDownloader.cmake.

# Maturity level "snapshot" / "release"
set(DEPTHAI_MODELS_KB_MATURITY "snapshot")

# Path under the repository, without a leading slash.
# Layout: luxonis-rvc4-snapshot-local/tof_fusion/<version>/<file>
set(DEPTHAI_MODELS_KB_PATH_PREFIX "tof_fusion")

# Version directory. A new network with the same inputs and outputs needs only a new version and new checksums.
set(DEPTHAI_MODELS_KB_VERSION "FUSV42_QL_DCONLY_VD55G100_ALPHA640_S2")

# ToF-stereo fusion network, XOR'd. Feeds DeviceModelZoo::TOF_NEURAL_FUSION_1280X800.
# It takes the ToF depth and its linear confidence, aligned to the rectified left image at 640x400.
# Its SNPE UDO package (registration and Hexagon library) is not XOR'd: SNPE and the DSP load the files.
# One entry per file: <name>=<sha256>
set(DEPTHAI_MODELS_KB_TOF_FUSION_FILES
    "TOF_NEURAL_FUSION_1280x800.dlc=490ba1a50b66d19d476f357ce438ffeb03dd7d973fa28deaecc5fca473c647af"
    "TOF_NEURAL_FUSION_1024x640.dlc=ab443d61505853d2c0d4f2f2cbe6b2a962d1e7e352bd950246bc95ec760f4454"
    "libUdoR26PackageReg.so=91578e552728a23be41450e50f4f88fec53acb4f4ef98c0e9acfad413891b541"
    "libUdoR26PackageImplDsp.so=6f45bfc9d3cafdf6486c74c781596f6b2a7166da24e179a2b7ec0dbb61d8c701"
)
