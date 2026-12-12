#pragma once

#include "depthai/pipeline/node/NeuralNetwork.hpp"

inline dai::node::NeuralNetwork::Model yolov6Nano(dai::Platform platform) {
    if(platform == dai::Platform::RVC2NG) {
        return dai::NNArchive(YOLOV6N_RVC2NG_PATH);
    }
    dai::NNModelDescription model;
    model.model = "yolov6-nano";
    return model;
}
