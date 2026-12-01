// ToF depth at a preset of modulation frequencies (RVC4).
//
// Presets:
//         MHz                       ratios    range
//   1F    20                        1          7.49 m   the default 1-frequency mode
//   2F    80 / 60                   4:3        7.49 m   the default 2-frequency mode
//   2F200 200 / 20                  10:1       7.49 m
//   DNES  200 / 177.78 / 133.33     9:8:6      6.75 m   the default frequencies of the sensor
//   K1    177.78 / 166.67 / 133.33  16:15:12  13.49 m
//   A3    144.44 / 133.33 / 177.78  13:12:16  13.49 m
//   R13   111.11 / 100 / 144.44     10:9:13   13.49 m
//   P5    119.23 / 107.31 / 155     10:9:13   12.57 m
//   P1    200 / 188.24 / 152.94     17:16:13  12.74 m
//   T2    161.9 / 152.38 / 200      17:16:21  15.74 m
//   K2    177.78 / 133.33 / 80      20:15:9   16.86 m
//   A1    133.33 / 124.44 / 80      15:14:9   16.86 m
//   A2    133.33 / 124.44 / 177.78  15:14:20  16.86 m
//   Q4    121.88 / 112.5 / 150      13:12:16  15.99 m
//   V1    200 / 185.71 / 157.14     14:13:11  10.49 m
//   K5    133.33 / 80 / 60          20:12:9   22.48 m
//   L1    200 / 177.78 / 20         90:80:9   67.45 m
//   L2    200 / 100 / 20            10:5:1     7.49 m
// Instead of a preset you can give 1 to 3 frequencies in MHz separated by commas, e.g. 150,20.
//
// Black: no depth (invalid, or confidence below the threshold). The color map runs from dark blue (near) to dark red
// (the maximum depth: 10 m by default, or the unambiguous range of the frequencies when it is shorter).
// Depth beyond it is set to 0: in a scene that ends within it, such depth is a phase unwrapping error.
// When the sensor of the device runs other frequencies, the device restarts once (~6 s) at the pipeline start.
//
// Usage: tof_modulation_presets [preset or frequencies, default K1] [confidence threshold 0-255, default 40]
//                               [maximum depth in mm, default 10000] [IP or device ID]
// The slider under the image sets the confidence threshold. Press 'q' to quit.
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <opencv2/opencv.hpp>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "depthai/depthai.hpp"

// A 100 Mbit/s link carries ~11 depth frames/s; more fps only queue up and add latency
constexpr float fps = 10.0f;

// Greatest common divisor of two frequencies, with the tolerance of the phase unwrapping of the depth processing
static double floatGcd(double a, double b) {
    const double tolerance = 1e-5 * std::min(a, b) + 1.0;
    while(b > tolerance) {
        const double remainder = std::fmod(a, b);
        a = b;
        b = remainder;
    }
    return a;
}

int main(int argc, char** argv) {
    // Each preset: base frequency in MHz and the integer multiples of it
    const std::map<std::string, std::pair<double, std::vector<double>>> presets = {
        {"1F", {20.0, {1}}},
        {"2F", {20.0, {4, 3}}},
        {"2F200", {20.0, {10, 1}}},
        {"DNES", {200.0 / 9, {9, 8, 6}}},
        {"K1", {100.0 / 9, {16, 15, 12}}},
        {"A3", {100.0 / 9, {13, 12, 16}}},
        {"R13", {100.0 / 9, {10, 9, 13}}},
        {"P5", {155.0 / 13, {10, 9, 13}}},
        {"P1", {200.0 / 17, {17, 16, 13}}},
        {"T2", {200.0 / 21, {17, 16, 21}}},
        {"K2", {80.0 / 9, {20, 15, 9}}},
        {"A1", {80.0 / 9, {15, 14, 9}}},
        {"A2", {80.0 / 9, {15, 14, 20}}},
        {"Q4", {150.0 / 16, {13, 12, 16}}},
        {"V1", {100.0 / 7, {14, 13, 11}}},
        {"K5", {20.0 / 3, {20, 12, 9}}},
        {"L1", {20.0 / 9, {90, 80, 9}}},
        {"L2", {20.0, {10, 5, 1}}},
    };

    std::string preset = argc > 1 ? argv[1] : "K1";
    std::transform(preset.begin(), preset.end(), preset.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    int threshold = argc > 2 ? std::stoi(argv[2]) : 40;

    double baseMHz = 0.0;
    std::vector<double> frequencies;
    const auto found = presets.find(preset);
    if(found != presets.end()) {
        baseMHz = found->second.first;
        for(const auto multiple : found->second.second) frequencies.push_back(baseMHz * multiple);
    } else {
        std::stringstream list(preset);
        std::string item;
        try {
            while(std::getline(list, item, ',')) frequencies.push_back(std::stod(item));
        } catch(const std::exception&) {
            std::cerr << "Unknown preset " << preset << ": use a preset of the list at the top of this file, or frequencies in MHz such as 150,20" << std::endl;
            return 1;
        }
        if(frequencies.empty()) return 1;
        baseMHz = frequencies[0];
        for(size_t i = 1; i < frequencies.size(); ++i) baseMHz = floatGcd(baseMHz, frequencies[i]);
    }
    // DNES asks for no frequencies: the sensor runs its default binary (200 / 177.78 / 133.33 MHz)
    std::vector<float> frequenciesMHz;
    if(preset != "DNES") {
        for(const auto f : frequencies) frequenciesMHz.push_back(static_cast<float>(f));
    }
    const float rangeMm = static_cast<float>(299792458.0 / (2 * baseMHz * 1e6) * 1000);  // Unambiguous range: c / (2 * base frequency)
    const float maxDepthMm = std::min(rangeMm, argc > 3 ? std::stof(argv[3]) : 10000.0f);

    auto device = argc > 4 ? std::make_shared<dai::Device>(dai::DeviceInfo(argv[4])) : std::make_shared<dai::Device>();
    dai::Pipeline pipeline(device);

    auto tof = pipeline.create<dai::node::ToF>()->build(dai::CameraBoardSocket::AUTO, dai::ToFConfig::Profile::MID_RANGE, fps, frequenciesMHz);
    std::cout << preset << ": range " << std::lround(rangeMm) << " mm, maximum depth " << std::lround(maxDepthMm) << " mm, modulation frequencies:";
    const auto inUse = tof->tofBaseNode.getModulationFrequencies();
    if(inUse.empty()) std::cout << " default";
    for(const auto f : inUse) std::cout << " " << f;
    std::cout << " MHz" << std::endl;

    auto depthQueue = tof->depth.createOutputQueue(4, false);
    auto confidenceQueue = tof->confidence.createOutputQueue(4, false);

    const std::string window = "depth " + preset;
    cv::namedWindow(window, cv::WINDOW_NORMAL);
    cv::createTrackbar("confidence", window, nullptr, 255);
    cv::setTrackbarPos("confidence", window, threshold);

    pipeline.start();
    std::map<int64_t, std::shared_ptr<dai::ImgFrame>> confidences;
    while(pipeline.isRunning()) {
        // Pair each depth frame with the confidence frame of the same sequence number
        auto depth = depthQueue->get<dai::ImgFrame>();
        const auto sequenceNum = depth->getSequenceNum();
        for(const auto& c : confidenceQueue->tryGetAll<dai::ImgFrame>()) confidences[c->getSequenceNum()] = c;
        std::shared_ptr<dai::ImgFrame> confidence;
        const auto pending = confidences.find(sequenceNum);
        if(pending != confidences.end()) {
            confidence = pending->second;
        } else {
            confidence = confidenceQueue->get<dai::ImgFrame>();
            if(confidence->getSequenceNum() != sequenceNum) {
                confidences[confidence->getSequenceNum()] = confidence;
                continue;
            }
        }
        confidences.erase(confidences.begin(), confidences.upper_bound(sequenceNum));

        threshold = cv::getTrackbarPos("confidence", window);
        cv::Mat frame = depth->getFrame().clone();
        frame.setTo(0, confidence->getFrame() < threshold);
        frame.setTo(0, frame >= maxDepthMm);

        std::vector<uint16_t> valid;
        for(auto it = frame.begin<uint16_t>(); it != frame.end<uint16_t>(); ++it) {
            if(*it > 0) valid.push_back(*it);
        }
        double median = 0.0;
        if(!valid.empty()) {
            std::nth_element(valid.begin(), valid.begin() + valid.size() / 2, valid.end());
            median = valid[valid.size() / 2];
        }
        double maxDepth = 0.0;
        cv::minMaxLoc(frame, nullptr, &maxDepth);
        std::printf("\rthreshold %3d  valid %5.1f%%  median %6.0f mm  max %6.0f mm   ",
                    threshold,
                    100.0 * static_cast<double>(valid.size()) / static_cast<double>(frame.total()),
                    median,
                    maxDepth);
        std::fflush(stdout);

        cv::imshow(window, dai::utility::colorizeDepthFrame(frame, 100.0f, maxDepthMm, cv::COLORMAP_JET, true));
        if(cv::waitKey(1) == 'q') break;
    }
    std::cout << std::endl;
    return 0;
}
