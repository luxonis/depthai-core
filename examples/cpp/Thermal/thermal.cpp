/*
    Thermal camera example.
    Shows the color output of a thermal sensor, with keys for the settings that the device's sensor has:
    Seek Eagle on RVC4, Tiny1-C on RVC2.
*/
#include <algorithm>
#include <array>
#include <iostream>
#include <opencv2/opencv.hpp>

#include "depthai/depthai.hpp"
#include "depthai/pipeline/InputQueue.hpp"
#include "depthai/pipeline/datatype/ThermalConfig.hpp"

constexpr int THERMAL_IMAGE_BRIGHTNESS_STEP = 10;

using Palette = dai::ThermalConfig::ThermalColorPalette;
using AgcMode = dai::ThermalConfig::ThermalAGCMode;
using LockMode = dai::ThermalConfig::ThermalLinearAGCLockMode;
const std::array<const char*, 9> PALETTE_NAMES = {"WHITE_HOT", "BLACK_HOT", "SPECTRA", "PRISM", "TYRIAN", "IRON", "AMBER", "HI", "GREEN"};
const std::array<const char*, 3> AGC_MODE_NAMES = {"LINEAR", "HISTEQ", "LEGACY_HISTEQ"};

int main() {
    dai::Pipeline pipeline(true);
    auto thermal = pipeline.create<dai::node::Thermal>();
    auto thermalImgOut = thermal->color.createOutputQueue();
    auto thermalConfIn = thermal->inputConfig.createInputQueue();
    auto thermalConf = std::make_shared<dai::ThermalConfig>();

    pipeline.start();
    // Keys only for the settings that the device's thermal sensor has: Seek Eagle on RVC4, Tiny1-C on RVC2
    const bool rvc4 = pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC4;
    if(rvc4) {
        std::cout << "Keys: p palette, g AGC mode, l fixed 20-40 deg C span, f shutter now, a auto shutter, q quit" << std::endl;
    } else {
        std::cout << "Keys: a auto shutter, s manual shutter, n/m brightness, q quit" << std::endl;
    }
    const char* WINDOW_NAME = "thermal";
    cv::namedWindow(WINDOW_NAME, cv::WINDOW_NORMAL);
    bool initialRescaleDone = false;
    while(true) {
        auto thermalImg = thermalImgOut->get<dai::ImgFrame>();
        if(!initialRescaleDone) {
            cv::resizeWindow(WINDOW_NAME, static_cast<int>(thermalImg->getWidth()), static_cast<int>(thermalImg->getHeight()));
            initialRescaleDone = true;
        }
        cv::imshow(WINDOW_NAME, thermalImg->getCvFrame());
        const int key = cv::waitKey(1);
        bool changed = false;
        auto& image = thermalConf->imageParams;
        auto& ffc = thermalConf->ffcParams;
        auto& agc = thermalConf->agcParams;
        if(key == 'q') {
            break;
        } else if(key == 'n' && !rvc4) {
            const int level = image.brightnessLevel.value_or(THERMAL_IMAGE_BRIGHTNESS_STEP);
            image.brightnessLevel = static_cast<uint8_t>(std::max(level - THERMAL_IMAGE_BRIGHTNESS_STEP, 0));
            std::cout << "Set image brightness level to " << static_cast<int>(*image.brightnessLevel) << std::endl;
            changed = true;
        } else if(key == 'm' && !rvc4) {
            const int level = image.brightnessLevel.value_or(0);
            image.brightnessLevel = static_cast<uint8_t>(std::min(level + THERMAL_IMAGE_BRIGHTNESS_STEP, 255));
            std::cout << "Set image brightness level to " << static_cast<int>(*image.brightnessLevel) << std::endl;
            changed = true;
        } else if(key == 'a') {
            ffc.autoFFC = !ffc.autoFFC.value_or(true);
            std::cout << "Set auto shutter to " << (*ffc.autoFFC ? "on." : "off.") << std::endl;
            changed = true;
        } else if(key == 's' && !rvc4) {
            ffc.closeManualShutter = !ffc.closeManualShutter.value_or(false);
            std::cout << (*ffc.closeManualShutter ? "Closing" : "Opening") << " manual shutter." << std::endl;
            changed = true;
        } else if(key == 'p' && rvc4) {
            const auto palette = static_cast<size_t>(image.colorPalette.value_or(Palette::WHITE_HOT));  // WHITE_HOT at start
            image.colorPalette = static_cast<Palette>((palette + 1) % PALETTE_NAMES.size());
            std::cout << "Set color palette to " << PALETTE_NAMES[static_cast<size_t>(*image.colorPalette)] << std::endl;
            changed = true;
        } else if(key == 'g' && rvc4) {
            agc.mode = static_cast<AgcMode>(agc.mode ? (static_cast<size_t>(*agc.mode) + 1) % AGC_MODE_NAMES.size() : 0);
            std::cout << "Set AGC mode to " << AGC_MODE_NAMES[static_cast<size_t>(*agc.mode)] << std::endl;
            changed = true;
        } else if(key == 'l' && rvc4) {
            // The same temperature gets the same color in every frame: 20 deg C and colder darkest, 40 deg C and hotter brightest
            const bool fixed = agc.linearLockMode != LockMode::MANUAL;
            agc.mode = AgcMode::LINEAR;
            if(fixed) {
                agc.linearLockMode = LockMode::MANUAL;
                agc.linearMin = 20.0f;
                agc.linearMax = 40.0f;
            } else {
                agc.linearLockMode = LockMode::AUTO;
            }
            std::cout << "Set linear AGC to " << (fixed ? "20-40 deg C." : "the scene's range.") << std::endl;
            changed = true;
        } else if(key == 'f' && rvc4) {
            // One shutter cycle; sent on its own, so later configs don't repeat it
            auto trigger = std::make_shared<dai::ThermalConfig>();
            trigger->ffcParams.triggerFFC = true;
            thermalConfIn->send(trigger);
            std::cout << "Shutter (flat field correction) triggered." << std::endl;
        }
        if(changed) {
            thermalConfIn->send(thermalConf);
        }
    }
    return 0;
}
