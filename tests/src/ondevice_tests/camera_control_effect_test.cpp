#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <vector>

#include "../helpers/law_test.hpp"

namespace {
using Control = dai::CameraControl;
using Set = std::function<void(Control&)>;

struct Look {
    double light = 0, contrast = 0, detail = 0, colour = 0, warmth = 0;
};

Look lookOf(dai::ImgFrame& frame) {
    const int width = static_cast<int>(frame.getWidth()), height = static_cast<int>(frame.getHeight()), stride = static_cast<int>(frame.getStride());
    auto data = frame.getData();
    const cv::Mat y(height, width, CV_8UC1, data.data(), stride), uv(height / 2, width / 2, CV_8UC2, data.data() + frame.getPlaneStride(0), stride);
    cv::Scalar light, contrast;
    cv::meanStdDev(y, light, contrast);
    cv::Mat steps, tint;
    cv::absdiff(y.colRange(1, width), y.colRange(0, width - 1), steps);
    cv::absdiff(uv, cv::Scalar(128, 128), tint);
    const auto colour = cv::mean(tint), hue = cv::mean(uv);
    return {light[0], contrast[0], cv::mean(steps)[0], colour[0] + colour[1], hue[1] - hue[0]};
}

struct Exposure {
    int time, sensitivity;
    double light() const {
        return static_cast<double>(time) * sensitivity;
    }
    bool operator==(const Exposure& other) const {
        return time == other.time && sensitivity == other.sensitivity;
    }
};

Exposure exposureOf(const dai::ImgFrame& frame) {
    return {static_cast<int>(frame.getExposureTime().count()), frame.getSensitivity()};
}

bool has(const dai::ImgFrame& frame, const Exposure& wanted) {
    const auto real = exposureOf(frame);
    return std::abs(real.time - wanted.time) <= 1 + wanted.time / 100 && std::abs(real.sensitivity - wanted.sensitivity) <= 1 + wanted.sensitivity / 100;
}

bool isAt(const dai::ImgFrame& frame, float lensPosition) {
    return std::abs(frame.getLensPositionRaw() - lensPosition) < 0.001;
}

Set manual(const Exposure& exposure) {
    return [exposure](Control& c) { c.setManualExposure(static_cast<uint32_t>(exposure.time), static_cast<uint32_t>(exposure.sensitivity)); };
}

struct Eye {
    dai::Pipeline& pipeline;
    std::shared_ptr<dai::node::Camera> camera = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    std::shared_ptr<dai::MessageQueue> pictures =
        camera->requestOutput({640, 400}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30)->createOutputQueue(60, true);
    std::shared_ptr<dai::InputQueue> controls = camera->inputControl.createInputQueue();
    const bool isRvc2 = pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2;

    std::shared_ptr<dai::ImgFrame> picture() {
        bool late = false;
        auto frame = pictures->get<dai::ImgFrame>(std::chrono::seconds(10), late);
        REQUIRE_FALSE(late);
        REQUIRE(frame != nullptr);
        return frame;
    }
    void skip(int count) {
        for(int i = 0; i < count; ++i) picture();
    }
    void send(const Set& set, bool keepPictures = false) {
        auto control = std::make_shared<Control>();
        set(*control);
        if(!keepPictures) pictures->tryGetAll();
        controls->send(control);
    }
    template <typename Condition>
    bool shows(Condition condition, int limit = 240) {
        for(int i = 0; i < limit; ++i) {
            if(condition(*picture())) return true;
        }
        return false;
    }
    template <typename Condition>
    bool becomes(const Set& set, Condition condition) {
        send(set);
        return shows(condition);
    }
    template <typename Condition>
    bool holds(Condition condition, int count = 10) {
        for(int i = 0; i < count; ++i) {
            if(!condition(*picture())) return false;
        }
        return true;
    }
    bool exposes(const Exposure& exposure) {
        return becomes(manual(exposure), [&](const dai::ImgFrame& frame) { return has(frame, exposure); });
    }
    Exposure steadyExposure(double tolerance) {
        skip(15);
        std::vector<Exposure> last;
        for(int i = 0; i < 150; ++i) {
            last.push_back(exposureOf(*picture()));
            if(last.size() < 10) continue;
            const auto [least, most] =
                std::minmax_element(last.end() - 10, last.end(), [](const Exposure& a, const Exposure& b) { return a.light() < b.light(); });
            if(most->light() <= tolerance * least->light()) return last.back();
        }
        WARN("The automatic exposure did not become steady: " << last.back().time << " us, ISO " << last.back().sensitivity);
        return last.back();
    }
    Look look() {
        Look mean;
        constexpr int count = 3;
        for(int i = 0; i < count; ++i) {
            const auto one = lookOf(*picture());
            for(auto part : {&Look::light, &Look::contrast, &Look::detail, &Look::colour, &Look::warmth}) mean.*part += one.*part / count;
        }
        return mean;
    }
};

void firstControl(Eye& eye, bool autofocus) {
    const auto isExposed = [](const dai::ImgFrame& frame) { return has(frame, {7000, 300}); };
    const auto isWhite = [](const dai::ImgFrame& frame) { return std::abs(frame.getColorTemperature() - 6000) <= 60; };
    const auto isGray = [](dai::ImgFrame& frame) { return lookOf(frame).colour < 0.5; };
    const auto isFocused = [=](const dai::ImgFrame& frame) { return !autofocus || isAt(frame, 0.643F); };
    const auto first = eye.picture();
    CAPTURE(first->getSequenceNum(), exposureOf(*first).time, exposureOf(*first).sensitivity, first->getColorTemperature(), lookOf(*first).colour);
    CHECK(isExposed(*first));
    CHECK((isWhite(*first) || (eye.isRvc2 && eye.shows(isWhite, 5))));
    CHECK((isGray(*first) || (eye.isRvc2 && eye.shows(isGray, 15))));
    CHECK(eye.shows(isFocused));
    CHECK(eye.holds([&](dai::ImgFrame& frame) { return isExposed(frame) && isWhite(frame) && isGray(frame) && isFocused(frame); }, 20));
    eye.send([=](Control& c) {
        c.setSaturation(0);
        if(autofocus) c.setManualFocus(100);
    });
}

void focus(Eye& eye) {
    CHECK(eye.picture()->getLensPosition() == 100);
    eye.send([](Control& c) { c.setAutoFocusMode(Control::AutoFocusMode::CONTINUOUS_VIDEO); });
    eye.skip(15);
    for(const float position : {0.5F, 0.8F, 1.0F, 0.733F, 0.444F, 0.2101F, 0.0F}) {
        CAPTURE(position);
        CHECK(eye.becomes([=](Control& c) { c.setManualFocusRaw(position); }, [=](const dai::ImgFrame& frame) { return isAt(frame, position); }));
        if(position == 0.5F) eye.skip(20);
        CHECK(isAt(*eye.picture(), position));
    }
    CHECK(eye.becomes([](Control& c) { c.setManualFocus(100); }, [](const dai::ImgFrame& frame) { return frame.getLensPosition() == 100; }));
    eye.skip(20);
    CHECK(eye.picture()->getLensPosition() == 100);
}

void manualExposure(Eye& eye) {
    Rand r(0);
    for(int i = 0; i < 4; ++i) {
        const Exposure setting{r.integer(100, 30000), r.integer(100, 1600)};
        CAPTURE(setting.time, setting.sensitivity);
        CHECK(eye.exposes(setting));
    }
    std::vector<Exposure> sent;
    for(int i = 1; i <= 6; ++i) sent.push_back({2000 * i, 200 * i});
    REQUIRE(eye.exposes(sent.front()));
    auto number = eye.picture()->getSequenceNum();
    std::for_each(sent.begin() + 1, sent.end(), [&](const auto& one) { eye.send(manual(one), true); });
    auto now = sent.begin();
    for(int i = 0; i < 90 && now != sent.end() - 1; ++i) {
        const auto frame = eye.picture();
        const auto next = std::find_if(now, sent.end(), [&](const auto& one) { return has(*frame, one); });
        CAPTURE(number, frame->getSequenceNum(), now - sent.begin(), next - sent.begin(), exposureOf(*frame).time, exposureOf(*frame).sensitivity);
        REQUIRE(next != sent.end());
        if(eye.isRvc2) REQUIRE(next - now <= frame->getSequenceNum() - number);
        now = next;
        number = frame->getSequenceNum();
    }
    CHECK(now == sent.end() - 1);
    CHECK(eye.holds([&](const dai::ImgFrame& frame) { return has(frame, sent.back()); }));
}

void lightOfTheSensor(Eye& eye, const Exposure& usual) {
    const int sensitivity = std::clamp(static_cast<int>(usual.light() / 10000), 200, 1600);
    const int time = std::min(10000, static_cast<int>(usual.light() / sensitivity));
    CAPTURE(time, sensitivity);
    REQUIRE(eye.exposes({time, sensitivity}));
    const double light = eye.look().light;
    REQUIRE(eye.exposes({2 * time, sensitivity / 2}));
    CHECK_THAT(eye.look().light, WithinAbs(light, 3 + (eye.isRvc2 ? 0.05 : 0.35) * light));
    REQUIRE(eye.exposes({2 * time, sensitivity}));
    CHECK(eye.look().light > 1.1 * light);
}

void looks(Eye& eye, bool contrast) {
    struct Knob {
        const char* name;
        Control& (Control::*set)(int);
        int usual, less;
        std::optional<int> more;
        double Look::*effect;
    };
    std::vector<Knob> knobs{{"saturation", &Control::setSaturation, 0, -10, 10, &Look::colour},
                            {"sharpness", &Control::setSharpness, 2, 0, 4, &Look::detail},
                            {"luma denoise", &Control::setLumaDenoise, 0, 4, {}, &Look::detail}};
    if(contrast) knobs.push_back({"contrast", &Control::setContrast, 0, -8, 8, &Look::contrast});
    if(eye.isRvc2) knobs.push_back({"brightness", &Control::setBrightness, 0, -4, 4, &Look::light});
    for(const auto& knob : knobs) {
        const auto turnedTo = [&](int value) { return [&knob, value](Control& c) { (c.*knob.set)(value); }; };
        eye.send(turnedTo(knob.usual));
        eye.skip(15);
        const double usual = eye.look().*knob.effect;
        CAPTURE(knob.name, usual);
        if(usual < 0.2) {
            WARN("The scene is too even for the control " << knob.name << ": " << usual);
            continue;
        }
        CHECK(eye.becomes(turnedTo(knob.less), [&](dai::ImgFrame& frame) { return lookOf(frame).*knob.effect < 0.93 * usual; }));
        if(knob.more) CHECK(eye.becomes(turnedTo(*knob.more), [&](dai::ImgFrame& frame) { return lookOf(frame).*knob.effect > 1.05 * usual; }));
        CHECK(eye.becomes(turnedTo(knob.usual), [&](dai::ImgFrame& frame) { return std::abs(lookOf(frame).*knob.effect - usual) < 0.05 * usual; }));
    }
}

void effects(Eye& eye) {
    const auto usual = eye.look();
    CAPTURE(usual.light, usual.colour);
    CHECK(eye.becomes([](Control& c) { c.setEffectMode(Control::EffectMode::MONO); }, [](dai::ImgFrame& frame) { return lookOf(frame).colour < 0.5; }));
    CHECK(
        eye.becomes([](Control& c) { c.setEffectMode(Control::EffectMode::NEGATIVE); },
                    [&](dai::ImgFrame& frame) { return std::abs(lookOf(frame).light + usual.light - 255) < 13 && lookOf(frame).colour > 0.5 * usual.colour; }));
    CHECK(eye.becomes([](Control& c) { c.setEffectMode(Control::EffectMode::OFF); },
                      [&](dai::ImgFrame& frame) { return std::abs(lookOf(frame).light - usual.light) < 0.05 * usual.light; }));
}

void whiteBalance(Eye& eye, bool enoughLight) {
    double last = -255;
    for(const int kelvin : {2700, 4500, 7000}) {
        CAPTURE(kelvin, last);
        REQUIRE(eye.becomes([=](Control& c) { c.setManualWhiteBalance(kelvin); },
                            [=](const dai::ImgFrame& frame) { return std::abs(frame.getColorTemperature() - kelvin) <= kelvin / 100; }));
        const double warmth = eye.look().warmth;
        if(enoughLight) CHECK(warmth > last + 1);
        last = warmth;
    }
}

bool isInStepsOf(double halfPeriod, const Exposure& exposure) {
    const double steps = exposure.time / halfPeriod;
    return steps > 0.99 ? std::abs(steps - std::round(steps)) <= 0.01 * steps : exposure.sensitivity < 110;
}

void mains(Eye& eye) {
    const auto exposureWith = [&](Control::AntiBandingMode mode) {
        eye.send([=](Control& c) { c.setAutoExposureEnable().setAntiBandingMode(mode); });
        return eye.steadyExposure(1.25);
    };
    const auto at60Hz = exposureWith(Control::AntiBandingMode::MAINS_60_HZ);
    const auto at50Hz = exposureWith(Control::AntiBandingMode::MAINS_50_HZ);
    CAPTURE(at60Hz.time, at60Hz.sensitivity, at50Hz.time, at50Hz.sensitivity);
    if(eye.isRvc2) CHECK(isInStepsOf(1e6 / 120, at60Hz));
    CHECK(isInStepsOf(1e6 / 100, at50Hz));
    if(at50Hz.time > 9900) {
        CHECK(std::abs(at60Hz.time - at50Hz.time) > at50Hz.time / 100);
    } else {
        WARN("The scene is too bright for a change of the exposure time between 60 Hz and 50 Hz: " << at50Hz.time);
    }
}

void compensation(Eye& eye) {
    const double light = eye.look().light;
    CAPTURE(light);
    CHECK(eye.becomes([](Control& c) { c.setAutoExposureCompensation(-9); }, [&](dai::ImgFrame& frame) { return lookOf(frame).light < 0.8 * light; }));
    CHECK(eye.becomes([](Control& c) { c.setAutoExposureCompensation(9); }, [&](dai::ImgFrame& frame) { return lookOf(frame).light > 1.2 * light; }));
    eye.send([](Control& c) { c.setAutoExposureCompensation(0); });
    eye.skip(15);
}

void limits(Eye& eye) {
    for(const int limit : {5000, 1000}) {
        const int before = exposureOf(*eye.picture()).time;
        CAPTURE(limit, before);
        if(before <= limit) {
            WARN("The scene is too bright for the exposure limit " << limit << ": " << before);
            continue;
        }
        const auto isAtLimit = [=](const dai::ImgFrame& frame) {
            const int time = exposureOf(frame).time;
            return time <= limit + limit / 100 && time > 0.8 * limit;
        };
        CHECK(eye.becomes([=](Control& c) { c.setAutoExposureLimit(static_cast<uint32_t>(limit)); }, isAtLimit));
        CHECK(eye.holds(isAtLimit));
    }
    if(!eye.isRvc2) {
        const auto isWithin = [](const dai::ImgFrame& frame) { return exposureOf(frame).sensitivity <= 202; };
        if(eye.shows([&](const dai::ImgFrame& frame) { return !isWithin(frame); }, 60)) {
            CHECK(eye.becomes([](Control& c) { c.setAutoExposureMaxISO(200); }, isWithin));
            CHECK(eye.holds(isWithin));
        } else {
            WARN("The scene is too bright for the sensitivity limit");
        }
        eye.send([](Control& c) { c.setAutoExposureMaxISO(1600); });
    }
    eye.send([](Control& c) { c.setAutoExposureLimit(33000); });
}

void exposureRegionAndLock(Eye& eye) {
    eye.steadyExposure(1.25);
    auto frame = eye.picture();
    auto data = frame->getData();
    const cv::Mat y(static_cast<int>(frame->getHeight()), static_cast<int>(frame->getWidth()), CV_8UC1, data.data(), frame->getStride());
    cv::Mat light, tiles;
    y.convertTo(light, CV_32F, 1.0 / 255);
    cv::pow(light, 2.2, light);
    cv::resize(light, tiles, {4, 4}, 0, 0, cv::INTER_AREA);
    std::vector<cv::Point> byLight;
    for(int i = 0; i < 16; ++i) byLight.emplace_back(i % 4, i / 4);
    std::sort(byLight.begin(), byLight.end(), [&](cv::Point a, cv::Point b) { return tiles.at<float>(a) < tiles.at<float>(b); });
    const auto bright = byLight.back();
    const float darkest = tiles.at<float>(byLight.front()), brightest = tiles.at<float>(bright);
    const auto meter = [&](cv::Point tile) {
        return [&frame, tile](Control& c) {
            c.setAutoExposureRegion(dai::Rect(static_cast<float>(tile.x) / 4, static_cast<float>(tile.y) / 4, 0.25F, 0.25F, true), frame->getTransformation());
        };
    };
    eye.send(meter(bright));
    const double onBright = eye.steadyExposure(1.25).light();
    CAPTURE(darkest, brightest, onBright);
    if(darkest > 0.08F || brightest < 7 * darkest || onBright > 0.4 * 33000 * 1600) {
        WARN("The scene is too dark or too even for the exposure region and the lock: brightest " << brightest << ", darkest " << darkest << ", exposure "
                                                                                                  << onBright);
        return;
    }
    CHECK(std::any_of(byLight.begin(), byLight.begin() + 3, [&](cv::Point dark) {
        eye.send(meter(dark));
        return eye.shows([&](const dai::ImgFrame& one) { return exposureOf(one).light() > 1.3 * onBright; }, 100);
    }));
    eye.steadyExposure(1.25);
    eye.send([](Control& c) { c.setAutoExposureLock(true); });
    const auto locked = eye.steadyExposure(1);
    CAPTURE(locked.time, locked.sensitivity);
    eye.send(meter(bright));
    CHECK(eye.holds([&](const dai::ImgFrame& one) { return exposureOf(one) == locked; }, 100));
    CHECK(eye.becomes(
        [&](Control& c) {
            c.setAutoExposureLock(false);
            meter(bright)(c);
        },
        [&](const dai::ImgFrame& one) { return exposureOf(one).light() < 0.8 * locked.light(); }));
}
}  // namespace

TEST_CASE("Camera controls change the pictures as their names say") {
    dai::Pipeline pipeline;
    const auto cameras = pipeline.getDefaultDevice()->getConnectedCameraFeatures();
    const auto color = std::find_if(cameras.begin(), cameras.end(), [](const auto& one) {
        return one.socket == dai::CameraBoardSocket::CAM_A
               && std::find(one.supportedTypes.begin(), one.supportedTypes.end(), dai::CameraSensorType::COLOR) != one.supportedTypes.end();
    });
    if(color == cameras.end()) SKIP("The test needs a color camera on CAM_A");
    Eye eye{pipeline};
    auto& first = eye.camera->initialControl;
    first.setManualExposure(7000, 300).setManualWhiteBalance(6000).setSaturation(-10).setAutoFocusMode(Control::AutoFocusMode::OFF);
    if(color->hasAutofocus) first.setManualFocusRaw(0.643F);
    pipeline.start();
    firstControl(eye, color->hasAutofocus);
    manualExposure(eye);

    eye.send([](Control& c) { c.setAutoExposureEnable(); });
    auto usual = eye.steadyExposure(1.25);
    usual.sensitivity = std::clamp(usual.sensitivity, 100, 1600);
    REQUIRE(eye.exposes(usual));
    const double light = eye.look().light;
    const bool enoughLight = light > 25;
    if(!enoughLight) WARN("The scene is too dark for the checks of the picture: light " << light);
    if(enoughLight) {
        lightOfTheSensor(eye, usual);
        if(eye.isRvc2 && light > 60) usual.time /= 3;
        REQUIRE(eye.exposes(usual));
        looks(eye, eye.isRvc2 || light > 90);
        if(eye.isRvc2) effects(eye);
    }
    whiteBalance(eye, enoughLight);

    mains(eye);
    if(enoughLight) compensation(eye);
    limits(eye);
    exposureRegionAndLock(eye);
    if(color->hasAutofocus) focus(eye);
}
