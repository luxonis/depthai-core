#include <catch2/catch_all.hpp>
#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

#include "utility/LensHealth.hpp"

using dai::utility::LensHealth;
using dai::utility::LensHealthCheck;

namespace {

constexpr std::size_t WIDTH = 640, HEIGHT = 400;

/// A still view of many sharp edged patches
std::vector<std::uint8_t> makeScene() {
    std::mt19937 rng(7);
    std::vector<std::uint8_t> scene(WIDTH * HEIGHT, 120);
    for(int i = 0; i < 400; ++i) {
        const std::size_t x0 = rng() % WIDTH, y0 = rng() % HEIGHT, w = 8 + rng() % 60, h = 8 + rng() % 60;
        const auto value = static_cast<std::uint8_t>(40 + rng() % 180);
        for(std::size_t y = y0; y < std::min(HEIGHT, y0 + h); ++y) {
            for(std::size_t x = x0; x < std::min(WIDTH, x0 + w); ++x) scene[y * WIDTH + x] = value;
        }
    }
    return scene;
}

/// Two passes of a 5 x 5 box blur: about a 2 pixel blur
std::vector<std::uint8_t> blur(std::vector<std::uint8_t> image) {
    for(int pass = 0; pass < 2; ++pass) {
        const auto source = image;
        for(std::size_t y = 2; y + 2 < HEIGHT; ++y) {
            for(std::size_t x = 2; x + 2 < WIDTH; ++x) {
                unsigned sum = 0;
                for(std::size_t dy = 0; dy < 5; ++dy) {
                    for(std::size_t dx = 0; dx < 5; ++dx) sum += source[(y + dy - 2) * WIDTH + x + dx - 2];
                }
                image[y * WIDTH + x] = static_cast<std::uint8_t>(sum / 25);
            }
        }
    }
    return image;
}

class Camera {
   public:
    LensHealth show(const std::vector<std::uint8_t>& view, int seconds, int scale = 1, float exposure = 1.0f, bool othersSteady = false) {
        LensHealth result = LensHealth::LEARNING;
        for(int i = 0; i < seconds; ++i) {
            for(std::size_t p = 0; p < view.size(); ++p)
                frame[p] = static_cast<std::uint8_t>(std::clamp(view[p] / scale + static_cast<int>(rng() % 5) - 2, 0, 255));
            result = check.add(frame.data(), WIDTH, HEIGHT, WIDTH, exposure, othersSteady);
            warned = warned || result == LensHealth::COVERED || result == LensHealth::PARTLY_COVERED || result == LensHealth::BLURRY;
        }
        return result;
    }
    bool warned = false;

   private:
    LensHealthCheck check;
    std::mt19937 rng{1};
    std::vector<std::uint8_t> frame = std::vector<std::uint8_t>(WIDTH * HEIGHT);
};

}  // namespace

TEST_CASE("The lens check learns the view first and stays quiet while it does not change") {
    const auto scene = makeScene();
    Camera camera;
    CHECK(camera.show(scene, 119) == LensHealth::LEARNING);
    CHECK(camera.show(scene, 240) == LensHealth::GOOD);
    CHECK_FALSE(camera.warned);
}

TEST_CASE("A covered lens is reported within 30 seconds and cleared after the cover is gone") {
    const auto scene = makeScene();
    Camera camera;
    camera.show(scene, 150);
    CHECK(camera.show(std::vector<std::uint8_t>(WIDTH * HEIGHT, 0), 30) == LensHealth::COVERED);
    CHECK(camera.show(scene, 60) == LensHealth::GOOD);
}

TEST_CASE("A blurry lens is reported within 60 seconds") {
    const auto scene = makeScene();
    Camera camera;
    camera.show(scene, 150);
    CHECK(camera.show(blur(scene), 60) == LensHealth::BLURRY);
}

TEST_CASE("A dark view is not judged") {
    const auto scene = makeScene();
    Camera camera;
    camera.show(scene, 150);
    CHECK(camera.show(scene, 30, 8) == LensHealth::DARK);
    CHECK_FALSE(camera.warned);
}

TEST_CASE("A lens taped over is reported when another camera shows the lights stayed on") {
    const auto scene = makeScene();
    const std::vector<std::uint8_t> tape(WIDTH * HEIGHT, 10);
    Camera taped;
    Camera lightsOff;
    taped.show(scene, 150);
    lightsOff.show(scene, 150);
    CHECK(taped.show(tape, 5, 1, 16.0f, true) == LensHealth::COVERED);
    CHECK(lightsOff.show(tape, 30, 1, 16.0f, false) == LensHealth::DARK);
    CHECK_FALSE(lightsOff.warned);
    CHECK(taped.show(scene, 60) == LensHealth::GOOD);
}
