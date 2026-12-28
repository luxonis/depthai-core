#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

namespace dai {
namespace utility {

enum class LensHealth : std::uint8_t { LEARNING, DARK, FEATURELESS, GOOD, COVERED, PARTLY_COVERED, BLURRY };

/**
 * Finds a covered, partly covered, dirty or blurry lens from about one image per second. It first learns how sharp and
 * how textured each part of this camera's view is, from its first two minutes of lit, textured images (nothing is
 * stored), and then warns only about a change from that, once it lasts. Dark, blown out and featureless views are not
 * judged.
 */
class LensHealthCheck {
   public:
    LensHealth add(const std::uint8_t* luma, std::size_t width, std::size_t height, std::size_t stride);

    static constexpr int TILES_X = 8;
    static constexpr int TILES_Y = 6;
    static constexpr int TILES = TILES_X * TILES_Y;
    static constexpr int LOOK = 16;  // 4 x 4 block means per tile

    using TileValues = std::array<float, TILES>;
    using TileMask = std::array<bool, TILES>;
    using Look = std::array<float, TILES * LOOK>;

    struct Plane {
        std::size_t width = 0;
        std::size_t height = 0;
        std::vector<float> data;
    };

    struct Features {
        TileValues edgeWidth{};  // Width of the sharpest edges in pixels, NaN when the tile has too few edges
        TileValues structure{};  // Coarse detail left after removing a brightness slope, in gray levels
        Look look{};             // Block means divided by the image mean
        float noise = 0.0f;
        float blockNoise = 0.0f;
        float mean = 0.0f;
        float lowStd = 0.0f;
        float saturated = 0.0f;
        bool usable = false;
        bool judged = false;
        bool hasEdges(int tile) const;
        bool isFlat(int tile) const;
    };

   private:
    enum Kind { COVER, PARTIAL, BLUR, KINDS };
    using Evidence = std::array<std::optional<bool>, KINDS>;

    void learn(const Features& features, const Plane& image);
    Evidence judge(const Features& features, const Plane& band);

    // Learning
    std::vector<TileValues> learnWidths;
    std::vector<float> learnNoise;
    std::deque<TileMask> learnFlat;
    std::deque<Look> learnLook;
    Plane averageImage;

    // Learned
    bool learned = false;
    TileValues textured{};     // Share of learning images in which the tile had edges
    TileValues usualWidth{};   // Edge width of the tile, NaN when unknown
    TileValues usuallyFlat{};  // Share of learning images in which the tile showed nothing
    Look usualLook{};
    float usualNoise = 0.0f;
    Plane usualBand;

    std::deque<Features> history;
    std::deque<TileMask> degraded;
    bool moving = true;
    std::array<int, KINDS> score{};
    std::optional<Kind> active;
    int quiet = 0;
};

}  // namespace utility
}  // namespace dai
