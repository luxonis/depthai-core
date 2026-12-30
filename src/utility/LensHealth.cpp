#include "utility/LensHealth.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace dai {
namespace utility {

namespace {

using Plane = LensHealthCheck::Plane;
using TileValues = LensHealthCheck::TileValues;
using TileMask = LensHealthCheck::TileMask;
using Look = LensHealthCheck::Look;

constexpr int TX = LensHealthCheck::TILES_X;
constexpr int TY = LensHealthCheck::TILES_Y;
constexpr int TILES = LensHealthCheck::TILES;
constexpr float NaN = std::numeric_limits<float>::quiet_NaN();

constexpr std::size_t LEARN_SAMPLES = 120;  // Lit, textured seconds to learn from
constexpr std::size_t COVER_WINDOW = 15;    // Seconds a cover must stay to count
constexpr std::size_t BLUR_WINDOW = 30;     // Seconds over which the sharpest edges are kept
constexpr std::size_t BLUR_WINDOW_STEP = 5;
constexpr std::size_t MIN_LIT_SHARE_NUM = 4, MIN_LIT_SHARE_DEN = 5;  // Of the cover window
constexpr float REFERENCE_WEIGHT = 0.1f;                             // Of each learning image in the reference image
constexpr int NEED[] = {5, 5, 8};                                    // Seconds of evidence for covered, partly covered and blurry
constexpr int CLEAR = 20;                                            // Seconds without evidence to clear a warning
constexpr std::size_t LIGHT_WINDOW = 4;                              // Images over which a sudden light drop is seen
constexpr float BLACKOUT_DROP = 8.0f;                                // Light drop that means the view suddenly went dark
constexpr int BLACKOUT_DECISION = 3;                                 // Images after it went dark, so the other cameras saw a light change too

bool isNaN(float value) {
    return value != value;
}

float median(std::vector<float> values) {
    if(values.empty()) return NaN;
    const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
    std::nth_element(values.begin(), middle, values.end());
    if(values.size() % 2 != 0) return *middle;
    return (*middle + *std::max_element(values.begin(), middle)) / 2.0f;
}

float medianMagnitude(const std::vector<float>& values) {  // Of whole numbers up to 4080, such as the Laplacian of an 8-bit image
    std::array<std::size_t, 4081> histogram{};
    for(const float value : values) ++histogram[static_cast<std::size_t>(std::abs(value))];
    const std::size_t high = values.size() / 2, low = (values.size() - 1) / 2;
    float lowValue = NaN;
    std::size_t seen = 0;
    for(std::size_t value = 0; value < histogram.size(); ++value) {
        seen += histogram[value];
        if(isNaN(lowValue) && seen > low) lowValue = static_cast<float>(value);
        if(seen > high) return (lowValue + static_cast<float>(value)) / 2.0f;
    }
    return NaN;
}

float percentile(std::vector<float> values, float share) {
    std::sort(values.begin(), values.end());
    const float position = share * static_cast<float>(values.size() - 1);
    const auto low = static_cast<std::size_t>(position);
    const auto high = std::min(low + 1, values.size() - 1);
    return values[low] + (values[high] - values[low]) * (position - static_cast<float>(low));
}

std::size_t reflect(std::ptrdiff_t i, std::size_t size) {  // Mirror without repeating the edge pixel
    const auto n = static_cast<std::ptrdiff_t>(size);
    if(n == 1) return 0;
    while(i < 0 || i >= n) i = i < 0 ? -i : 2 * (n - 1) - i;
    return static_cast<std::size_t>(i);
}

Plane filter(const Plane& src, const std::vector<float>& kx, const std::vector<float>& ky) {  // The rows with kx, then the columns with ky
    const std::size_t w = src.width, h = src.height;
    const auto rx = static_cast<std::ptrdiff_t>(kx.size() / 2), ry = static_cast<std::ptrdiff_t>(ky.size() / 2);
    Plane rows{w, h, std::vector<float>(w * h, 0.0f)};
    std::vector<float> padded(w + 2 * static_cast<std::size_t>(rx));
    for(std::size_t y = 0; y < h; ++y) {
        const float* in = &src.data[y * w];
        for(std::size_t i = 0; i < padded.size(); ++i) padded[i] = in[reflect(static_cast<std::ptrdiff_t>(i) - rx, w)];
        float* out = &rows.data[y * w];
        for(std::size_t k = 0; k < kx.size(); ++k) {
            for(std::size_t x = 0; x < w; ++x) out[x] += kx[k] * padded[x + k];
        }
    }
    Plane result{w, h, std::vector<float>(w * h, 0.0f)};
    for(std::size_t y = 0; y < h; ++y) {
        float* out = &result.data[y * w];
        for(std::size_t k = 0; k < ky.size(); ++k) {
            const float* in = &rows.data[reflect(static_cast<std::ptrdiff_t>(y + k) - ry, h) * w];
            for(std::size_t x = 0; x < w; ++x) out[x] += ky[k] * in[x];
        }
    }
    return result;
}

std::vector<float> gaussian(float sigma) {
    const int size = static_cast<int>(std::lround(sigma * 8.0f + 1.0f)) | 1;
    std::vector<float> kernel(static_cast<std::size_t>(size));
    float sum = 0.0f;
    for(int i = 0; i < size; ++i) {
        const float x = static_cast<float>(i - size / 2);
        sum += kernel[static_cast<std::size_t>(i)] = std::exp(-x * x / (2.0f * sigma * sigma));
    }
    for(auto& value : kernel) value /= sum;
    return kernel;
}

std::vector<std::vector<std::pair<std::size_t, float>>> areaWeights(std::size_t from, std::size_t to) {
    const double scale = static_cast<double>(from) / static_cast<double>(to);
    std::vector<std::vector<std::pair<std::size_t, float>>> weights(to);
    for(std::size_t d = 0; d < to; ++d) {
        const double begin = static_cast<double>(d) * scale, end = begin + scale;
        for(auto s = static_cast<std::size_t>(begin); static_cast<double>(s) < end && s < from; ++s) {
            const double overlap = std::min(end, static_cast<double>(s + 1)) - std::max(begin, static_cast<double>(s));
            if(overlap > 1e-9) weights[d].emplace_back(s, static_cast<float>(overlap / scale));
        }
    }
    return weights;
}

Plane shrink(const Plane& src, std::size_t width, std::size_t height) {  // Mean of the pixels each output pixel covers
    const auto wx = areaWeights(src.width, width), wy = areaWeights(src.height, height);
    std::vector<float> rows(width * src.height, 0.0f);
    for(std::size_t y = 0; y < src.height; ++y) {
        for(std::size_t x = 0; x < width; ++x) {
            for(const auto& [s, weight] : wx[x]) rows[y * width + x] += weight * src.data[y * src.width + s];
        }
    }
    Plane result{width, height, std::vector<float>(width * height, 0.0f)};
    for(std::size_t y = 0; y < height; ++y) {
        for(const auto& [s, weight] : wy[y]) {
            for(std::size_t x = 0; x < width; ++x) result.data[y * width + x] += weight * rows[s * width + x];
        }
    }
    return result;
}

std::vector<std::size_t> tileEdges(std::size_t size, int tiles) {
    std::vector<std::size_t> edges(static_cast<std::size_t>(tiles) + 1);
    for(int i = 0; i <= tiles; ++i) edges[static_cast<std::size_t>(i)] = size * static_cast<std::size_t>(i) / static_cast<std::size_t>(tiles);
    return edges;
}

float magnitude(float x, float y) {
    return std::sqrt(x * x + y * y);
}

LensHealthCheck::Features measure(const Plane& image, const Plane& smooth) {  // Edge width per tile: a further blur weakens a sharp edge more
    LensHealthCheck::Features f;
    const std::size_t w = image.width, h = image.height;

    f.noise = 1.4826f * medianMagnitude(filter(image, {1, -2, 1}, {1, -2, 1}).data) / 6.0f;

    const std::vector<float> sobel{-1.0f / 8, 0, 1.0f / 8}, smoothing{1, 2, 1};
    std::vector<float> wide;  // Gradient after a further blur
    {
        const Plane blurred = filter(smooth, gaussian(2.0f), gaussian(2.0f));
        const Plane gx = filter(blurred, sobel, smoothing), gy = filter(blurred, smoothing, sobel);
        wide.resize(w * h);
        for(std::size_t i = 0; i < wide.size(); ++i) wide[i] = magnitude(gx.data[i], gy.data[i]);
    }
    const Plane gx = filter(smooth, sobel, smoothing), gy = filter(smooth, smoothing, sobel);
    std::vector<float> gradient(w * h);
    for(std::size_t i = 0; i < gradient.size(); ++i) gradient[i] = magnitude(gx.data[i], gy.data[i]);

    const float threshold = std::max(2.0f, 1.2f * f.noise);
    const auto ys = tileEdges(h, TY), xs = tileEdges(w, TX);
    const std::size_t minEdges = std::max<std::size_t>(8, (h / TY) * (w / TX) / 500);
    for(int ty = 0; ty < TY; ++ty) {
        for(int tx = 0; tx < TX; ++tx) {
            std::vector<float> ratios;
            for(std::size_t y = ys[ty]; y < ys[ty + 1]; ++y) {
                for(std::size_t x = xs[tx]; x < xs[tx + 1]; ++x) {
                    const std::size_t i = y * w + x;
                    const float g = gradient[i];
                    if(g <= threshold) continue;
                    const bool across = std::abs(gx.data[i]) >= std::abs(gy.data[i]);  // Compare with the neighbours across the edge
                    const std::size_t before = across ? y * w + (x > 0 ? x - 1 : x) : (y > 0 ? y - 1 : y) * w + x;
                    const std::size_t after = across ? y * w + std::min(x + 1, w - 1) : std::min(y + 1, h - 1) * w + x;
                    if(g >= gradient[before] && g >= gradient[after]) ratios.push_back(g / std::max(wide[i], 1e-3f));
                }
            }
            float width = NaN;
            if(ratios.size() >= minEdges) {
                const float r = percentile(std::move(ratios), 0.8f);
                width = 2.0f / std::sqrt(std::max(r * r - 1.0f, 1e-3f));  // Gaussian edge: r = sqrt(width^2 + 4) / width
            }
            f.edgeWidth[static_cast<std::size_t>(ty * TX + tx)] = width;
        }
    }

    double sum = 0.0;
    std::size_t saturated = 0;
    for(const float value : image.data) {
        sum += value;
        saturated += value >= 250.0f;
    }
    f.mean = static_cast<float>(sum / static_cast<double>(image.data.size()));
    f.saturated = static_cast<float>(saturated) / static_cast<float>(image.data.size());
    f.usable = f.mean >= 25.0f && f.saturated < 0.4f;

    const Plane low = shrink(image, 32, 20);
    double lowMean = 0.0, lowSquares = 0.0;
    for(const float value : low.data) {
        lowMean += value;
        lowSquares += static_cast<double>(value) * value;
    }
    lowMean /= static_cast<double>(low.data.size());
    f.lowStd = static_cast<float>(std::sqrt(std::max(0.0, lowSquares / static_cast<double>(low.data.size()) - lowMean * lowMean)));

    const Plane blocks = shrink(image, TX * 8, TY * 8);  // 8 x 8 blocks per tile, a fitted plane removed
    for(int ty = 0; ty < TY; ++ty) {
        for(int tx = 0; tx < TX; ++tx) {
            float mean = 0.0f, slopeY = 0.0f, slopeX = 0.0f;
            for(int y = 0; y < 8; ++y) {
                for(int x = 0; x < 8; ++x) {
                    const float v = blocks.data[static_cast<std::size_t>((ty * 8 + y) * TX * 8 + tx * 8 + x)];
                    mean += v;
                    slopeY += v * (static_cast<float>(y) - 3.5f);
                    slopeX += v * (static_cast<float>(x) - 3.5f);
                }
            }
            mean /= 64.0f;
            slopeY /= 336.0f;  // Sum of (y - 3.5)^2 over the 8 x 8 grid
            slopeX /= 336.0f;
            float squares = 0.0f;
            for(int y = 0; y < 8; ++y) {
                for(int x = 0; x < 8; ++x) {
                    const float v = blocks.data[static_cast<std::size_t>((ty * 8 + y) * TX * 8 + tx * 8 + x)];
                    const float residual = v - mean - slopeY * (static_cast<float>(y) - 3.5f) - slopeX * (static_cast<float>(x) - 3.5f);
                    squares += residual * residual;
                }
            }
            f.structure[static_cast<std::size_t>(ty * TX + tx)] = std::sqrt(squares / 64.0f);
        }
    }
    const std::size_t blockHeight = std::max<std::size_t>(1, h / (TY * 8)), blockWidth = std::max<std::size_t>(1, w / (TX * 8));
    f.blockNoise = f.noise / std::sqrt(static_cast<float>(blockHeight * blockWidth));

    const Plane look = shrink(image, TX * 4, TY * 4);
    float lookMean = 0.0f;
    for(const float value : look.data) lookMean += value;
    lookMean = std::max(lookMean / static_cast<float>(look.data.size()), 1.0f);
    for(int y = 0; y < TY * 4; ++y) {
        for(int x = 0; x < TX * 4; ++x) {
            const int tile = (y / 4) * TX + x / 4;
            f.look[static_cast<std::size_t>(tile * LensHealthCheck::LOOK + (y % 4) * 4 + x % 4)] =
                look.data[static_cast<std::size_t>(y * TX * 4 + x)] / lookMean;
        }
    }
    return f;
}

Plane bandPass(const Plane& smooth, const Plane& image) {
    Plane band = filter(image, gaussian(3.0f), gaussian(3.0f));
    for(std::size_t i = 0; i < band.data.size(); ++i) band.data[i] = smooth.data[i] - band.data[i];
    return band;
}

int largestBorderRegion(const TileMask& marked, const TileMask& usual, int minUsual) {  // Marked tiles on the border, minUsual of them usual
    std::array<bool, TILES> visited{};
    int largest = 0;
    for(int start = 0; start < TILES; ++start) {
        if(!marked[start] || visited[start]) continue;
        std::vector<int> stack{start};
        visited[start] = true;
        int size = 0, usualCount = 0;
        bool border = false;
        while(!stack.empty()) {
            const int tile = stack.back();
            stack.pop_back();
            const int y = tile / TX, x = tile % TX;
            ++size;
            usualCount += usual[tile];
            border = border || x == 0 || y == 0 || x == TX - 1 || y == TY - 1;
            const int neighbours[4][2] = {{y - 1, x}, {y + 1, x}, {y, x - 1}, {y, x + 1}};
            for(const auto& [ny, nx] : neighbours) {
                const int next = ny * TX + nx;
                if(ny < 0 || nx < 0 || ny >= TY || nx >= TX || !marked[next] || visited[next]) continue;
                visited[next] = true;
                stack.push_back(next);
            }
        }
        if(border && usualCount >= minUsual) largest = std::max(largest, size);
    }
    return largest;
}

int count(const TileMask& mask) {
    return static_cast<int>(std::count(mask.begin(), mask.end(), true));
}

}  // namespace

bool LensHealthCheck::Features::hasEdges(int tile) const {
    return !isNaN(edgeWidth[tile]);
}

bool LensHealthCheck::Features::isFlat(int tile) const {
    return structure[tile] < std::max(0.6f, 3.0f * blockNoise);
}

void LensHealthCheck::learn(const Features& f, const Plane& image) {
    TileMask flat{};
    for(int t = 0; t < TILES; ++t) flat[t] = f.isFlat(t) && !f.hasEdges(t);
    learnFlat.push_back(flat);
    learnLook.push_back(f.look);
    if(learnFlat.size() > LEARN_SAMPLES) learnFlat.pop_front();
    if(learnLook.size() > LEARN_SAMPLES) learnLook.pop_front();
    if(averageImage.data.empty()) {
        averageImage = image;
    } else {
        for(std::size_t i = 0; i < image.data.size(); ++i) averageImage.data[i] += REFERENCE_WEIGHT * (image.data[i] - averageImage.data[i]);
    }

    int edgeTiles = 0;
    for(int t = 0; t < TILES; ++t) edgeTiles += f.hasEdges(t);
    if(f.usable && edgeTiles * 5 >= TILES) {
        learnWidths.push_back(f.edgeWidth);
        learnNoise.push_back(f.noise);
    }
    if(learnWidths.size() < LEARN_SAMPLES) return;

    for(int t = 0; t < TILES; ++t) {
        float edges = 0.0f, flatCount = 0.0f;
        for(const auto& widths : learnWidths) edges += !isNaN(widths[t]);
        for(const auto& mask : learnFlat) flatCount += mask[t];
        textured[t] = edges / static_cast<float>(learnWidths.size());
        usuallyFlat[t] = flatCount / static_cast<float>(learnFlat.size());

        std::vector<float> windowMinima;  // Sharpest edges of each blur window, as the running check sees them
        for(std::size_t start = 0; start + BLUR_WINDOW <= learnWidths.size(); start += BLUR_WINDOW_STEP) {
            float sharpest = NaN;
            for(std::size_t i = start; i < start + BLUR_WINDOW; ++i) {
                if(!isNaN(learnWidths[i][t]) && !(learnWidths[i][t] >= sharpest)) sharpest = learnWidths[i][t];
            }
            if(!isNaN(sharpest)) windowMinima.push_back(sharpest);
        }
        usualWidth[t] = median(std::move(windowMinima));
    }
    for(std::size_t i = 0; i < usualLook.size(); ++i) {
        std::vector<float> values;
        values.reserve(learnLook.size());
        for(const auto& look : learnLook) values.push_back(look[i]);
        usualLook[i] = median(std::move(values));
    }
    usualNoise = median(learnNoise);
    usualBand = bandPass(filter(averageImage, gaussian(1.0f), gaussian(1.0f)), averageImage);
    learned = true;
    learnWidths = {};
    learnNoise = {};
    learnFlat = {};
    learnLook = {};
    averageImage = {};
}

LensHealthCheck::Evidence LensHealthCheck::judge(const Features& f, const Plane& band) {
    Evidence evidence;
    if(f.mean < 6.0f && f.lowStd < 1.5f) {  // No light reaches the sensor
        evidence[COVER] = true;
        degraded.clear();
        return evidence;
    }
    const bool noisy = f.noise > 1.5f * usualNoise + 1.0f;  // Less light than when learning: flat tiles can be the noise
    TileMask reliable{};
    for(int t = 0; t < TILES; ++t) reliable[t] = textured[t] >= 0.5f;

    std::vector<const Features*> lit, judged, recent;
    for(std::size_t i = 0; i < history.size(); ++i) {
        const auto& sample = history[i];
        if(!sample.usable) continue;
        recent.push_back(&sample);
        if(i + COVER_WINDOW < history.size()) continue;
        lit.push_back(&sample);
        if(sample.judged) judged.push_back(&sample);
    }
    const std::size_t minLit = COVER_WINDOW * MIN_LIT_SHARE_NUM / MIN_LIT_SHARE_DEN;

    if(f.usable && lit.size() >= minLit && count(reliable) >= 8) {  // Tiles that lost their edges and detail
        TileMask seen{}, flat{}, lost{}, gone{}, soft{};
        for(int t = 0; t < TILES; ++t) {
            flat[t] = true;
            for(const auto* sample : lit) {
                seen[t] = seen[t] || sample->hasEdges(t);
                flat[t] = flat[t] && sample->isFlat(t);
            }
            lost[t] = reliable[t] && !seen[t] && flat[t];
            gone[t] = !seen[t] && flat[t];
            soft[t] = reliable[t] && !seen[t] && !flat[t];
        }
        evidence[COVER] = count(lost) * 10 >= 9 * count(reliable);
        evidence[PARTIAL] = largestBorderRegion(gone, gone, 0) * 4 >= TILES && count(lost) * 10 >= 3 * count(reliable);

        std::vector<float> widening;
        int wider = 0;
        for(int t = 0; t < TILES; ++t) {
            float sharpest = NaN;
            for(const auto* sample : recent) {
                if(sample->hasEdges(t) && !(sample->edgeWidth[t] >= sharpest)) sharpest = sample->edgeWidth[t];
            }
            if(isNaN(sharpest) || isNaN(usualWidth[t])) continue;
            widening.push_back(sharpest - usualWidth[t]);
            wider += widening.back() > 0.5f;
        }
        const bool mostlySoft = !noisy && count(soft) * 2 >= count(reliable);
        if(widening.size() >= 6) {
            evidence[BLUR] = median(widening) > 0.35f || static_cast<float>(wider) > 0.3f * static_cast<float>(widening.size()) || mostlySoft;
        } else if(mostlySoft) {
            evidence[BLUR] = true;
        }
    }

    if(f.usable && judged.size() >= minLit && evidence[COVER] != true) {  // A flat border region that stays while the scene moves
        TileMask flat{}, whole{}, usual{}, occluded{};
        TileValues change{}, deviation{};
        std::vector<float> detailedChange, allChange;
        for(int t = 0; t < TILES; ++t) {
            const float limit = isNaN(usualWidth[t]) ? 2.0f : usualWidth[t] + 1.0f;  // Much wider edges are the blurred rim of a cover
            bool sharp = false;
            whole[t] = true;
            for(const auto* sample : judged) {
                sharp = sharp || (sample->hasEdges(t) && sample->edgeWidth[t] <= limit);
                whole[t] = whole[t] && sample->isFlat(t);
            }
            flat[t] = !sharp;
            for(std::size_t i = 1; i < judged.size(); ++i) {
                float diff = 0.0f;
                for(int k = 0; k < LOOK; ++k) diff += std::abs(judged[i]->look[t * LOOK + k] - judged[i - 1]->look[t * LOOK + k]);
                change[t] += diff / LOOK;
            }
            change[t] /= static_cast<float>(judged.size() - 1);
            for(int k = 0; k < LOOK; ++k) deviation[t] += std::abs(judged.back()->look[t * LOOK + k] - usualLook[t * LOOK + k]);
            deviation[t] /= LOOK;
            (flat[t] ? allChange : detailedChange).push_back(change[t]);
            usual[t] = usuallyFlat[t] < 0.5f;  // Sky, ceilings and walls seen while learning are not covers
        }
        allChange.insert(allChange.end(), detailedChange.begin(), detailedChange.end());
        const float motion = median(detailedChange.size() >= 6 ? detailedChange : allChange);
        moving = motion > 0.03f;
        for(int t = 0; t < TILES; ++t) {
            occluded[t] = flat[t] && ((moving && change[t] < 0.25f * motion) || (!moving && deviation[t] > 0.15f) || reliable[t]);
        }
        TileMask occludedUsual{};
        for(int t = 0; t < TILES; ++t) occludedUsual[t] = occluded[t] && usual[t];
        evidence[PARTIAL] = noisy ? std::nullopt : std::optional<bool>(largestBorderRegion(occluded, usual, 4) * 4 >= TILES);
        evidence[COVER] = count(whole) * 10 >= 9 * TILES || (!noisy && count(occludedUsual) * 10 >= 9 * count(usual) && count(usual) >= 8);
    }

    if(!f.usable || moving || noisy) {  // The rest is for a still camera: detail lost under water drops or a smudge
        degraded.clear();
        return evidence;
    }
    const auto ys = tileEdges(band.height, TY), xs = tileEdges(band.width, TX);
    TileMask worse{};
    for(int ty = 0; ty < TY; ++ty) {
        for(int tx = 0; tx < TX; ++tx) {
            double now = 0.0, before = 0.0, both = 0.0;
            for(std::size_t y = ys[ty]; y < ys[ty + 1]; ++y) {
                for(std::size_t x = xs[tx]; x < xs[tx + 1]; ++x) {
                    const double a = band.data[y * band.width + x], b = usualBand.data[y * band.width + x];
                    now += a * a;
                    before += b * b;
                    both += a * b;
                }
            }
            const double energy = now / std::max(before, 1e-6);
            const double correlation = both / std::max(std::sqrt(now * before), 1e-6);
            const int t = ty * TX + tx;
            worse[t] = reliable[t] && (energy < 0.6 || (energy < 0.75 && correlation < 0.85));
        }
    }
    degraded.push_back(worse);
    if(degraded.size() > BLUR_WINDOW) degraded.pop_front();
    if(degraded.size() >= BLUR_WINDOW / 2) {
        int lasting = 0;
        for(int t = 0; t < TILES; ++t) {
            lasting += std::all_of(degraded.begin(), degraded.end(), [t](const TileMask& mask) { return mask[t]; });
        }
        if(lasting >= 4) evidence[BLUR] = true;
    }
    return evidence;
}

std::optional<float> LensHealthCheck::lightChange() const {
    if(light.size() < LIGHT_WINDOW || history.empty() || !history.back().usable) return std::nullopt;
    return light.back() / std::max(light.front(), 1e-9f);
}

LensHealth LensHealthCheck::add(const std::uint8_t* luma, std::size_t width, std::size_t height, std::size_t stride, float exposure, bool othersSteady) {
    if(width < TX * 8 || height < TY * 8) return LensHealth::FEATURELESS;
    if(learned && (width != usualBand.width || height != usualBand.height)) *this = LensHealthCheck{};

    Plane image{width, height, std::vector<float>(width * height)};
    for(std::size_t y = 0; y < height; ++y)
        std::copy(luma + y * stride, luma + y * stride + width, image.data.begin() + static_cast<std::ptrdiff_t>(y * width));
    const Plane smooth = filter(image, gaussian(1.0f), gaussian(1.0f));
    auto features = measure(image, smooth);

    history.push_back(features);
    if(history.size() > BLUR_WINDOW) history.pop_front();
    light.push_back(features.mean / std::max(exposure, 1e-9f));
    if(light.size() > LIGHT_WINDOW) light.pop_front();
    if(!learned) {
        learn(features, image);
        return LensHealth::LEARNING;
    }

    history.back().judged = true;
    const auto evidence = judge(history.back(), bandPass(smooth, image));
    for(int kind = 0; kind < KINDS; ++kind) {
        if(!evidence[kind]) continue;
        score[kind] = *evidence[kind] ? std::min(score[kind] + 1, NEED[kind]) : std::max(score[kind] - 1, 0);
    }
    int hit = 0;
    while(hit < KINDS && score[hit] < NEED[hit]) ++hit;
    if(hit < KINDS) {
        active = static_cast<Kind>(hit);
        quiet = 0;
    } else if(active) {
        const bool anyEvidence = std::any_of(evidence.begin(), evidence.end(), [](const auto& e) { return e.value_or(false); });
        quiet = anyEvidence ? 0 : quiet + 1;
        if(quiet >= CLEAR) active.reset();
    }
    if(features.usable) {
        blackout = 0;
        blackoutCovered = false;
    } else if(blackout > 0 || (light.size() == LIGHT_WINDOW && light.back() * BLACKOUT_DROP < light.front())) {
        if(++blackout == BLACKOUT_DECISION) blackoutCovered = othersSteady;  // Switching the lights off darkens the other cameras too
    }
    if(blackoutCovered) return LensHealth::COVERED;
    if(active) return *active == COVER ? LensHealth::COVERED : *active == PARTIAL ? LensHealth::PARTLY_COVERED : LensHealth::BLURRY;
    if(std::none_of(evidence.begin(), evidence.end(), [](const auto& e) { return e.has_value(); })) {
        return features.usable ? LensHealth::FEATURELESS : LensHealth::DARK;
    }
    return LensHealth::GOOD;
}

}  // namespace utility
}  // namespace dai
