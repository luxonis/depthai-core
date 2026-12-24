#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <type_traits>
#include <vector>

namespace dai {
struct Point3fRGBA;
namespace node {

class VoxelGrid {
    using Key = std::array<double, 3>;
    struct Cell {
        Key key;
        double x = 0, y = 0, z = 0;
        uint64_t r = 0, g = 0, b = 0;
        uint32_t count = 0;
    };
    std::vector<uint32_t> slots;
    std::vector<Cell> cells;
    float edge = 0;

    size_t locate(const Key& key) const {
        constexpr int bias = 1 << 20;
        uint64_t packed = 0;
        for(double axis : key) {
            if(axis >= -bias && axis < bias) {
                packed = (packed << 21) | static_cast<uint64_t>(axis + bias);
            } else {
                packed ^= std::hash<double>{}(axis);
            }
        }
        const uint64_t hash = ((packed ^ (packed >> 31)) * 0x9e3779b97f4a7c15ULL) >> 24;
        size_t i = hash & (slots.size() - 1);
        while(slots[i] && cells[slots[i] - 1].key != key) i = (i + 1) & (slots.size() - 1);
        return i;
    }

   public:
    float voxelSize() const {
        return edge;
    }

    void reset(float size) {
        edge = size;
        cells.clear();
        slots.assign(std::max<size_t>(slots.size(), 1024), 0);
    }

    template <typename Point>
    void add(const std::vector<Point>& points) {
        Cell* last = nullptr;
        for(const auto& p : points) {
            if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            const Key key{std::floor(static_cast<double>(p.x) / static_cast<double>(edge)),
                          std::floor(static_cast<double>(p.y) / static_cast<double>(edge)),
                          std::floor(static_cast<double>(p.z) / static_cast<double>(edge))};
            if(!last || last->key != key) {
                if(cells.size() * 2 >= slots.size()) {
                    slots.assign(slots.size() * 2, 0);
                    for(size_t i = 0; i < cells.size(); ++i) slots[locate(cells[i].key)] = i + 1;
                }
                auto& slot = slots[locate(key)];
                if(!slot) {
                    cells.push_back({key});
                    slot = cells.size();
                }
                last = &cells[slot - 1];
            }
            last->x += static_cast<double>(p.x);
            last->y += static_cast<double>(p.y);
            last->z += static_cast<double>(p.z);
            ++last->count;
            if constexpr(std::is_same_v<Point, Point3fRGBA>) {
                last->r += p.r;
                last->g += p.g;
                last->b += p.b;
            }
        }
    }

    template <typename Point>
    void centroids(std::vector<Point>& points) const {
        points.resize(cells.size());
        for(size_t i = 0; i < cells.size(); ++i) {
            const auto& c = cells[i];
            auto& p = points[i];
            p.x = c.x / c.count;
            p.y = c.y / c.count;
            p.z = c.z / c.count;
            if constexpr(std::is_same_v<Point, Point3fRGBA>) {
                p.r = (c.r + c.count / 2) / c.count;
                p.g = (c.g + c.count / 2) / c.count;
                p.b = (c.b + c.count / 2) / c.count;
                p.a = 255;
            }
        }
    }
};

}  // namespace node
}  // namespace dai
