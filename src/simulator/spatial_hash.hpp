#ifndef __SPATIAL_HASH_HPP__
#define __SPATIAL_HASH_HPP__

#include <unordered_map>

#include "../common/common.h"

class SpatialHash {
private:
    float cellSize;
    std::unordered_map<int64_t, std::vector<std::pair<vec3, int>>> grid;

    int64_t hashPosition(const vec3& pos) const {
        int64_t x = static_cast<int64_t>(std::floor(pos.x() / cellSize));
        int64_t y = static_cast<int64_t>(std::floor(pos.y() / cellSize));
        int64_t z = static_cast<int64_t>(std::floor(pos.z() / cellSize));

        // use hash
        const int64_t p1 = 73856093;
        const int64_t p2 = 19349663;
        const int64_t p3 = 83492791;

        return (x * p1) ^ (y * p2) ^ (z * p3);
    }

public:
    SpatialHash(float cellSize = 0.2f) : cellSize(cellSize) {}

    void clear() {
        grid.clear();
    }

    void insert(const vec3& pos, int index) {
        int64_t key = hashPosition(pos);
        grid[key].emplace_back(pos, index);
    }

    void remove(const vec3& pos, int index) {
        int64_t key = hashPosition(pos);
        auto& bucket = grid[key];
        for (auto it = bucket.begin(); it != bucket.end(); ++it) {
            if (it->second == index) {
                bucket.erase(it);
                break;
            }
        }
        if (bucket.empty()) {
            grid.erase(key);
        }
    }

    std::vector<std::pair<vec3, int>> querySphere(const vec3& center, float radius) const {
        std::vector<std::pair<vec3, int>> results;

        // calculate grid coordinate of query range
        int minX = static_cast<int>(std::floor((center.x() - radius) / cellSize));
        int maxX = static_cast<int>(std::floor((center.x() + radius) / cellSize));
        int minY = static_cast<int>(std::floor((center.y() - radius) / cellSize));
        int maxY = static_cast<int>(std::floor((center.y() + radius) / cellSize));
        int minZ = static_cast<int>(std::floor((center.z() - radius) / cellSize));
        int maxZ = static_cast<int>(std::floor((center.z() + radius) / cellSize));

        const int64_t p1 = 73856093;
        const int64_t p2 = 19349663;
        const int64_t p3 = 83492791;

        for (int x = minX; x <= maxX; ++x) {
            for (int y = minY; y <= maxY; ++y) {
                for (int z = minZ; z <= maxZ; ++z) {
                    int64_t key = (x * p1) ^ (y * p2) ^ (z * p3);
                    auto it = grid.find(key);
                    if (it != grid.end()) {
                        for (const auto& point : it->second) {
                            float distSq = (point.first - center).squaredNorm();
                            if (distSq <= radius * radius) {
                                results.emplace_back(point);
                            }
                        }
                    }
                }
            }
        }

        return results;
    }
};

#endif