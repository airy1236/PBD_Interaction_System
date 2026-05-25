#ifndef __VOXEL_GRID_HPP__
#define __VOXEL_GRID_HPP__

#include <limits>

#include <omp.h>

#include "../common/common.h"

// pre-computed tetrahedral geometric data
struct TetShapeData {
    mat3 invBasis;   // the inverse of the shape matrix is [b-a, c-a, d-a]^-1
    vec3 origin;     // vertex a
    int index;       // original index
    vec3 minB, maxB; // AABB
    int sideTag;     // side tag (positive / negative)
};

// acceleration structure
struct VoxelGrid {
    vec3 minBound, maxBound;
    vec3 cellSize;
    int3 resolution;
    std::vector<std::vector<int>> cells; // each grid stores overlapping tetrahedral indices

    void Initialize(const std::vector<TetShapeData>& tets, int targetCellsPerDim) {
        // calculate the bounding box of the entire mesh
        minBound = vec3::Constant(1e9);
        maxBound = vec3::Constant(-1e9);
        for (const auto& t : tets) {
            minBound = minBound.cwiseMin(t.minB);
            maxBound = maxBound.cwiseMax(t.maxB);
        }
        // slightly expand the bounding box to avoid boundary issues
        minBound -= vec3::Constant(0.01);
        maxBound += vec3::Constant(0.01);

        vec3 size = maxBound - minBound;

        // determine the resolution (try to make the grid close to a cube)
        real maxDim = size.maxCoeff();
        real step = maxDim / targetCellsPerDim;
        if (step < 1e-5) step = 1.0;

        cellSize = vec3(step, step, step);
        resolution.x() = static_cast<int>(std::ceil(size.x() / step));
        resolution.y() = static_cast<int>(std::ceil(size.y() / step));
        resolution.z() = static_cast<int>(std::ceil(size.z() / step));

        int totalCells = resolution.x() * resolution.y() * resolution.z();
        cells.resize(totalCells);

        // fill the lattice with tetrahedra
        for (int i = 0; i < tets.size(); ++i) {
            const auto& t = tets[i];

            // calculate the lattice range covered by the tetrahedron
            int3 minCell = GetCellIndex(t.minB);
            int3 maxCell = GetCellIndex(t.maxB);

            for (int z = minCell.z(); z <= maxCell.z(); ++z) {
                for (int y = minCell.y(); y <= maxCell.y(); ++y) {
                    for (int x = minCell.x(); x <= maxCell.x(); ++x) {
                        int idx = GetFlattenIndex(x, y, z);
                        if (idx >= 0 && idx < totalCells) {
                            cells[idx].emplace_back(i);
                        }
                    }
                }
            }
        }
    }

    int3 GetCellIndex(const vec3& pos) const {
        vec3 relative = pos - minBound;
        int3 idx;
        idx.x() = static_cast<int>(relative.x() / cellSize.x());
        idx.y() = static_cast<int>(relative.y() / cellSize.y());
        idx.z() = static_cast<int>(relative.z() / cellSize.z());

        // clamp to boundaries
        idx = idx.cwiseMax(0).cwiseMin(resolution - int3(1, 1, 1));
        return idx;
    }

    int GetFlattenIndex(int x, int y, int z) const {
        return x + resolution.x() * (y + resolution.y() * z);
    }
};

#endif