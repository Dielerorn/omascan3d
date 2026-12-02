#pragma once

// A triangle surface through the scanned points.
//
// Every point pulls the grid nodes around it towards its tangent plane; the
// surface is where the resulting signed distance changes sign. Where nothing
// was scanned there is no surface, so the mesh has open edges there.

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "cloud.h"

namespace raptor {

struct Mesh {
    std::vector<cv::Vec3f> vertices;
    std::vector<std::array<uint32_t, 3>> triangles;

    // Binary STL, millimetres.
    void saveStl(const std::string &path) const;
};

// `cell` is the grid spacing in millimetres. Only the cloud's kept points
// are used (see PointCloud::kept), and surface scraps of fewer than
// `minTriangles` triangles are dropped. The cloud's normals must be current.
Mesh buildMesh(const PointCloud &cloud, float cell = 0.4f, int minSupport = 3, int minTriangles = 400);

}  // namespace raptor
