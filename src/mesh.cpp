#include "mesh.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numeric>
#include <stdexcept>
#include <unordered_map>

#include <QSaveFile>

namespace raptor {

namespace {

// 21 bits per axis, offset so that negative coordinates pack too.
constexpr int64_t Offset = 1 << 20;

uint64_t pack(int x, int y, int z) {
    return (uint64_t(x + Offset) << 42) | (uint64_t(y + Offset) << 21) | uint64_t(z + Offset);
}

struct Node {
    float distance = 0, weight = 0;
};

struct EdgeHash {
    size_t operator()(const std::pair<uint64_t, uint64_t> &e) const {
        return std::hash<uint64_t>()(e.first * 0x9E3779B97F4A7C15ull ^ (e.second + 0x7F4A7C15ull + (e.first << 6)));
    }
};

// The cube's corners, and its split into six tetrahedra around the diagonal
// from corner 0 to corner 6. Neighbouring cubes split their shared face the
// same way, so the surface has no cracks.
constexpr int Corner[8][3] = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
constexpr int Tetra[6][4] = {{0, 5, 1, 6}, {0, 1, 2, 6}, {0, 2, 3, 6}, {0, 3, 7, 6}, {0, 7, 4, 6}, {0, 4, 5, 6}};

}  // namespace

Mesh buildMesh(const PointCloud &cloud, float cell, int minSupport, int minTriangles) {
    const auto &positions = cloud.positions();
    const auto &normals = cloud.normals();
    const float inverse = 1.0f / cell;
    const int reach = 2;
    const float band = reach * cell, sigma2 = 2 * (0.75f * cell) * (0.75f * cell);

    // Signed distance to the surface at every grid node near a point: the
    // average of the distances to the nearby points' tangent planes.
    std::unordered_map<uint64_t, Node> nodes;
    nodes.reserve(positions.size() * 8);
    for (size_t i = 0; i < positions.size(); ++i) {
        if (!cloud.kept(i, minSupport))
            continue;
        const cv::Vec3f &p = positions[i], &n = normals[i];
        const int gx = int(std::floor(p[0] * inverse)), gy = int(std::floor(p[1] * inverse)), gz = int(std::floor(p[2] * inverse));
        for (int z = gz - reach + 1; z <= gz + reach; ++z)
            for (int y = gy - reach + 1; y <= gy + reach; ++y)
                for (int x = gx - reach + 1; x <= gx + reach; ++x) {
                    const cv::Vec3f d(x * cell - p[0], y * cell - p[1], z * cell - p[2]);
                    const float along = d.dot(n);
                    if (std::abs(along) > band)
                        continue;
                    const float across2 = d.dot(d) - along * along;
                    const float weight = std::exp(-across2 / sigma2);
                    if (weight < 0.02f)
                        continue;
                    Node &node = nodes[pack(x, y, z)];
                    node.distance += weight * along;
                    node.weight += weight;
                }
    }
    for (auto &[key, node] : nodes)
        node.distance /= node.weight;

    Mesh mesh;
    std::unordered_map<std::pair<uint64_t, uint64_t>, uint32_t, EdgeHash> edges;
    const float enough = 0.6f;  // a node needs about one point's full pull to count
    auto value = [&](int x, int y, int z, float &out) {
        const auto it = nodes.find(pack(x, y, z));
        if (it == nodes.end() || it->second.weight < enough)
            return false;
        out = it->second.distance;
        return true;
    };

    for (const auto &[key, origin] : nodes) {
        if (origin.weight < enough)
            continue;
        const int x0 = int(int64_t(key >> 42) - Offset), y0 = int(int64_t((key >> 21) & 0x1FFFFF) - Offset),
                  z0 = int(int64_t(key & 0x1FFFFF) - Offset);
        float f[8];
        uint64_t id[8];
        cv::Vec3f at[8];
        bool complete = true, below = false, above = false;
        for (int c = 0; c < 8 && complete; ++c) {
            const int x = x0 + Corner[c][0], y = y0 + Corner[c][1], z = z0 + Corner[c][2];
            complete = value(x, y, z, f[c]);
            id[c] = pack(x, y, z);
            at[c] = cv::Vec3f(x * cell, y * cell, z * cell);
            below |= f[c] < 0;
            above |= f[c] >= 0;
        }
        if (!complete || !below || !above)
            continue;

        // The vertex where the surface crosses the edge between two corners.
        auto crossing = [&](int a, int b) {
            const auto edge = id[a] < id[b] ? std::make_pair(id[a], id[b]) : std::make_pair(id[b], id[a]);
            const auto [it, fresh] = edges.try_emplace(edge, uint32_t(mesh.vertices.size()));
            if (fresh) {
                const float t = f[a] / (f[a] - f[b]);
                mesh.vertices.push_back(at[a] + (at[b] - at[a]) * t);
            }
            return it->second;
        };
        // Outside is where the distance is positive: the side the scanner saw.
        auto triangle = [&](uint32_t a, uint32_t b, uint32_t c, const cv::Vec3f &outward) {
            if (a == b || b == c || a == c)
                return;
            const cv::Vec3f normal = (mesh.vertices[b] - mesh.vertices[a]).cross(mesh.vertices[c] - mesh.vertices[a]);
            if (normal.dot(outward) < 0)
                std::swap(b, c);
            mesh.triangles.push_back({a, b, c});
        };

        for (const auto &tetra : Tetra) {
            int inside[4], outside[4], ni = 0, no = 0;
            for (const int c : tetra)
                (f[c] < 0 ? inside[ni++] : outside[no++]) = c;
            if (ni == 0 || no == 0)
                continue;
            cv::Vec3f in(0, 0, 0), out(0, 0, 0);
            for (int i = 0; i < ni; ++i)
                in += at[inside[i]];
            for (int i = 0; i < no; ++i)
                out += at[outside[i]];
            const cv::Vec3f outward = out / float(no) - in / float(ni);
            if (ni == 1) {
                triangle(crossing(inside[0], outside[0]), crossing(inside[0], outside[1]), crossing(inside[0], outside[2]), outward);
            } else if (no == 1) {
                triangle(crossing(outside[0], inside[0]), crossing(outside[0], inside[1]), crossing(outside[0], inside[2]), outward);
            } else {
                const uint32_t a = crossing(inside[0], outside[0]), b = crossing(inside[0], outside[1]);
                const uint32_t c = crossing(inside[1], outside[1]), d = crossing(inside[1], outside[0]);
                triangle(a, b, c, outward);
                triangle(a, c, d, outward);
            }
        }
    }

    // Drop scraps: pieces of surface too small to be anything but noise.
    std::vector<uint32_t> parent(mesh.vertices.size());
    std::iota(parent.begin(), parent.end(), 0u);
    auto find = [&](uint32_t v) {
        while (parent[v] != v)
            v = parent[v] = parent[parent[v]];
        return v;
    };
    for (const auto &t : mesh.triangles) {
        parent[find(t[1])] = find(t[0]);
        parent[find(t[2])] = find(t[0]);
    }
    std::vector<uint32_t> size(mesh.vertices.size(), 0);
    for (const auto &t : mesh.triangles)
        ++size[find(t[0])];
    std::vector<uint32_t> renumber(mesh.vertices.size(), UINT32_MAX);
    Mesh kept;
    for (const auto &t : mesh.triangles) {
        if (int(size[find(t[0])]) < minTriangles)
            continue;
        std::array<uint32_t, 3> out;
        for (int k = 0; k < 3; ++k) {
            if (renumber[t[k]] == UINT32_MAX) {
                renumber[t[k]] = uint32_t(kept.vertices.size());
                kept.vertices.push_back(mesh.vertices[t[k]]);
            }
            out[k] = renumber[t[k]];
        }
        kept.triangles.push_back(out);
    }
    return kept;
}

void Mesh::saveStl(const std::string &path) const {
    QSaveFile file(QString::fromStdString(path));
    if (!file.open(QIODevice::WriteOnly))
        throw std::runtime_error("cannot write " + path);
    char header[80] = "omascan3d, millimetres";
    file.write(header, sizeof header);
    const uint32_t count = uint32_t(triangles.size());
    file.write(reinterpret_cast<const char *>(&count), 4);
#pragma pack(push, 1)
    struct Facet {
        float normal[3], corner[3][3];
        uint16_t attribute;
    };
#pragma pack(pop)
    std::vector<Facet> block;
    block.reserve(16384);
    for (const auto &t : triangles) {
        const cv::Vec3f &a = vertices[t[0]], &b = vertices[t[1]], &c = vertices[t[2]];
        cv::Vec3f n = (b - a).cross(c - a);
        const float length = float(cv::norm(n));
        if (length > 0)
            n /= length;
        Facet facet{{n[0], n[1], n[2]}, {{a[0], a[1], a[2]}, {b[0], b[1], b[2]}, {c[0], c[1], c[2]}}, 0};
        block.push_back(facet);
        if (block.size() == block.capacity()) {
            file.write(reinterpret_cast<const char *>(block.data()), qint64(block.size() * sizeof(Facet)));
            block.clear();
        }
    }
    file.write(reinterpret_cast<const char *>(block.data()), qint64(block.size() * sizeof(Facet)));
    if (!file.commit())
        throw std::runtime_error("cannot write " + path);
}

}  // namespace raptor
