#pragma once

// The scan so far: every measured point, merged on a fine grid so that a
// surface swept a hundred times is stored once, with how often it was seen.

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <opencv2/core.hpp>

namespace raptor {

// normal . x + offset = 0, with the normal on the side the object is on.
struct Plane {
    cv::Vec3f normal{0, 0, 1};
    float offset = 0;
    float height(const cv::Vec3f &p) const { return normal.dot(p) + offset; }
};

class PointCloud {
public:
    explicit PointCloud(float voxel = 0.2f);

    void clear();
    // Adds points given in the world frame, measured from `viewpoint`.
    void add(const std::vector<cv::Vec3f> &points, const std::vector<uint8_t> &strength, uint32_t frame,
             const cv::Vec3f &viewpoint);

    size_t size() const { return m_position.size(); }
    float voxel() const { return m_voxel; }
    // Positions are running means, so earlier entries keep settling.
    const std::vector<cv::Vec3f> &positions() const { return m_position; }
    const std::vector<cv::Vec3f> &normals() const { return m_normal; }
    const std::vector<uint8_t> &strength() const { return m_strength; }
    const std::vector<uint16_t> &frames() const { return m_frames; }
    // How many different frames measured something within about a millimetre
    // of point i. Stray points have nothing else near them; surface does.
    int support(size_t i) const;

    // The flat surface the object stands on, when the scan shows one: the
    // largest plane with the rest of the scan, and the scanner, on one side.
    std::optional<Plane> findBase(int minSupport = 3) const;
    // Leaves that surface, and anything beneath it, out of what is saved,
    // meshed and counted as kept. An empty value brings it all back.
    void setBase(const std::optional<Plane> &base) { m_base = base; }
    const std::optional<Plane> &base() const { return m_base; }
    // Whether point i belongs to the result: enough frames behind it, and
    // clear of the base if one is set.
    bool kept(size_t i, int minSupport) const;

    // Re-estimates surface normals from each point's neighbourhood, facing
    // the camera that measured it.
    void estimateNormals(float radius = 1.0f);

    struct Bounds {
        cv::Vec3f min, max, centre;
        float radius = 0;
    };
    Bounds bounds() const;

    // Writes a binary PLY of the kept points. Returns how many were written.
    size_t savePly(const std::string &path, int minSupport = 3) const;

private:
    static uint64_t key(int x, int y, int z);

    struct Neighbourhood {
        uint32_t lastFrame = 0;
        uint16_t frames = 0;
    };
    static constexpr float NeighbourhoodSize = 1.0f;  // millimetres
    static constexpr float BaseClearance = 0.8f;      // millimetres above the base that go with it

    float m_voxel;
    std::unordered_map<uint64_t, uint32_t> m_index;
    std::unordered_map<uint64_t, Neighbourhood> m_neighbourhoods;
    std::vector<cv::Vec3f> m_position, m_normal, m_view;
    std::vector<uint8_t> m_strength;
    std::vector<uint16_t> m_count, m_frames;
    std::vector<uint32_t> m_lastFrame;
    std::optional<Plane> m_base;
};

}  // namespace raptor
