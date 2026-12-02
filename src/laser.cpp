#include "laser.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <thread>

#include <opencv2/imgproc.hpp>

namespace raptor {

Peaks findPeaks(const cv::Mat &image, float threshold, float black, float contrast) {
    Peaks peaks;
    cv::Mat blurred;
    cv::GaussianBlur(image, blurred, cv::Size(5, 5), 1.0);
    const int half = 4, reach = 3;
    const float separation = 6;
    const int level = int(std::ceil(threshold + black));
    for (int r = 0; r < blurred.rows; ++r) {
        const uint8_t *p = blurred.ptr<uint8_t>(r);
        float last = -1e9f;
        for (int x = half; x < blurred.cols - half; ++x) {
            const int v = p[x];
            if (v <= level)
                continue;
            bool top = true;
            for (int k = -reach; k <= reach && top; ++k)
                top = p[x + k] <= v;
            if (!top)
                continue;
            // Intensity centroid over the window, above its own floor so that
            // a sloping background does not pull the centre.
            int floor = 255;
            for (int k = -half; k <= half; ++k)
                floor = std::min<int>(floor, p[x + k]);
            float sum = 0, moment = 0;
            for (int k = -half; k <= half; ++k) {
                const float w = float(p[x + k] - floor);
                sum += w;
                moment += w * k;
            }
            if (sum <= 0 || float(v - floor) < contrast * (float(v) - black))
                continue;
            const float centre = x + moment / sum;
            if (centre - last < separation)
                continue;  // the same plateau seen again
            last = centre;
            peaks.row.push_back(r);
            peaks.x.push_back(centre);
            peaks.strength.push_back(float(v) - black);
        }
    }
    return peaks;
}

Chains linkRows(const Peaks &peaks, int rows, float tolerance) {
    const int n = int(peaks.size());
    Chains chains;
    chains.next.assign(n, -1);
    chains.prev.assign(n, -1);
    chains.id.assign(n, -1);
    if (n == 0)
        return chains;

    std::vector<int> start(rows + 2, n);
    for (int i = n - 1; i >= 0; --i)
        start[peaks.row[i]] = i;
    for (int r = rows; r >= 0; --r)
        start[r] = std::min(start[r], start[r + 1]);

    double slantSum = 0;
    int links = 0;
    for (int r = 0; r + 1 < rows; ++r) {
        const int a0 = start[r], a1 = start[r + 1], b1 = start[r + 2];
        if (a0 == a1 || a1 == b1)
            continue;
        int j = a1;
        for (int a = a0; a < a1; ++a) {
            while (j + 1 < b1 && std::abs(peaks.x[j + 1] - peaks.x[a]) <= std::abs(peaks.x[j] - peaks.x[a]))
                ++j;
            const float distance = std::abs(peaks.x[j] - peaks.x[a]);
            if (distance > tolerance)
                continue;
            const int rival = chains.prev[j];
            if (rival >= 0) {
                if (std::abs(peaks.x[j] - peaks.x[rival]) <= distance)
                    continue;
                chains.next[rival] = -1;
            }
            chains.next[a] = j;
            chains.prev[j] = a;
        }
    }
    for (int i = 0; i < n; ++i) {
        if (chains.prev[i] >= 0)
            continue;
        for (int j = i; j >= 0; j = chains.next[j]) {
            chains.id[j] = chains.count;
            if (chains.next[j] >= 0) {
                slantSum += peaks.x[chains.next[j]] - peaks.x[j];
                ++links;
            }
        }
        ++chains.count;
    }
    chains.slant = links ? slantSum / links : 0;
    return chains;
}

double intersect(const cv::Vec3d &d, const Cone &cone) {
    const double cosine = std::cos(cone.halfAngle * CV_PI / 180.0);
    const double dn = d.dot(cone.axis), an = cone.apex.dot(cone.axis);
    const double c2 = cosine * cosine;
    const double qa = dn * dn - c2 * d.dot(d);
    const double qb = -2 * (dn * an - c2 * d.dot(cone.apex));
    const double qc = an * an - c2 * cone.apex.dot(cone.apex);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    double roots[2];
    int count = 0;
    if (std::abs(qa) < 1e-14) {
        if (std::abs(qb) < 1e-14)
            return nan;
        roots[count++] = -qc / qb;
    } else {
        double disc = qb * qb - 4 * qa * qc;
        if (disc < -1e-9 * qb * qb)
            return nan;
        disc = std::sqrt(std::max(disc, 0.0));
        roots[count++] = (-qb - disc) / (2 * qa);
        roots[count++] = (-qb + disc) / (2 * qa);
    }
    double best = nan;
    for (int i = 0; i < count; ++i) {
        const double t = roots[i];
        // Keep the nappe the light actually leaves on, in front of the camera.
        if (t > 0 && (t * dn - an) * cosine >= -1e-9 && (std::isnan(best) || t < best))
            best = t;
    }
    return best;
}

namespace {

// Right peaks binned on their rectified position, for nearest-peak lookups.
class PeakGrid {
public:
    PeakGrid(const std::vector<cv::Point2d> &points, double cell) : m_points(points), m_cell(cell) {
        double minX = 1e18, minY = 1e18, maxX = -1e18, maxY = -1e18;
        for (const auto &p : points) {
            minX = std::min(minX, p.x), maxX = std::max(maxX, p.x);
            minY = std::min(minY, p.y), maxY = std::max(maxY, p.y);
        }
        if (points.empty())
            minX = minY = maxX = maxY = 0;
        m_x0 = minX, m_y0 = minY;
        m_w = int((maxX - minX) / cell) + 1;
        m_h = int((maxY - minY) / cell) + 1;
        m_head.assign(size_t(m_w) * m_h, -1);
        m_next.assign(points.size(), -1);
        for (int i = 0; i < int(points.size()); ++i) {
            const size_t c = index(cellX(points[i].x), cellY(points[i].y));
            m_next[i] = m_head[c];
            m_head[c] = i;
        }
    }

    // Index of the nearest point within `radius`, or -1.
    int nearest(const cv::Point2d &q, double radius) const {
        const int reach = int(std::ceil(radius / m_cell));
        const int cx = cellX(q.x), cy = cellY(q.y);
        int best = -1;
        double bestD = radius * radius;
        for (int y = std::max(0, cy - reach); y <= std::min(m_h - 1, cy + reach); ++y)
            for (int x = std::max(0, cx - reach); x <= std::min(m_w - 1, cx + reach); ++x)
                for (int i = m_head[index(x, y)]; i >= 0; i = m_next[i]) {
                    const double dx = m_points[i].x - q.x, dy = m_points[i].y - q.y;
                    const double d = dx * dx + dy * dy;
                    if (d < bestD)
                        bestD = d, best = i;
                }
        return best;
    }

private:
    int cellX(double x) const { return int(std::floor((x - m_x0) / m_cell)); }
    int cellY(double y) const { return int(std::floor((y - m_y0) / m_cell)); }
    size_t index(int x, int y) const { return size_t(y) * m_w + x; }

    const std::vector<cv::Point2d> &m_points;
    double m_cell, m_x0 = 0, m_y0 = 0;
    int m_w = 1, m_h = 1;
    std::vector<int> m_head, m_next;
};

double coneAngle(const cv::Vec3d &point, const Cone &cone) {
    const cv::Vec3d w = point - cone.apex;
    return std::acos(std::clamp(w.dot(cone.axis) / cv::norm(w), -1.0, 1.0)) * 180.0 / CV_PI;
}

double median(std::vector<double> &values) {
    if (values.empty())
        return 0;
    const auto middle = values.begin() + values.size() / 2;
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

struct Match {
    int left;       // index into the left peaks
    int line;
    cv::Vec3d point;
    double residual;
};

// One way of explaining a left chain: it is laser line `line`, and the right
// camera sees it as chain `rightChain`.
struct Candidate {
    int chain = -1, line = -1, rightChain = -1;
    double score = 0;
};

// Picks at most one candidate per chain so that the total score is highest
// and no two chosen ones contradict each other. Evenly fanned laser lines can
// be mistaken for their neighbours at another depth; what gives the mistake
// away is that it needs the same line, or the same right-hand chain, twice.
class Assignment {
public:
    Assignment(const std::vector<Candidate> &candidates, const std::vector<int> &rowMin,
               const std::vector<int> &rowMax)
        : m_candidates(candidates), m_rowMin(rowMin), m_rowMax(rowMax) {
        for (int i = 0; i < int(candidates.size()); ++i) {
            const int chain = candidates[i].chain;
            if (m_byChain.empty() || m_byChain.back().first != chain)
                m_byChain.emplace_back(chain, std::vector<int>());
            m_byChain.back().second.push_back(i);
        }
        // Strongest chains first: they pin the others down soonest.
        std::sort(m_byChain.begin(), m_byChain.end(), [&](const auto &a, const auto &b) {
            return best(a.second) > best(b.second);
        });
        m_remaining.assign(m_byChain.size() + 1, 0);
        for (int i = int(m_byChain.size()) - 1; i >= 0; --i)
            m_remaining[i] = m_remaining[i + 1] + best(m_byChain[i].second);
    }

    // Indexes into the candidate list.
    std::vector<int> solve() {
        std::vector<int> chosen;
        search(0, 0, chosen);
        return m_best;
    }

private:
    double best(const std::vector<int> &options) const {
        double top = 0;
        for (const int i : options)
            top = std::max(top, m_candidates[i].score);
        return top;
    }

    bool clash(const Candidate &a, const Candidate &b) const {
        if (a.line != b.line && a.rightChain != b.rightChain)
            return false;
        const int overlap = std::min(m_rowMax[a.chain], m_rowMax[b.chain]) - std::max(m_rowMin[a.chain], m_rowMin[b.chain]) + 1;
        const int shorter = std::min(m_rowMax[a.chain] - m_rowMin[a.chain], m_rowMax[b.chain] - m_rowMin[b.chain]) + 1;
        return overlap >= std::max(5, shorter * 3 / 10);
    }

    void search(size_t at, double total, std::vector<int> &chosen) {
        if (total + m_remaining[at] <= m_bestTotal || ++m_nodes > 200000)
            return;
        if (at == m_byChain.size()) {
            m_bestTotal = total;
            m_best = chosen;
            return;
        }
        std::vector<int> options = m_byChain[at].second;
        std::sort(options.begin(), options.end(), [&](int a, int b) { return m_candidates[a].score > m_candidates[b].score; });
        for (const int option : options) {
            bool free = true;
            for (const int other : chosen)
                if (clash(m_candidates[option], m_candidates[other])) {
                    free = false;
                    break;
                }
            if (!free)
                continue;
            chosen.push_back(option);
            search(at + 1, total + m_candidates[option].score, chosen);
            chosen.pop_back();
        }
        search(at + 1, total, chosen);  // or leave this chain unexplained
    }

    const std::vector<Candidate> &m_candidates;
    const std::vector<int> &m_rowMin, &m_rowMax;
    std::vector<std::pair<int, std::vector<int>>> m_byChain;
    std::vector<double> m_remaining;
    std::vector<int> m_best;
    double m_bestTotal = -1;
    int m_nodes = 0;
};

}  // namespace

LaserTriangulator::LaserTriangulator(const StereoCalibration &calibration) : m_rectifier(calibration) {}

LaserFrame LaserTriangulator::triangulate(const Peaks &left, const Peaks &right, int rows, LaserFamily &family,
                                          bool refine) const {
    LaserFrame frame;
    frame.leftPeaks = int(left.size());
    frame.rightPeaks = int(right.size());
    const int n = int(left.size()), m = int(right.size()), K = int(family.cones.size());
    if (n < minChain || m < minChain || K == 0)
        return frame;

    std::vector<cv::Point2f> leftPixels(n), rightPixels(m);
    for (int i = 0; i < n; ++i)
        leftPixels[i] = {left.x[i], float(left.row[i])};
    for (int i = 0; i < m; ++i)
        rightPixels[i] = {right.x[i], float(right.row[i])};
    std::vector<cv::Vec3d> rays;
    std::vector<cv::Point2d> leftRect, rightRect;
    m_rectifier.rays(leftPixels, rays);
    m_rectifier.rectify(leftPixels, false, leftRect);
    m_rectifier.rectify(rightPixels, true, rightRect);

    const PeakGrid grid(rightRect, 4.0);
    const Chains chains = linkRows(left, rows);
    const Chains rightChains = linkRows(right, rows);
    frame.slant = chains.slant;

    std::vector<std::vector<int>> members(chains.count);
    std::vector<int> rowMin(chains.count, rows), rowMax(chains.count, -1);
    for (int i = 0; i < n; ++i) {
        const int c = chains.id[i];
        members[c].push_back(i);
        rowMin[c] = std::min(rowMin[c], left.row[i]);
        rowMax[c] = std::max(rowMax[c], left.row[i]);
    }

    std::vector<double> depth(size_t(K) * n);
    std::vector<int> hit(size_t(K) * n);

    // One labelling pass: which cone explains each left chain, and the stereo
    // point of every peak that agrees with its chain's cone.
    auto pass = [&](double radius, std::vector<Match> &matches) {
        matches.clear();
        std::vector<int> votes(size_t(chains.count) * K, 0);
        std::vector<double> score(size_t(chains.count) * K, 0);
        for (int k = 0; k < K; ++k) {
            for (int i = 0; i < n; ++i) {
                const size_t at = size_t(k) * n + i;
                hit[at] = -1;
                const double t = intersect(rays[i], family.cones[k]);
                depth[at] = t;
                // Rays have unit depth, so the ray parameter is the depth.
                if (!(t > minDepth && t < maxDepth))
                    continue;
                const cv::Point2d predicted = m_rectifier.projectRight(rays[i] * t);
                const int j = grid.nearest(predicted, radius);
                hit[at] = j;
                if (j < 0)
                    continue;
                // A peak right where the cone says it should be counts for
                // more than one at the edge of the search radius.
                const double dx = rightRect[j].x - predicted.x, dy = rightRect[j].y - predicted.y;
                const size_t cell = size_t(chains.id[i]) * K + k;
                ++votes[cell];
                score[cell] += 1.0 - 0.5 * (dx * dx + dy * dy) / (radius * radius);
            }
        }

        // Every plausible explanation of every chain, then the set of them
        // that fits together best.
        std::vector<Candidate> candidates;
        std::vector<int> tally(rightChains.count, 0);
        for (int c = 0; c < chains.count; ++c) {
            int top = 0;
            for (int k = 0; k < K; ++k)
                top = std::max(top, votes[size_t(c) * K + k]);
            if (top < minChain || 2 * top < int(members[c].size()))
                continue;
            for (int k = 0; k < K; ++k) {
                const int v = votes[size_t(c) * K + k];
                if (v < minChain || 10 * v < 6 * top)
                    continue;
                // Which right-hand chain most of this explanation's peaks are on.
                int dominant = -1;
                for (const int i : members[c]) {
                    const int j = hit[size_t(k) * n + i];
                    if (j >= 0 && ++tally[rightChains.id[j]] > (dominant < 0 ? 0 : tally[dominant]))
                        dominant = rightChains.id[j];
                }
                for (const int i : members[c]) {
                    const int j = hit[size_t(k) * n + i];
                    if (j >= 0)
                        tally[rightChains.id[j]] = 0;
                }
                candidates.push_back({c, k, dominant, score[size_t(c) * K + k]});
            }
        }
        std::vector<int> label(chains.count, -1);
        Assignment assignment(candidates, rowMin, rowMax);
        for (const int i : assignment.solve())
            label[candidates[i].chain] = candidates[i].line;
        for (int i = 0; i < n; ++i) {
            const int k = label[chains.id[i]];
            if (k < 0)
                continue;
            const size_t at = size_t(k) * n + i;
            const int j = hit[at];
            if (j < 0)
                continue;
            // The right peak nearest the prediction sits on some image row;
            // slide along its chain to the left peak's rectified row.
            const double yl = leftRect[i].y, yj = rightRect[j].y;
            const int other = yl >= yj ? rightChains.next[j] : rightChains.prev[j];
            if (other < 0)
                continue;
            const double dy = rightRect[other].y - yj;
            const double w = std::abs(dy) > 1e-6 ? (yl - yj) / dy : 0.0;
            if (w < -0.25 || w > 1.25)
                continue;
            const double xr = rightRect[j].x + w * (rightRect[other].x - rightRect[j].x);
            const cv::Vec3d point = m_rectifier.triangulate(leftRect[i], xr);
            if (!(point[2] > minDepth && point[2] < maxDepth))
                continue;
            matches.push_back({i, k, point, cv::norm(point - rays[i] * depth[at])});
        }
    };

    auto pull = [&](const std::vector<Match> &matches, double rate) {
        for (int k = 0; k < K; ++k) {
            std::vector<double> angles;
            for (const auto &match : matches)
                if (match.line == k)
                    angles.push_back(coneAngle(match.point, family.cones[k]));
            if (angles.size() < 200)
                continue;
            const double target = median(angles);
            // The lasers drift by hundredths of a degree, never by half of one.
            if (std::abs(target - family.factory[k].halfAngle) < 0.5)
                family.cones[k].halfAngle += rate * (target - family.cones[k].halfAngle);
        }
    };

    std::vector<Match> matches;
    if (refine && !family.refined) {
        // First contact: a generous radius, then pull the cones onto the data.
        pass(coarseRadius, matches);
        pull(matches, 1.0);
        family.refined = matches.size() > 500;
    }
    pass(matchRadius, matches);
    if (refine && matches.size() > 500)
        pull(matches, 0.1);

    std::vector<double> residuals;
    for (const auto &match : matches) {
        if (match.residual > maxResidual)
            continue;
        frame.points.emplace_back(float(match.point[0]), float(match.point[1]), float(match.point[2]));
        frame.line.push_back(uint8_t(match.line));
        frame.strength.push_back(uint8_t(std::clamp(left.strength[match.left], 0.f, 255.f)));
        frame.pixels.push_back(leftPixels[match.left]);
        residuals.push_back(match.residual);
    }
    frame.residual = median(residuals);
    return frame;
}

}  // namespace raptor
