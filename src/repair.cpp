#include "repair.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace raptor {

namespace {

constexpr float Unknown = -1;  // distances are positive, so this marks "not measured"

float median(std::vector<float> &values) {
    if (values.empty())
        return Unknown;
    const auto middle = values.begin() + values.size() / 2;
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

// Where the vessel is looked at from, and which way is up.
struct View {
    cv::Vec3f centre, e1, e2, up;

    void setUp(const cv::Vec3f &direction) {
        up = cv::normalize(direction);
        const cv::Vec3f helper = std::abs(up[0]) < 0.9f ? cv::Vec3f(1, 0, 0) : cv::Vec3f(0, 1, 0);
        e1 = cv::normalize(helper - up * helper.dot(up));
        e2 = up.cross(e1);
    }
};

// Directions from the centre on an even grid: columns go round the vessel,
// rows run from straight up (row 0) to straight down.
struct Grid {
    int columns = 0, rows = 0;
    float step = 0;  // radians per cell, both ways

    cv::Vec3f direction(const View &view, int x, int y) const {
        const float theta = (x + 0.5f) * step, phi = (y + 0.5f) * step;
        return (view.e1 * std::cos(theta) + view.e2 * std::sin(theta)) * std::sin(phi) + view.up * std::cos(phi);
    }
    bool cell(const View &view, const cv::Vec3f &unit, int &x, int &y) const {
        const float phi = std::acos(std::clamp(unit.dot(view.up), -1.f, 1.f));
        float theta = std::atan2(unit.dot(view.e2), unit.dot(view.e1));
        if (theta < 0)
            theta += float(2 * CV_PI);
        x = std::min(columns - 1, int(theta / step));
        y = std::min(rows - 1, int(phi / step));
        return true;
    }
};

// The grid joins up sideways (0 and 360 degrees are neighbours); pad it with
// its own far side so that image operations see across the join.
cv::Mat wrapped(const cv::Mat &grid, int pad, int extraRows = 0, int extraValue = 0) {
    cv::Mat sideways, out;
    cv::copyMakeBorder(grid, sideways, 0, 0, pad, pad, cv::BORDER_WRAP);
    cv::copyMakeBorder(sideways, out, extraRows, extraRows, 0, 0, cv::BORDER_CONSTANT, cv::Scalar(extraValue));
    return out;
}

cv::Mat unwrapped(const cv::Mat &padded, int pad, int extraRows = 0) {
    return padded(cv::Rect(pad, extraRows, padded.cols - 2 * pad, padded.rows - 2 * extraRows)).clone();
}

// Distance, in cells, from every cell to the nearest set cell of `mask`.
// `beyond` says whether the space past the top and bottom rows counts as set.
cv::Mat1f distanceTo(const cv::Mat1b &mask, int reach, bool beyond = false) {
    const int pad = std::min(mask.cols, reach + 2);
    cv::Mat inverse;
    cv::bitwise_not(wrapped(mask, pad, reach + 2, beyond ? 255 : 0), inverse);
    // Nothing set at all would leave the transform without a zero to measure from.
    if (cv::countNonZero(inverse) == int(inverse.total()))
        return cv::Mat1f(mask.size(), float(reach + 2));
    cv::Mat distance;
    cv::distanceTransform(inverse, distance, cv::DIST_L2, cv::DIST_MASK_PRECISE);
    return unwrapped(distance, pad, reach + 2);
}

// Fills gaps narrower than 2 x radius: grow by the radius, then shrink back.
// Past the top and bottom rows there is open space, so the vessel's mouth,
// however small it is on the grid, is never bridged.
cv::Mat1b closed(const cv::Mat1b &mask, int radius) {
    const cv::Mat1b grown = distanceTo(mask, radius) <= float(radius);
    cv::Mat1b empty;
    cv::bitwise_not(grown, empty);
    return distanceTo(empty, radius, true) > float(radius);
}

// The typical distance of a wall face in each row, as a round vessel would
// have it: the median around the vessel. Rows with too little measured to
// say take their value from the others, continued along their trend.
std::vector<float> profile(const cv::Mat1f &distance) {
    std::vector<float> rowValue(distance.rows, Unknown);
    std::vector<std::vector<float>> known(distance.rows);
    size_t fullest = 0;
    for (int y = 0; y < distance.rows; ++y) {
        for (int x = 0; x < distance.cols; ++x)
            if (distance(y, x) > 0)
                known[y].push_back(distance(y, x));
        fullest = std::max(fullest, known[y].size());
    }
    const size_t enough = std::max<size_t>(8, fullest / 4);
    std::vector<int> trusted;
    for (int y = 0; y < distance.rows; ++y)
        if (known[y].size() >= enough) {
            rowValue[y] = median(known[y]);
            trusted.push_back(y);
        }
    if (trusted.empty())
        return rowValue;

    // Between trusted rows: a straight line from one to the next.
    for (size_t k = 0; k + 1 < trusted.size(); ++k) {
        const int from = trusted[k], to = trusted[k + 1];
        for (int y = from + 1; y < to; ++y) {
            const float w = float(y - from) / float(to - from);
            rowValue[y] = rowValue[from] * (1 - w) + rowValue[to] * w;
        }
    }
    // Past the first and last: carry on with the slope of the nearest few.
    auto carryOn = [&](int edge, int direction) {
        const int span = std::min<int>(4, int(trusted.size()) - 1);
        float slope = 0;
        if (span > 0) {
            const size_t at = direction < 0 ? 0 : trusted.size() - 1;
            const int other = trusted[direction < 0 ? at + span : at - span];
            slope = (rowValue[edge] - rowValue[other]) / float(edge - other);
        }
        for (int y = edge + direction; y >= 0 && y < distance.rows; y += direction)
            rowValue[y] = std::max(1.0f, rowValue[edge] + slope * float(y - edge));
    };
    carryOn(trusted.front(), -1);
    carryOn(trusted.back(), 1);
    return rowValue;
}

// Spreads the measured values smoothly over the unmeasured cells of `within`:
// each ends up the average of its neighbours, the way a soap film spans a
// frame. Cells outside `within` are simply not there.
void spread(cv::Mat1f &value, const cv::Mat1b &measured, const cv::Mat1b &within) {
    struct Cell {
        int x, y;
    };
    std::vector<Cell> open;
    for (int y = 0; y < value.rows; ++y)
        for (int x = 0; x < value.cols; ++x)
            if (within(y, x) && !measured(y, x)) {
                open.push_back({x, y});
                value(y, x) = 0;
            }
    if (open.empty())
        return;
    const float relax = 1.85f;
    for (int pass = 0; pass < 900; ++pass) {
        float largest = 0;
        for (const Cell &c : open) {
            float sum = 0;
            int count = 0;
            const int left = (c.x + value.cols - 1) % value.cols, right = (c.x + 1) % value.cols;
            for (const auto &[nx, ny] : {std::pair{left, c.y}, {right, c.y}, {c.x, c.y - 1}, {c.x, c.y + 1}}) {
                if (ny < 0 || ny >= value.rows || !within(ny, nx))
                    continue;
                sum += value(ny, nx);
                ++count;
            }
            if (!count)
                continue;
            const float change = relax * (sum / count - value(c.y, c.x));
            value(c.y, c.x) += change;
            largest = std::max(largest, std::abs(change));
        }
        if (largest < 2e-4f)
            break;
    }
}

struct Sample {
    cv::Vec3f position;
    bool outer;
};

// How unevenly the outer face sits around the axis: zero for a perfectly
// round vessel seen from a point on its axis.
double unevenness(const std::vector<Sample> &samples, const View &view) {
    const int bins = 120;
    std::vector<double> n(bins, 0), sum(bins, 0), squares(bins, 0);
    for (const Sample &s : samples) {
        if (!s.outer)
            continue;
        const cv::Vec3f d = s.position - view.centre;
        const double r = cv::norm(d);
        const int bin = std::min(bins - 1, int(std::acos(std::clamp(d.dot(view.up) / r, -1.0, 1.0)) / CV_PI * bins));
        n[bin] += 1, sum[bin] += r, squares[bin] += r * r;
    }
    double cost = 0, total = 0;
    for (int b = 0; b < bins; ++b)
        if (n[b] > 3) {
            cost += squares[b] - sum[b] * sum[b] / n[b];
            total += n[b];
        }
    return total > 0 ? cost / total : 0;
}

// Nudges the centre and the tilt of the axis to where the vessel is roundest.
void findAxisOfRevolution(const std::vector<Sample> &samples, View &view) {
    const View start = view;
    float moveStep = 2.0f, tiltStep = 0.02f;
    double best = unevenness(samples, view);
    // On something that is not round at all the search could wander off for
    // good; a real axis is never far from where the vessel stands.
    for (int round = 0; round < 300 && moveStep > 0.02f; ++round) {
        bool improved = false;
        for (int parameter = 0; parameter < 4; ++parameter)
            for (const float sign : {1.f, -1.f}) {
                View trial = view;
                if (parameter == 0)
                    trial.centre += view.e1 * (sign * moveStep);
                else if (parameter == 1)
                    trial.centre += view.e2 * (sign * moveStep);
                else
                    trial.setUp(view.up + (parameter == 2 ? view.e1 : view.e2) * (sign * tiltStep));
                const double cost = unevenness(samples, trial);
                if (cost < best) {
                    best = cost;
                    view = trial;
                    improved = true;
                }
            }
        if (!improved) {
            moveStep *= 0.5f;
            tiltStep *= 0.5f;
        }
    }
    if (cv::norm(view.centre - start.centre) > 25 || view.up.dot(start.up) < 0.95f)
        view = start;
}

// The solid between the two faces over the cells of `label` in `labels`.
Piece solid(const cv::Mat1i &labels, int label, const cv::Mat1f &outer, const cv::Mat1f &inner, const Grid &grid,
            const View &view) {
    Piece piece;
    Mesh &mesh = piece.mesh;
    std::map<int, uint32_t> index;  // cell -> its vertex on the outer face
    std::vector<int> cells;
    auto in = [&](int x, int y) { return y >= 0 && y < labels.rows && labels(y, x) == label; };
    auto vertex = [&](int x, int y) {
        const int cell = y * labels.cols + x;
        const auto [it, fresh] = index.try_emplace(cell, uint32_t(cells.size()));
        if (fresh)
            cells.push_back(cell);
        return it->second;
    };

    struct Quad {
        uint32_t a, b, c, d;
    };
    std::vector<Quad> quads;
    for (int y = 0; y + 1 < labels.rows; ++y)
        for (int x = 0; x < labels.cols; ++x) {
            const int next = (x + 1) % labels.cols;
            if (in(x, y) && in(next, y) && in(next, y + 1) && in(x, y + 1))
                quads.push_back({vertex(x, y), vertex(next, y), vertex(next, y + 1), vertex(x, y + 1)});
        }
    if (quads.empty())
        return piece;

    const uint32_t count = uint32_t(cells.size());
    mesh.vertices.resize(2 * size_t(count));
    for (uint32_t i = 0; i < count; ++i) {
        const int x = cells[i] % labels.cols, y = cells[i] / labels.cols;
        const cv::Vec3f direction = grid.direction(view, x, y);
        mesh.vertices[i] = view.centre + direction * outer(y, x);
        mesh.vertices[count + i] = view.centre + direction * inner(y, x);
    }

    // Which way round a quad has to be listed for its face to look outwards.
    const Quad &first = quads.front();
    const cv::Vec3f normal = (mesh.vertices[first.b] - mesh.vertices[first.a]).cross(mesh.vertices[first.c] - mesh.vertices[first.a]);
    const bool flip = normal.dot(mesh.vertices[first.a] - view.centre) < 0;

    // Every edge of the outer face, with how many triangles use it: the ones
    // used once run along the piece's rim, where a wall has to close it.
    struct Edge {
        uint32_t from, to;
        int uses = 0;
    };
    std::map<std::pair<uint32_t, uint32_t>, Edge> edges;
    auto outerTriangle = [&](uint32_t a, uint32_t b, uint32_t c) {
        if (flip)
            std::swap(b, c);
        mesh.triangles.push_back({a, b, c});
        mesh.triangles.push_back({count + a, count + c, count + b});  // the inner face looks the other way
        const cv::Vec3f &p = mesh.vertices[a], &q = mesh.vertices[b], &r = mesh.vertices[c];
        piece.area += 0.5f * float(cv::norm((q - p).cross(r - p)));
        const uint32_t corner[3] = {a, b, c};
        for (int k = 0; k < 3; ++k) {
            const uint32_t from = corner[k], to = corner[(k + 1) % 3];
            Edge &edge = edges[{std::min(from, to), std::max(from, to)}];
            edge.from = from, edge.to = to;
            ++edge.uses;
        }
    };
    for (const Quad &q : quads) {
        outerTriangle(q.a, q.b, q.c);
        outerTriangle(q.a, q.c, q.d);
    }
    for (const auto &[key, edge] : edges) {
        if (edge.uses != 1)
            continue;
        mesh.triangles.push_back({edge.to, edge.from, count + edge.from});
        mesh.triangles.push_back({edge.to, count + edge.from, count + edge.to});
    }

    double volume = 0;
    for (const auto &t : mesh.triangles)
        volume += double(mesh.vertices[t[0]].dot(mesh.vertices[t[1]].cross(mesh.vertices[t[2]]))) / 6;
    piece.volume = float(std::abs(volume));
    return piece;
}

}  // namespace

Repair findMissingPieces(const PointCloud &cloud, const RepairOptions &options) {
    Repair repair;
    const auto base = cloud.base() ? cloud.base() : cloud.findBase(options.minSupport);
    if (!base) {
        repair.problem = "Stand the piece on a flat surface and scan some of that surface with it.";
        return repair;
    }

    // The vessel's own points: enough frames behind them, clear of the base.
    const auto &positions = cloud.positions();
    const auto &normals = cloud.normals();
    std::vector<uint32_t> points;
    cv::Vec3d sum(0, 0, 0);
    std::vector<float> heights;
    for (uint32_t i = 0; i < positions.size(); ++i) {
        const float height = base->height(positions[i]);
        if (cloud.support(i) < options.minSupport || height < 1.0f)
            continue;
        points.push_back(i);
        sum += cv::Vec3d(positions[i]);
        heights.push_back(height);
    }
    if (points.size() < 5000) {
        repair.problem = "There is too little of the piece in the scan yet.";
        return repair;
    }
    std::vector<float> sorted = heights;
    const size_t top = sorted.size() - 1 - sorted.size() / 200;
    std::nth_element(sorted.begin(), sorted.begin() + top, sorted.end());
    const float tall = sorted[top];

    // Look from inside the vessel: above the middle of its footprint, a
    // little over half way up.
    View view;
    view.setUp(base->normal);
    const cv::Vec3f mean = cv::Vec3f(sum / double(points.size()));
    view.centre = mean + view.up * (0.55f * tall - base->height(mean));

    std::vector<Sample> samples;
    samples.reserve(points.size());
    for (const uint32_t i : points) {
        const cv::Vec3f outward = cv::normalize(positions[i] - view.centre);
        const float facing = normals[i].dot(outward);
        // Faces seen edge-on (the rim, the break itself) belong to neither.
        if (std::abs(facing) > 0.2f)
            samples.push_back({positions[i], facing > 0});
    }
    if (options.shape == Shape::Round) {
        std::vector<Sample> few;
        const size_t stride = std::max<size_t>(1, samples.size() / 30000);
        for (size_t i = 0; i < samples.size(); i += stride)
            few.push_back(samples[i]);
        findAxisOfRevolution(few, view);
    }

    // Distance of both faces along every direction.
    std::vector<float> reach;
    for (size_t i = 0; i < samples.size(); i += std::max<size_t>(1, samples.size() / 20000))
        reach.push_back(float(cv::norm(samples[i].position - view.centre)));
    const float typical = median(reach);
    Grid grid;
    grid.rows = std::clamp(int(CV_PI / (0.45f / typical)), 180, 1024);
    grid.columns = 2 * grid.rows;
    grid.step = float(CV_PI) / grid.rows;
    const float arc = typical * grid.step;  // millimetres per cell at the typical distance

    cv::Mat1f outerSum(grid.rows, grid.columns, 0.f), innerSum(grid.rows, grid.columns, 0.f);
    cv::Mat1f outerCount(grid.rows, grid.columns, 0.f), innerCount(grid.rows, grid.columns, 0.f);
    // How far above the centre the wall was seen to reach, column by column.
    std::vector<float> highest(grid.columns, -1e9f);
    for (const Sample &s : samples) {
        const cv::Vec3f d = s.position - view.centre;
        const float r = float(cv::norm(d));
        int x, y;
        grid.cell(view, d / r, x, y);
        // Towards straight up and straight down the columns crowd together,
        // so one measured point there stands for several of them.
        const float squeeze = std::max(0.02f, std::sin((y + 0.5f) * grid.step));
        const int span = std::min(grid.columns / 8, int(0.5f / squeeze));
        for (int k = -span; k <= span; ++k) {
            const int column = (x + k + grid.columns) % grid.columns;
            (s.outer ? outerSum : innerSum)(y, column) += r;
            (s.outer ? outerCount : innerCount)(y, column) += 1;
            highest[column] = std::max(highest[column], d.dot(view.up));
        }
    }
    cv::Mat1f outer(grid.rows, grid.columns, Unknown), inner(grid.rows, grid.columns, Unknown);
    cv::Mat1b covered(grid.rows, grid.columns, uchar(0));
    std::vector<float> walls;
    for (int y = 0; y < grid.rows; ++y)
        for (int x = 0; x < grid.columns; ++x) {
            if (outerCount(y, x) > 0)
                outer(y, x) = outerSum(y, x) / outerCount(y, x);
            if (innerCount(y, x) > 0)
                inner(y, x) = innerSum(y, x) / innerCount(y, x);
            covered(y, x) = (outer(y, x) > 0 || inner(y, x) > 0) ? 255 : 0;
            if (outer(y, x) > 0 && inner(y, x) > 0 && outer(y, x) > inner(y, x))
                walls.push_back(outer(y, x) - inner(y, x));
        }
    repair.thicknessMeasured = walls.size() > 200;
    repair.thickness = repair.thicknessMeasured ? median(walls) : 5.0f;

    // The lasers leave fine stripes of unmeasured cells between passes; those
    // are not breaks.
    covered = closed(covered, std::max(2, int(std::lround(1.2f / arc))));

    // Where the vessel's wall runs, including where it is missing.
    cv::Mat1b vessel(grid.rows, grid.columns, uchar(0));
    if (options.shape == Shape::Round) {
        // The rim runs level: a row belongs to the vessel all the way round
        // as soon as a fair part of it is there.
        for (int y = 0; y < grid.rows; ++y)
            if (cv::countNonZero(covered.row(y)) * 5 >= grid.columns)
                vessel.row(y).setTo(255);
    } else {
        // The rim is bridged from one side of a gap to the other.
        vessel = closed(covered, std::max(3, int(std::lround(0.5f * options.maxGap / arc))));
    }
    // Next to the poles a cell is a sliver; nothing sensible is built there.
    const int polar = std::max(2, int(0.05f / grid.step));
    vessel.rowRange(0, polar).setTo(0);
    vessel.rowRange(grid.rows - polar, grid.rows).setTo(0);
    cv::bitwise_or(vessel, covered, vessel);

    // The rim: how high the wall reaches above the centre, column by column.
    // Where the top of a column is missing, the height is carried across
    // from the intact rim on either side.
    std::vector<float> rim(grid.columns, Unknown);
    for (int x = 0; x < grid.columns; ++x) {
        int topRow = 0;
        while (topRow < grid.rows && !vessel(topRow, x))
            ++topRow;
        if (topRow + 1 >= grid.rows)
            continue;
        // Intact means the wall was really measured at the top of the column.
        const bool measured = outer(topRow, x) > 0 || inner(topRow, x) > 0 || outer(topRow + 1, x) > 0 || inner(topRow + 1, x) > 0;
        if (measured && highest[x] > -1e8f)
            rim[x] = highest[x];
    }
    {
        // A column cut by the edge of a break may show only a sliver of rim,
        // or none; take each height from its intact neighbours as well.
        const std::vector<float> raw = rim;
        for (int x = 0; x < grid.columns; ++x) {
            if (raw[x] == Unknown)
                continue;
            std::vector<float> near;
            for (int k = -4; k <= 4; ++k) {
                const float value = raw[(x + k + grid.columns) % grid.columns];
                if (value != Unknown)
                    near.push_back(value);
            }
            rim[x] = median(near);
        }
    }
    {
        std::vector<int> intact;
        for (int x = 0; x < grid.columns; ++x)
            if (rim[x] != Unknown)
                intact.push_back(x);
        for (size_t k = 0; k < intact.size(); ++k) {
            const int from = intact[k], to = intact[(k + 1) % intact.size()];
            const int gap = (to - from + grid.columns) % grid.columns;
            for (int step = 1; step < gap; ++step) {
                const float w = float(step) / float(gap);
                rim[(from + step) % grid.columns] = rim[from] * (1 - w) + rim[to] * w;
            }
        }
    }

    // Continue both faces across the gaps: the round profile, plus whatever
    // the wall around each gap deviates from it by, spread smoothly across.
    // The top of the wall, seen from below and inside, counts as outer face
    // too, and meets the wall proper at a sharp corner. Leave it out here:
    // the wall is continued as if it went on upwards, and cut at the rim later.
    cv::Mat1f outerWall = outer.clone();
    for (int y = 0; y < grid.rows; ++y) {
        const float cosine = std::cos((y + 0.5f) * grid.step);
        for (int x = 0; x < grid.columns; ++x)
            if (outer(y, x) > 0 && rim[x] != Unknown && outer(y, x) * cosine >= rim[x] - 0.35f)
                outerWall(y, x) = Unknown;
    }
    // Carry each column's wall on upwards for a few rows, along its own
    // slope. Otherwise the rows at the corner would hold wall where the
    // vessel is narrow and nothing where it is wide, and what a "typical"
    // distance is there would be decided by the narrow part alone.
    for (int x = 0; x < grid.columns; ++x) {
        int top = 0;
        while (top < grid.rows && outerWall(top, x) <= 0)
            ++top;
        const int below = top + 4;
        // Only where the wall ends in a rim: at the edge of a break there is
        // nothing measured above it, and the gap is filled in another way.
        if (top == 0 || below >= grid.rows || outerWall(below, x) <= 0 || outer(top - 1, x) <= 0)
            continue;
        const float slope = (outerWall(top, x) - outerWall(below, x)) / float(top - below);
        for (int y = top - 1; y >= std::max(0, top - 12); --y)
            outerWall(y, x) = outerWall(top, x) + slope * float(y - top);
    }
    const std::vector<float> outerProfile = profile(outerWall);
    std::vector<float> innerProfile = profile(inner);
    for (int y = 0; y < grid.rows; ++y)
        if (innerProfile[y] <= 0 && outerProfile[y] > 0)
            innerProfile[y] = outerProfile[y] - repair.thickness;
    auto continued = [&](const cv::Mat1f &face, const std::vector<float> &rowValue) {
        cv::Mat1f deviation(grid.rows, grid.columns, 0.f);
        cv::Mat1b measured(grid.rows, grid.columns, uchar(0));
        for (int y = 0; y < grid.rows; ++y)
            for (int x = 0; x < grid.columns; ++x)
                if (face(y, x) > 0 && rowValue[y] > 0) {
                    deviation(y, x) = face(y, x) - rowValue[y];
                    measured(y, x) = 255;
                }
        spread(deviation, measured, vessel);
        cv::Mat1f whole(grid.rows, grid.columns, Unknown);
        for (int y = 0; y < grid.rows; ++y)
            for (int x = 0; x < grid.columns; ++x)
                if (vessel(y, x) && rowValue[y] > 0)
                    whole(y, x) = rowValue[y] + deviation(y, x);
        return whole;
    };
    const cv::Mat1f outerWhole = continued(outerWall, outerProfile);
    cv::Mat1f innerWhole = continued(inner, innerProfile);

    // A piece is the gap, less the seam all round where it meets the vessel,
    // and no higher than the rim.
    const int seamCells = int(std::ceil(options.seam / arc)) + 2;
    const cv::Mat1f toVessel = distanceTo(covered, seamCells);
    cv::Mat1f outerPiece = outerWhole.clone();
    cv::Mat1b missing(grid.rows, grid.columns, uchar(0));
    for (int y = 0; y < grid.rows; ++y) {
        const float cosine = std::cos((y + 0.5f) * grid.step);
        for (int x = 0; x < grid.columns; ++x) {
            if (!vessel(y, x) || covered(y, x) || outerWhole(y, x) <= 0)
                continue;
            // Measured from the edge of the nearest measured cell, not its
            // middle, so the seam is never narrower than asked for.
            if ((toVessel(y, x) - 0.5f) * outerWhole(y, x) * grid.step < options.seam)
                continue;
            if (innerWhole(y, x) <= 0)
                innerWhole(y, x) = outerWhole(y, x) - std::max(1.0f, repair.thickness);
            if (rim[x] != Unknown && cosine > 0.02f) {
                // Looking up past the rim there is no wall at all; just below
                // it, the wall's top is its outer face.
                if (innerWhole(y, x) * cosine >= rim[x] - 0.05f)
                    continue;
                outerPiece(y, x) = std::min(outerPiece(y, x), rim[x] / cosine);
            }
            // A wall has to have some thickness to be printed.
            if (innerWhole(y, x) > 1 && outerPiece(y, x) - innerWhole(y, x) >= 0.8f)
                missing(y, x) = 255;
        }
    }
    // Keep only what is at least two cells wide everywhere: thinner slivers
    // cannot be built into a solid.
    {
        const int pad = 2;
        // Shrink and grow with mirrored anchors: with one anchor for both,
        // an even-sized element moves everything over by a cell.
        const cv::Mat square = cv::Mat::ones(2, 2, CV_8U);
        cv::Mat shrunk, opened;
        cv::erode(wrapped(missing, pad), shrunk, square, cv::Point(1, 1));
        cv::dilate(shrunk, opened, square, cv::Point(0, 0));
        missing = unwrapped(opened, pad);
    }

    cv::Mat1i labels;
    const int count = cv::connectedComponents(missing, labels, 4, CV_32S);
    // Gaps that straddle the 0/360 join are one gap.
    std::vector<int> same(count);
    std::iota(same.begin(), same.end(), 0);
    auto root = [&](int label) {
        while (same[label] != label)
            label = same[label] = same[same[label]];
        return label;
    };
    for (int y = 0; y < grid.rows; ++y) {
        const int a = labels(y, 0), b = labels(y, grid.columns - 1);
        if (a > 0 && b > 0)
            same[root(a)] = root(b);
    }
    for (int y = 0; y < grid.rows; ++y)
        for (int x = 0; x < grid.columns; ++x)
            if (labels(y, x) > 0)
                labels(y, x) = root(labels(y, x));

    for (int label = 1; label < count; ++label) {
        if (root(label) != label)
            continue;
        Piece piece = solid(labels, label, outerPiece, innerWhole, grid, view);
        if (piece.area >= options.minArea && !piece.mesh.triangles.empty())
            repair.pieces.push_back(std::move(piece));
    }
    std::sort(repair.pieces.begin(), repair.pieces.end(), [](const Piece &a, const Piece &b) { return a.area > b.area; });
    if (repair.pieces.size() > 16)
        repair.pieces.resize(16);
    return repair;
}

}  // namespace raptor
