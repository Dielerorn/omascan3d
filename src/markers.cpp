#include "markers.h"

#include <algorithm>
#include <cmath>
#include <map>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace raptor {

namespace {

double sample(const cv::Mat &image, double x, double y) {
    const int x0 = int(std::floor(x)), y0 = int(std::floor(y));
    if (x0 < 0 || y0 < 0 || x0 + 1 >= image.cols || y0 + 1 >= image.rows)
        return 0;
    const double fx = x - x0, fy = y - y0;
    const uint8_t *a = image.ptr<uint8_t>(y0) + x0, *b = image.ptr<uint8_t>(y0 + 1) + x0;
    return (a[0] * (1 - fx) + a[1] * fx) * (1 - fy) + (b[0] * (1 - fx) + b[1] * fx) * fy;
}

// Finds the disc's rim to a fraction of a pixel: along rays from the centre,
// the place where the brightness falls through half way between the lit disc
// and its surroundings. A laser line running into the disc has no such fall
// along its own direction, so those rays simply contribute nothing, and the
// ellipse through the remaining rim points is the disc alone.
// `ellipse` comes in as the first estimate, in image coordinates, and leaves
// as the refined disc; the result says whether there was enough rim to refine
// it by. A faint dot has a faint rim, so for one the fall that counts is a
// share of the dot's own brightness.
bool refineDisc(const cv::Mat &image, cv::RotatedRect &ellipse, Blob &blob, bool faint = false) {
    cv::Point2d centre(ellipse.center.x, ellipse.center.y);
    const int rays = 72;
    bool refined = false;
    for (int round = 0; round < 2; ++round) {
        const double angle = ellipse.angle * CV_PI / 180.0, ca = std::cos(angle), sa = std::sin(angle);
        const double a = std::max(1.0, 0.5 * ellipse.size.width), b = std::max(1.0, 0.5 * ellipse.size.height);
        const double inside = sample(image, centre.x, centre.y);
        const double fall = faint ? std::max(15.0, 0.3 * inside) : 40.0;
        std::vector<cv::Point2f> rim;
        for (int i = 0; i < rays; ++i) {
            const double theta = 2 * CV_PI * i / rays, dx = std::cos(theta), dy = std::sin(theta);
            // Where the current ellipse puts the rim in this direction.
            const double u = (dx * ca + dy * sa) / a, v = (-dx * sa + dy * ca) / b;
            const double expected = 1.0 / std::sqrt(u * u + v * v);
            const double from = std::max(1.0, expected - 4), to = expected + 4;
            // The surroundings just past the rim set the half-way level.
            const double outside = sample(image, centre.x + dx * (to + 2), centre.y + dy * (to + 2));
            const double half = 0.5 * (inside + outside);
            if (inside - outside < fall || sample(image, centre.x + dx * from, centre.y + dy * from) < half)
                continue;
            double previous = sample(image, centre.x + dx * from, centre.y + dy * from);
            for (double r = from + 0.5; r <= to; r += 0.5) {
                const double value = sample(image, centre.x + dx * r, centre.y + dy * r);
                if (value < half) {
                    const double edge = r - 0.5 + 0.5 * (previous - half) / std::max(1e-6, previous - value);
                    rim.emplace_back(float(centre.x + dx * edge), float(centre.y + dy * edge));
                    break;
                }
                previous = value;
            }
        }
        if (rim.size() < size_t(rays / 3))
            return refined;  // too little rim to trust; keep the estimate so far
        // A line grazing the disc pushes a whole arc of rim points outwards.
        // Look for the ellipse most rim points agree on, from small random
        // samples, then fit it to the points that agree.
        auto miss = [](const cv::RotatedRect &e, const cv::Point2f &p) {
            const double fa = e.angle * CV_PI / 180.0, fca = std::cos(fa), fsa = std::sin(fa);
            const double ra = std::max(1.0, 0.5 * e.size.width), rb = std::max(1.0, 0.5 * e.size.height);
            const double px = p.x - e.center.x, py = p.y - e.center.y;
            const double u = (px * fca + py * fsa) / ra, v = (-px * fsa + py * fca) / rb;
            return std::abs(std::sqrt(u * u + v * v) - 1) * std::sqrt(ra * rb);  // pixels, to first order
        };
        cv::RNG random(uint64(rim.size()) * 7919 + uint64(centre.x * 16) + round);
        std::vector<cv::Point2f> agreed;
        for (int attempt = 0; attempt < 32; ++attempt) {
            std::vector<cv::Point2f> few;
            for (int k = 0; k < 6; ++k)
                few.push_back(rim[size_t(random.uniform(0, int(rim.size())))]);
            const cv::RotatedRect guess = cv::fitEllipse(few);
            const double scale = std::sqrt(double(guess.size.width) * guess.size.height) / (2 * std::sqrt(a * b));
            if (!(scale > 0.6 && scale < 1.6))
                continue;
            std::vector<cv::Point2f> close;
            for (const auto &p : rim)
                if (miss(guess, p) < 0.4)
                    close.push_back(p);
            if (close.size() > agreed.size())
                agreed.swap(close);
        }
        if (agreed.size() < size_t(rays / 3))
            return refined;
        cv::RotatedRect fit = cv::fitEllipse(agreed);
        // One more pass with the settled ellipse picks up rim points the
        // sample missed and drops any that only fitted it by chance.
        agreed.clear();
        for (const auto &p : rim)
            if (miss(fit, p) < 0.4)
                agreed.push_back(p);
        if (agreed.size() < size_t(rays / 3))
            return refined;
        fit = cv::fitEllipse(agreed);
        if (!(fit.size.width > 0 && fit.size.height > 0) ||
            cv::norm(cv::Point2d(fit.center.x, fit.center.y) - centre) > 3)
            return refined;
        ellipse = fit;
        centre = cv::Point2d(fit.center.x, fit.center.y);
        blob.x = centre.x;
        blob.y = centre.y;
        blob.radius = 0.25 * (fit.size.width + fit.size.height);
        refined = true;
    }
    return refined;
}

// The brightness in the middle of the values sampled round an ellipse `scale`
// times the size of `disc`.
double levelAround(const cv::Mat &image, const cv::RotatedRect &disc, double scale, int count = 36) {
    const double angle = disc.angle * CV_PI / 180.0, ca = std::cos(angle), sa = std::sin(angle);
    const double a = scale * std::max(1.0, 0.5 * disc.size.width), b = scale * std::max(1.0, 0.5 * disc.size.height);
    std::vector<double> values;
    for (int k = 0; k < count; ++k) {
        const double theta = 2 * CV_PI * k / count, u = a * std::cos(theta), v = b * std::sin(theta);
        values.push_back(sample(image, disc.center.x + u * ca - v * sa, disc.center.y + u * sa + v * ca));
    }
    std::nth_element(values.begin(), values.begin() + count / 2, values.end());
    return values[count / 2];
}

// Tells a faint marker dot from the other small bright things in a scan: the
// glint on a metal eyelet, the sparkle where a laser line meets an edge. A dot
// is a disc with a black ring round it on a surface lighter than the ring, so
// just outside the rim it is dark, well under the disc, and a little further
// out it is lighter again. The middle value round each circle is used, which
// a laser line across the dot does not move.
bool hasRing(const cv::Mat &image, const cv::RotatedRect &disc, int black) {
    const double shorter = std::max(1.0, 0.5 * std::min(disc.size.width, disc.size.height));
    // The ring starts at the rim; stay clear of the rim's soft edge, which on
    // a small disc is a larger share of its size.
    const double inRing = std::min(1.35, std::max(1.2, 1 + 2.5 / shorter));
    const double inside = levelAround(image, disc, 0.5, 12);
    const double ring = levelAround(image, disc, inRing), beyond = levelAround(image, disc, 1.95);
    return ring < black + 0.5 * (inside - black) && beyond - ring >= std::max(2.0, 0.25 * (beyond - black));
}

// How bright a pixel of the half-size picture must be to count as part of a
// shining dot. `ceiling` is enough anywhere. Where the surroundings are dark,
// a dot that throws back only a little light (far off, at a steep angle, or
// under a film of scanning spray) still stands well clear of them, and twice
// their brightness will do, down to a floor that keeps the glow beside a
// laser line narrow enough for the opening to remove.
cv::Mat shineLevel(const cv::Mat &half, int ceiling, int &black) {
    cv::Mat small, around;
    cv::resize(half, small, cv::Size(), 0.25, 0.25, cv::INTER_AREA);
    // The middle value over a patch much wider than a dot is the surface the
    // dots sit on; the lines and the dots themselves do not move it.
    cv::medianBlur(small, around, 21);
    int histogram[256] = {};
    for (int y = 0; y < small.rows; ++y) {
        const uint8_t *row = small.ptr<uint8_t>(y);
        for (int x = 0; x < small.cols; ++x)
            ++histogram[row[x]];
    }
    // The sensor's reading in the dark: the darkest fiftieth of the picture.
    black = 0;
    for (int below = histogram[0]; black < 255 && below < int(small.total()) / 50; below += histogram[++black]) {
    }
    for (int y = 0; y < around.rows; ++y) {
        uint8_t *row = around.ptr<uint8_t>(y);
        for (int x = 0; x < around.cols; ++x)
            row[x] = uint8_t(std::min(ceiling, black + std::max(28, 2 * (row[x] - black) + 8)));
    }
    cv::Mat level;
    cv::resize(around, level, half.size(), 0, 0, cv::INTER_LINEAR);
    return level;
}

// Adds the dots that shine too weakly for the fixed level. They are looked
// for at half size, measured at full size, and only taken when the rim could
// be measured and the black ring is there.
void addFaintMarkers(const cv::Mat &image, int ceiling, std::vector<Blob> &blobs) {
    cv::Mat half, mask, core, labels, stats, centroids;
    cv::resize(image, half, cv::Size(), 0.5, 0.5, cv::INTER_AREA);
    int black = 0;
    cv::compare(half, shineLevel(half, ceiling, black), mask, cv::CMP_GT);
    static const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(mask, core, cv::MORPH_OPEN, kernel);
    const int count = cv::connectedComponentsWithStats(core, labels, stats, centroids, 8, CV_32S);

    const size_t bright = blobs.size();
    for (int i = 1; i < count; ++i) {
        const int x = stats.at<int>(i, cv::CC_STAT_LEFT), y = stats.at<int>(i, cv::CC_STAT_TOP);
        const int w = stats.at<int>(i, cv::CC_STAT_WIDTH), h = stats.at<int>(i, cv::CC_STAT_HEIGHT);
        const int area = stats.at<int>(i, cv::CC_STAT_AREA);
        if (area < 20 || area > 2250)
            continue;
        if (x <= 1 || y <= 1 || x + w >= half.cols - 1 || y + h >= half.rows - 1)
            continue;
        const double aspect = double(w) / h;
        if (aspect < 0.33 || aspect > 3.0 || area < 0.6 * w * h)
            continue;
        const cv::Mat component = labels(cv::Rect(x, y, w, h)) == i;
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(component, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
        if (contours.empty())
            continue;
        const auto &contour = *std::max_element(contours.begin(), contours.end(),
                                                [](const auto &a, const auto &b) { return a.size() < b.size(); });
        if (contour.size() < 10)
            continue;
        const cv::RotatedRect ellipse = cv::fitEllipse(contour);
        const double major = std::max(ellipse.size.width, ellipse.size.height);
        const double minor = std::min(ellipse.size.width, ellipse.size.height);
        if (minor <= 0 || minor / major < 0.25 || std::abs(area - CV_PI * major * minor / 4) > 0.3 * area)
            continue;

        // Back in the full picture's pixels.
        Blob blob{2 * (x + ellipse.center.x) + 0.5, 2 * (y + ellipse.center.y) + 0.5, std::sqrt(major * minor)};
        bool known = false;
        for (size_t k = 0; k < bright && !known; ++k)
            known = std::hypot(blobs[k].x - blob.x, blobs[k].y - blob.y) < std::max(4.0, blobs[k].radius);
        if (known)
            continue;
        cv::RotatedRect disc(cv::Point2f(float(blob.x), float(blob.y)),
                             cv::Size2f(2 * ellipse.size.width, 2 * ellipse.size.height), ellipse.angle);
        if (!refineDisc(image, disc, blob, true) || !hasRing(image, disc, black))
            continue;
        blobs.push_back(blob);
    }
}

}  // namespace

std::vector<Blob> detectMarkers(const cv::Mat &image, int level) {
    cv::Mat mask, core, labels, stats, centroids;
    cv::threshold(image, mask, level, 255, cv::THRESH_BINARY);
    // Laser lines are a few pixels wide; an opening removes them and keeps discs.
    static const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(7, 7));
    cv::morphologyEx(mask, core, cv::MORPH_OPEN, kernel);
    const int count = cv::connectedComponentsWithStats(core, labels, stats, centroids, 8, CV_32S);

    std::vector<Blob> blobs;
    for (int i = 1; i < count; ++i) {
        const int x = stats.at<int>(i, cv::CC_STAT_LEFT), y = stats.at<int>(i, cv::CC_STAT_TOP);
        const int w = stats.at<int>(i, cv::CC_STAT_WIDTH), h = stats.at<int>(i, cv::CC_STAT_HEIGHT);
        const int area = stats.at<int>(i, cv::CC_STAT_AREA);
        if (area < 60 || area > 9000)
            continue;
        // A disc cut by the image border has no reliable centre.
        if (x <= 1 || y <= 1 || x + w >= image.cols - 1 || y + h >= image.rows - 1)
            continue;
        const double aspect = double(w) / h;
        if (aspect < 0.33 || aspect > 3.0 || area < 0.6 * w * h)
            continue;

        const cv::Rect box(x, y, w, h);
        const cv::Mat component = labels(box) == i;
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(component, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
        if (contours.empty())
            continue;
        const auto &contour = *std::max_element(contours.begin(), contours.end(),
                                                [](const auto &a, const auto &b) { return a.size() < b.size(); });
        if (contour.size() < 12)
            continue;
        const cv::RotatedRect ellipse = cv::fitEllipse(contour);
        const double major = std::max(ellipse.size.width, ellipse.size.height);
        const double minor = std::min(ellipse.size.width, ellipse.size.height);
        // The blob must fill its fitted ellipse and not be a sliver.
        if (minor <= 0 || minor / major < 0.25 || std::abs(area - CV_PI * major * minor / 4) > 0.25 * area)
            continue;

        Blob blob{x + ellipse.center.x, y + ellipse.center.y, std::sqrt(major * minor) / 2};
        cv::RotatedRect disc(cv::Point2f(float(blob.x), float(blob.y)), ellipse.size, ellipse.angle);
        refineDisc(image, disc, blob);
        blobs.push_back(blob);
    }
    addFaintMarkers(image, level, blobs);
    return blobs;
}

std::vector<Blob> detectDullMarkers(const cv::Mat &image) {
    // Half size is plenty to recognise a ring by, and a quarter of the work.
    cv::Mat half, flat, filled;
    cv::resize(image, half, cv::Size(), 0.5, 0.5, cv::INTER_AREA);

    // The sensor reads a little above zero in the dark. Brightness counts from
    // there, and the darkest fiftieth of the picture says where that is.
    int histogram[256] = {};
    int sampled = 0;
    for (int y = 0; y < half.rows; y += 4) {
        const uint8_t *row = half.ptr<uint8_t>(y);
        for (int x = 0; x < half.cols; x += 4, ++sampled)
            ++histogram[row[x]];
    }
    int black = 0;
    for (int below = histogram[0]; black < 255 && below < sampled / 50; below += histogram[++black]) {
    }

    // A laser line across a dot would cut its ring in two, so the lines come
    // out first. A small opening removes thin ones and the sensor's speckle;
    // where something narrow still stands at twice the light around it, that
    // is a broad line, and a wider opening takes it. (The wider one everywhere
    // would also erase the middle of a small dot.)
    static const cv::Mat fineKernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
    static const cv::Mat wideKernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(9, 9));
    static const cv::Mat ringKernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(25, 25));
    cv::Mat wide, line(half.size(), CV_8UC1);
    cv::morphologyEx(half, flat, cv::MORPH_OPEN, fineKernel);
    cv::morphologyEx(half, wide, cv::MORPH_OPEN, wideKernel);
    for (int y = 0; y < half.rows; ++y) {
        const uint8_t *h = half.ptr<uint8_t>(y), *w = wide.ptr<uint8_t>(y);
        uint8_t *l = line.ptr<uint8_t>(y);
        for (int x = 0; x < half.cols; ++x) {
            const int above = h[x] - w[x];
            l[x] = above >= 8 && above >= w[x] - black ? 255 : 0;
        }
    }
    cv::dilate(line, line, cv::Mat());  // and the soft edge of each line
    wide.copyTo(flat, line);
    // A closing fills whatever is dark and narrow with its surroundings: what
    // it had to add is the ring.
    cv::morphologyEx(flat, filled, cv::MORPH_CLOSE, ringKernel);

    // Dark means: clearly below the surroundings, by a good share of their light.
    cv::Mat dark(half.size(), CV_8UC1);
    for (int y = 0; y < half.rows; ++y) {
        const uint8_t *f = flat.ptr<uint8_t>(y), *c = filled.ptr<uint8_t>(y);
        uint8_t *d = dark.ptr<uint8_t>(y);
        for (int x = 0; x < half.cols; ++x) {
            const int depth = c[x] - f[x];
            d[x] = depth >= 2 && depth >= 0.35 * (c[x] - black) ? 255 : 0;
        }
    }

    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(dark, contours, hierarchy, cv::RETR_CCOMP, cv::CHAIN_APPROX_NONE);
    auto fills = [](const cv::RotatedRect &e, double area, double slack) {
        return e.size.width > 0 && e.size.height > 0 &&
               std::abs(area - CV_PI * e.size.width * e.size.height / 4) <= slack * area;
    };

    std::vector<Blob> dull;
    for (size_t i = 0; i < contours.size(); ++i) {
        if (hierarchy[i][3] != -1 || contours[i].size() < 12)
            continue;
        const double area = cv::contourArea(contours[i]);
        if (area < 80 || area > 6000)
            continue;
        // The ring's middle is the largest hole in the dark shape.
        int hole = -1;
        double holeArea = 0;
        for (int j = hierarchy[i][2]; j != -1; j = hierarchy[j][0]) {
            const double a = cv::contourArea(contours[j]);
            if (a > holeArea)
                holeArea = a, hole = j;
        }
        if (hole < 0 || contours[hole].size() < 8 || holeArea < 0.12 * area || holeArea > 0.7 * area)
            continue;
        // Both edges of the ring are ellipses about the same point.
        const cv::RotatedRect outer = cv::fitEllipse(contours[i]), inner = cv::fitEllipse(contours[hole]);
        if (!fills(outer, area, 0.2) || !fills(inner, holeArea, 0.25))
            continue;
        const double major = std::max(outer.size.width, outer.size.height);
        const double minor = std::min(outer.size.width, outer.size.height);
        if (minor / major < 0.2 || cv::norm(outer.center - inner.center) > 0.25 * minor)
            continue;

        // How bright the middle is, against the surface the dot sits on, taken
        // a little way outside the ring.
        cv::Mat mask = cv::Mat::zeros(half.size(), CV_8UC1);
        cv::drawContours(mask, contours, hole, 255, cv::FILLED);
        std::vector<uint8_t> middle, around;
        const cv::Rect box = cv::boundingRect(contours[hole]);
        for (int y = box.y; y < box.y + box.height; ++y)
            for (int x = box.x; x < box.x + box.width; ++x)
                if (mask.at<uint8_t>(y, x))
                    middle.push_back(flat.at<uint8_t>(y, x));
        const double angle = outer.angle * CV_PI / 180.0, ca = std::cos(angle), sa = std::sin(angle);
        for (int k = 0; k < 24; ++k) {
            const double theta = 2 * CV_PI * k / 24;
            const double u = 0.675 * outer.size.width * std::cos(theta), v = 0.675 * outer.size.height * std::sin(theta);
            const int x = cvRound(outer.center.x + u * ca - v * sa), y = cvRound(outer.center.y + u * sa + v * ca);
            if (x >= 0 && y >= 0 && x < flat.cols && y < flat.rows)
                around.push_back(flat.at<uint8_t>(y, x));
        }
        if (middle.empty() || around.size() < 12)
            continue;
        std::nth_element(middle.begin(), middle.begin() + middle.size() / 2, middle.end());
        std::nth_element(around.begin(), around.begin() + around.size() / 2, around.end());
        // A dot that works throws the ring light straight back and outshines
        // the surface many times over. This one does not.
        if (middle[middle.size() / 2] - black > 2 * (around[around.size() / 2] - black))
            continue;
        dull.push_back({2 * inner.center.x + 0.5, 2 * inner.center.y + 0.5, 0.5 * (major + minor)});
    }
    return dull;
}

std::vector<Marker> stereoMarkers(const Rectifier &rectifier, const std::vector<Blob> &left,
                                  const std::vector<Blob> &right, double minDepth, double maxDepth) {
    std::vector<Marker> markers;
    if (left.empty() || right.empty())
        return markers;
    std::vector<cv::Point2f> leftPixels, rightPixels;
    for (const auto &b : left)
        leftPixels.emplace_back(float(b.x), float(b.y));
    for (const auto &b : right)
        rightPixels.emplace_back(float(b.x), float(b.y));
    std::vector<cv::Point2d> L, R;
    rectifier.rectify(leftPixels, false, L);
    rectifier.rectify(rightPixels, true, R);

    struct Candidate {
        int left, right;
        cv::Vec3d point;
    };
    std::vector<Candidate> candidates;
    std::vector<int> leftUses(left.size(), 0), rightUses(right.size(), 0);
    for (size_t i = 0; i < left.size(); ++i) {
        for (size_t j = 0; j < right.size(); ++j) {
            if (std::abs(R[j].y - L[i].y) > 1.5)
                continue;
            // A disc looks about the same size from both cameras.
            if (std::abs(std::log(right[j].radius / left[i].radius)) > 0.5)
                continue;
            const cv::Vec3d point = rectifier.triangulate({L[i].x, (L[i].y + R[j].y) / 2}, R[j].x);
            if (!(point[2] > minDepth && point[2] < maxDepth))
                continue;
            candidates.push_back({int(i), int(j), point});
            ++leftUses[i];
            ++rightUses[j];
        }
    }
    for (const auto &c : candidates) {
        if (leftUses[c.left] != 1 || rightUses[c.right] != 1)
            continue;
        markers.push_back({c.point, {left[c.left].x, left[c.left].y},
                           left[c.left].radius * c.point[2] / rectifier.focal()});
    }
    return markers;
}

Pose align(const std::vector<cv::Vec3d> &from, const std::vector<cv::Vec3d> &to) {
    cv::Vec3d ca, cb;
    for (size_t i = 0; i < from.size(); ++i)
        ca += from[i], cb += to[i];
    ca /= double(from.size());
    cb /= double(from.size());
    cv::Matx33d H = cv::Matx33d::zeros();
    for (size_t i = 0; i < from.size(); ++i)
        H += (from[i] - ca) * (to[i] - cb).t();
    cv::Mat w, u, vt;
    cv::SVD::compute(cv::Mat(H), w, u, vt);
    const cv::Matx33d U(u.ptr<double>()), Vt(vt.ptr<double>());
    cv::Matx33d flip = cv::Matx33d::eye();
    flip(2, 2) = cv::determinant(Vt.t() * U.t()) < 0 ? -1 : 1;
    Pose pose;
    pose.R = Vt.t() * flip * U.t();
    pose.t = cb - pose.R * ca;
    return pose;
}

void MarkerTracker::reset() {
    m_positions.clear();
    m_observations.clear();
    m_havePose = false;
    m_last = Pose();
}

std::vector<std::pair<int, int>> MarkerTracker::nearest(const std::vector<cv::Vec3d> &frame, const Pose &pose,
                                                        double radius) const {
    // For each map marker keep only the closest frame marker that claims it.
    std::map<int, std::pair<int, double>> claims;
    for (int i = 0; i < int(frame.size()); ++i) {
        const cv::Vec3d world = pose.apply(frame[i]);
        int best = -1;
        double bestD = radius;
        for (int j = 0; j < int(m_positions.size()); ++j) {
            const double d = cv::norm(world - m_positions[j]);
            if (d < bestD)
                bestD = d, best = j;
        }
        if (best < 0)
            continue;
        const auto it = claims.find(best);
        if (it == claims.end() || bestD < it->second.second)
            claims[best] = {i, bestD};
    }
    std::vector<std::pair<int, int>> pairs;
    for (const auto &[mapIndex, claim] : claims)
        pairs.emplace_back(claim.first, mapIndex);
    return pairs;
}

bool MarkerTracker::solve(const std::vector<cv::Vec3d> &frame, const std::vector<std::pair<int, int>> &pairs,
                          Pose &pose, double &rms) const {
    if (pairs.size() < 3)
        return false;
    std::vector<cv::Vec3d> a, b;
    for (const auto &[f, m] : pairs)
        a.push_back(frame[f]), b.push_back(m_positions[m]);
    pose = align(a, b);
    double sum = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        const cv::Vec3d e = pose.apply(a[i]) - b[i];
        sum += e.dot(e);
    }
    rms = std::sqrt(sum / a.size());
    return true;
}

bool MarkerTracker::fromPrediction(const std::vector<cv::Vec3d> &frame, TrackResult &result,
                                   std::vector<std::pair<int, int>> &pairs) {
    if (!m_havePose)
        return false;
    pairs = nearest(frame, m_last, predictRadius);
    Pose pose;
    double rms;
    if (!solve(frame, pairs, pose, rms))
        return false;
    // Drop pairs that disagree with the rest, then solve again.
    std::vector<double> errors;
    for (const auto &[f, m] : pairs)
        errors.push_back(cv::norm(pose.apply(frame[f]) - m_positions[m]));
    std::vector<double> sorted = errors;
    std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
    const double limit = std::max(0.5, 3 * sorted[sorted.size() / 2]);
    std::vector<std::pair<int, int>> kept;
    for (size_t i = 0; i < pairs.size(); ++i)
        if (errors[i] < limit)
            kept.push_back(pairs[i]);
    if (!solve(frame, kept, pose, rms) || rms > maxRms)
        return false;
    pairs = kept;
    result.pose = pose;
    result.rms = rms;
    return true;
}

// Without a pose to start from, recognise the frame's markers by their mutual
// distances, which no motion of the scanner changes.
bool MarkerTracker::fromConstellation(const std::vector<cv::Vec3d> &frame, TrackResult &result,
                                      std::vector<std::pair<int, int>> &pairs) {
    const int n = int(frame.size()), m = int(m_positions.size());
    if (n < 3 || m < 3)
        return false;
    auto distance = [](const std::vector<cv::Vec3d> &p, int a, int b) { return cv::norm(p[a] - p[b]); };
    const double tol = distanceTolerance;

    // votes(i, a): how many other frame markers sit at a distance from i that
    // some map marker also sits from a.
    std::vector<int> votes(size_t(n) * m, 0);
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) {
            if (i == j)
                continue;
            const double d = distance(frame, i, j);
            for (int a = 0; a < m; ++a)
                for (int b = 0; b < m; ++b)
                    if (a != b && std::abs(distance(m_positions, a, b) - d) < tol) {
                        ++votes[size_t(i) * m + a];
                        break;
                    }
        }
    std::vector<int> order(votes.size());
    for (size_t i = 0; i < order.size(); ++i)
        order[i] = int(i);
    std::sort(order.begin(), order.end(), [&](int a, int b) { return votes[a] > votes[b]; });

    std::vector<std::pair<int, int>> best;
    Pose bestPose;
    double bestRms = 1e9;
    for (size_t attempt = 0; attempt < std::min<size_t>(order.size(), 40); ++attempt) {
        const int seedFrame = order[attempt] / m, seedMap = order[attempt] % m;
        if (votes[order[attempt]] < 2)
            break;
        // Grow a set of pairs whose mutual distances all agree.
        std::vector<std::pair<int, int>> set{{seedFrame, seedMap}};
        for (int j = 0; j < n; ++j) {
            if (j == seedFrame)
                continue;
            for (int b = 0; b < m; ++b) {
                bool consistent = true;
                for (const auto &[p, q] : set)
                    if (q == b || std::abs(distance(frame, j, p) - distance(m_positions, b, q)) >= tol) {
                        consistent = false;
                        break;
                    }
                if (consistent) {
                    set.emplace_back(j, b);
                    break;
                }
            }
        }
        Pose pose;
        double rms;
        if (!solve(frame, set, pose, rms))
            continue;
        if (set.size() > best.size() || (set.size() == best.size() && rms < bestRms)) {
            best = set, bestPose = pose, bestRms = rms;
            if (int(best.size()) >= std::min(n, m))
                break;
        }
    }
    if (best.size() < 3 || bestRms > maxRms)
        return false;
    // Three points can match a mirror image; settle on the pose and take every
    // marker that lands on the map with it.
    pairs = nearest(frame, bestPose, 1.5);
    Pose pose;
    double rms;
    if (!solve(frame, pairs, pose, rms) || rms > maxRms)
        return false;
    result.pose = pose;
    result.rms = rms;
    result.relocalised = true;
    return true;
}

TrackResult MarkerTracker::track(const std::vector<Marker> &markers) {
    TrackResult result;
    result.seen = int(markers.size());
    std::vector<cv::Vec3d> frame;
    for (const auto &marker : markers)
        frame.push_back(marker.position);

    if (m_positions.empty()) {
        if (frame.size() < 4)
            return result;
        m_positions = frame;
        m_observations.assign(frame.size(), 1);
        m_last = Pose();
        m_havePose = true;
        result.tracked = true;
        result.matched = int(frame.size());
        return result;
    }

    std::vector<std::pair<int, int>> pairs;
    if (!fromPrediction(frame, result, pairs) && !fromConstellation(frame, result, pairs)) {
        m_havePose = false;
        return result;
    }
    result.tracked = true;
    result.matched = int(pairs.size());
    m_last = result.pose;
    m_havePose = true;

    // Average every sighting into the map, and add markers seen for the first
    // time, but only from a frame that is itself well placed.
    std::vector<bool> known(frame.size(), false);
    for (const auto &[f, mapIndex] : pairs) {
        known[f] = true;
        const int count = m_observations[mapIndex];
        m_positions[mapIndex] = (m_positions[mapIndex] * double(count) + result.pose.apply(frame[f])) / double(count + 1);
        ++m_observations[mapIndex];
    }
    if (pairs.size() >= 4 && result.rms < 0.3) {
        for (size_t f = 0; f < frame.size(); ++f) {
            if (known[f])
                continue;
            const cv::Vec3d world = result.pose.apply(frame[f]);
            double closest = 1e9;
            for (const auto &p : m_positions)
                closest = std::min(closest, cv::norm(world - p));
            if (closest > 4.0) {
                m_positions.push_back(world);
                m_observations.push_back(1);
            }
        }
    }
    return result;
}

}  // namespace raptor
