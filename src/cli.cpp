#include "cli.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <thread>

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include "mesh.h"
#include "recording.h"
#include "repair.h"
#include "scanner.h"
#include "session.h"

using namespace raptor;

namespace cli {

namespace {

const char *Usage =
    "omascan3d                         open the scanner window\n"
    "omascan3d info [--json]           show the connected scanner and its calibration\n"
    "omascan3d record <dir> [options]  record raw stereo frames for later processing\n"
    "    --pattern cross|parallel    laser pattern (default cross)\n"
    "    --seconds N                 how long to record (default 30)\n"
    "    --exposure N                exposure in microseconds, 100-3000 (default 1000)\n"
    "    --current N                 cross laser drive, 100000-1500000 (default 400000)\n"
    "    --markers N                 marker light, 0-100 (default 50)\n"
    "omascan3d process <dir> [options] turn a recording into a point cloud\n"
    "    --out FILE                  where to write the points, as PLY (default <dir>/scan.ply)\n"
    "    --mesh FILE                 also write a surface mesh, as STL\n"
    "    --cell MM                   mesh grid spacing in millimetres (default 0.4)\n"
    "    --remove-base 1             leave out the flat surface the object stands on\n"
    "    --surface matte|glossy      glossy measures more strictly, for glazed or polished objects\n"
    "    --pieces 1                  rebuild the missing pieces of a broken vessel, one STL each\n"
    "    --shape irregular|round     how gaps are filled: smoothly bridged, or from the spun profile\n"
    "    --seam MM                   gap left around each piece (default 0.5)\n"
    "    --voxel MM                  merge distance in millimetres (default 0.2)\n"
    "    --support N                 keep points that N frames agree on within a millimetre (default 3, glossy 4)\n"
    "Every command takes --json for machine-readable output.\n";

struct Options {
    QStringList positional;
    QMap<QString, QString> named;
    bool json = false;

    QString value(const QString &name, const QString &fallback) const { return named.value(name, fallback); }
};

Options parse(const QStringList &arguments) {
    Options options;
    for (int i = 0; i < arguments.size(); ++i) {
        const QString &a = arguments[i];
        if (a == "--json")
            options.json = true;
        else if (a.startsWith("--") && i + 1 < arguments.size())
            options.named[a.mid(2)] = arguments[++i];
        else
            options.positional << a;
    }
    return options;
}

void print(const QJsonObject &object) {
    std::fputs(QJsonDocument(object).toJson(QJsonDocument::Indented).constData(), stdout);
}

int fail(const Options &options, const QString &message) {
    if (options.json)
        print({{"ok", false}, {"error", message}});
    std::fprintf(stderr, "omascan3d: %s\n", qPrintable(message));
    return 1;
}

// The scanner leaves the bus for a moment after its streams close; give a
// command that follows another one the chance to find it again.
bool waitForScanner(int seconds) {
    for (int i = 0; i < seconds * 4; ++i) {
        if (Scanner::present())
            return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
    return false;
}

int info(const Options &options) {
    if (!waitForScanner(8))
        return fail(options, "no Raptor Pro is connected");
    Scanner scanner;
    const Version version = scanner.version();
    const Calibration calibration = scanner.calibration();
    const auto &stereo = calibration.find("CROSS_LAS_L_SCAN", 1920);
    const double baseline = cv::norm(stereo.T);
    if (options.json) {
        print({{"ok", true},
               {"name", QString::fromStdString(version.name)},
               {"serial", QString::fromStdString(version.serial)},
               {"firmware", QString::fromStdString(version.firmware)},
               {"mode", QString::fromStdString(scanner.device().currentMode())},
               {"calibrated", double(calibration.timestamp)},
               {"baseline_mm", baseline},
               {"parallel_lines", int(calibration.planes.size())},
               {"cross_lines", int(calibration.cones.size())}});
        return 0;
    }
    std::printf("%s, serial %s, firmware %s\n", version.name.c_str(), version.serial.c_str(), version.firmware.c_str());
    std::printf("mode: %s\n", scanner.device().currentMode().c_str());
    std::printf("factory calibration: %zu parallel and %zu cross laser lines, cameras %.1f mm apart\n",
                calibration.planes.size(), calibration.cones.size(), baseline);
    return 0;
}

int record(const Options &options) {
    if (options.positional.size() < 2)
        return fail(options, "record needs a directory to write to");
    const std::string directory = options.positional[1].toStdString();
    ScannerSettings settings;
    settings.pattern = options.value("pattern", "cross") == "parallel" ? Pattern::Parallel : Pattern::Cross;
    settings.exposure = options.value("exposure", "1000").toInt();
    settings.current = options.value("current", "400000").toFloat();
    settings.markerLight = options.value("markers", "50").toInt();
    const double seconds = options.value("seconds", "30").toDouble();

    if (!waitForScanner(8))
        return fail(options, "no Raptor Pro is connected");
    Scanner scanner;
    const Calibration calibration = scanner.calibration();
    scanner.start(settings);
    size_t frames = 0;
    int dropped = 0;
    {
        RecordingWriter writer(directory, calibration, settings.pattern, settings.width, settings.height, settings.fps);
        const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
        StereoPair pair;
        while (std::chrono::steady_clock::now() < end)
            if (scanner.read(pair, 500))
                writer.add(std::move(pair));
        dropped = scanner.dropped();
        scanner.stop();
        frames = writer.finish();
    }
    if (options.json)
        print({{"ok", true}, {"frames", double(frames)}, {"dropped", dropped}, {"directory", options.positional[1]}});
    else
        std::printf("recorded %zu frame pairs (%d dropped) to %s\n", frames, dropped, directory.c_str());
    return 0;
}

int process(const Options &options) {
    if (options.positional.size() < 2)
        return fail(options, "process needs a recording directory");
    const std::string directory = options.positional[1].toStdString();
    const std::string out = options.value("out", options.positional[1] + "/scan.ply").toStdString();
    Recording recording(directory);
    ScanSession session(recording.calibration(), recording.width(), recording.pattern(),
                        options.value("voxel", "0.2").toFloat());

    session.setSurface(options.value("surface", "matte") == "glossy" ? Surface::Glossy : Surface::Matte);

    std::vector<double> rms;
    std::vector<int> dull;
    int tracked = 0, relocalised = 0;
    long long laserPoints = 0;
    cv::Mat left, right;
    const auto begin = std::chrono::steady_clock::now();
    for (size_t i = 0; i < recording.size(); ++i) {
        if (!recording.read(i, left, right))
            break;
        const FrameReport report = session.process(left, right, true);
        dull.push_back(int(report.dullMarkers.size()));
        if (report.tracked) {
            ++tracked;
            relocalised += report.relocalised;
            laserPoints += report.laserPoints;
            if (report.markersMatched < report.markersSeen || report.markerRms > 0)
                rms.push_back(report.markerRms);
        }
        if (!options.json && i % 25 == 0)
            std::fprintf(stderr, "frame %4zu: %s  markers %2d/%2d  dull %2d  rms %.3f mm  laser %5d  %s\n", i,
                         report.tracked ? "tracked" : "lost   ", report.markersMatched, report.markersSeen,
                         int(report.dullMarkers.size()), report.markerRms, report.laserPoints, report.family.c_str());
    }
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    session.cloud().estimateNormals();
    const int support = options.value("support", QString::number(session.support())).toInt();
    bool baseRemoved = false;
    if (options.value("remove-base", "0").toInt()) {
        const auto base = session.cloud().findBase(support);
        session.cloud().setBase(base);
        baseRemoved = base.has_value();
    }
    const size_t written = session.cloud().savePly(out, support);
    size_t triangles = 0;
    const QString meshPath = options.value("mesh", QString());
    if (!meshPath.isEmpty()) {
        const Mesh mesh = buildMesh(session.cloud(), options.value("cell", "0.4").toFloat(), support);
        mesh.saveStl(meshPath.toStdString());
        triangles = mesh.triangles.size();
    }
    int pieces = -1;
    QString pieceProblem;
    if (options.value("pieces", "0").toInt()) {
        RepairOptions repairOptions;
        repairOptions.shape = options.value("shape", "irregular") == "round" ? Shape::Round : Shape::Irregular;
        repairOptions.seam = options.value("seam", "0.5").toFloat();
        repairOptions.minSupport = support;
        const Repair repair = findMissingPieces(session.cloud(), repairOptions);
        pieces = int(repair.pieces.size());
        pieceProblem = QString::fromStdString(repair.problem);
        const QString stem = QString::fromStdString(out).left(QString::fromStdString(out).lastIndexOf('.'));
        for (int i = 0; i < pieces; ++i)
            repair.pieces[i].mesh.saveStl(QString("%1-piece-%2.stl").arg(stem).arg(i + 1).toStdString());
    }
    std::sort(rms.begin(), rms.end());
    const double medianRms = rms.empty() ? 0 : rms[rms.size() / 2];
    std::sort(dull.begin(), dull.end());
    const int medianDull = dull.empty() ? 0 : dull[dull.size() / 2];

    if (options.json) {
        print({{"ok", true},
               {"frames", double(recording.size())},
               {"tracked", tracked},
               {"relocalised", relocalised},
               {"markers", int(session.tracker().map().size())},
               {"dull_markers", medianDull},
               {"laser_points", double(laserPoints)},
               {"cloud_points", double(session.cloud().size())},
               {"written", double(written)},
               {"triangles", double(triangles)},
               {"base_removed", baseRemoved},
               {"pieces", pieces},
               {"pieces_problem", pieceProblem},
               {"marker_rms_mm", medianRms},
               {"ms_per_frame", 1000 * elapsed / std::max<size_t>(1, recording.size())},
               {"out", QString::fromStdString(out)}});
        return 0;
    }
    std::printf("tracked %d of %zu frames (%d re-found by marker pattern), %zu markers in the map\n", tracked,
                recording.size(), relocalised, session.tracker().map().size());
    if (medianDull > 0)
        std::printf("about %d marker dots per frame were in view but not shining: wipe them clean (scanning spray and dust dull them)\n",
                    medianDull);
    std::printf("marker fit %.3f mm (median), %lld laser points merged into %zu, %.0f ms per frame\n", medianRms,
                laserPoints, session.cloud().size(), 1000 * elapsed / std::max<size_t>(1, recording.size()));
    if (options.value("remove-base", "0").toInt())
        std::printf(baseRemoved ? "left out the surface the object stands on\n" : "found no flat base to leave out\n");
    std::printf("wrote %zu points to %s\n", written, out.c_str());
    if (!meshPath.isEmpty())
        std::printf("wrote %zu triangles to %s\n", triangles, qPrintable(meshPath));
    if (pieces >= 0 && pieceProblem.isEmpty())
        std::printf("rebuilt %d missing pieces\n", pieces);
    else if (pieces >= 0)
        std::printf("no missing pieces rebuilt: %s\n", qPrintable(pieceProblem));
    return 0;
}

}  // namespace

bool handles(const QStringList &arguments) {
    static const QStringList commands{"info", "record", "process", "help", "--help", "-h"};
    return !arguments.isEmpty() && commands.contains(arguments.first());
}

int run(const QStringList &arguments) {
    const Options options = parse(arguments);
    const QString command = arguments.first();
    try {
        if (command == "info")
            return info(options);
        if (command == "record")
            return record(options);
        if (command == "process")
            return process(options);
        std::fputs(Usage, stdout);
        return 0;
    } catch (const std::exception &error) {
        return fail(options, QString::fromUtf8(error.what()));
    }
}

}  // namespace cli
