#pragma once

// Missing pieces of a broken vessel, rebuilt for printing.
//
// The vessel is looked at from a point inside it. Along every direction from
// there the wall has an inner and an outer face at some distance; where the
// scan shows neither, yet the vessel carries on all around, a piece is
// missing. The two faces are continued across the gap and the space between
// them, less a seam all round, is the piece.

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "cloud.h"
#include "mesh.h"

namespace raptor {

// How a gap is filled in.
enum class Shape {
    Irregular,  // hand-built: the wall around the gap is continued smoothly across it
    Round,      // wheel-thrown: the vessel's profile is spun around its axis
};

struct RepairOptions {
    Shape shape = Shape::Irregular;
    float seam = 0.5f;     // space left between a piece and the break, millimetres
    float minArea = 60;    // smallest gap worth a piece, square millimetres
    float maxGap = 60;     // widest break an irregular vessel is bridged across, millimetres
    int minSupport = 3;    // as for PointCloud::kept
};

struct Piece {
    Mesh mesh;         // closed, in the scan's coordinates
    float area = 0;    // of the outer face, square millimetres
    float volume = 0;  // cubic millimetres
};

struct Repair {
    std::vector<Piece> pieces;  // largest first
    // Why there are none, when there are none and something stood in the way.
    std::string problem;
    float thickness = 0;        // typical wall thickness, millimetres
    bool thicknessMeasured = false;  // false when only one face of the wall was scanned
};

// The cloud's normals must be current, and the vessel must stand on a flat
// surface that is part of the scan: that surface gives "up".
Repair findMissingPieces(const PointCloud &cloud, const RepairOptions &options = {});

}  // namespace raptor
