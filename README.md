# Omascan3D

![Omascan3D scanning a shoe](docs/screenshot.png)

3D scanning with the Creality Raptor Pro on Linux. Creality's own software runs
on Windows and macOS only; Omascan3D talks to the scanner directly through the
stock kernel camera driver, with no vendor code, and turns what its cameras see
into a point cloud or a printable mesh.

It is unofficial and not affiliated with Creality or Orbbec.

## What works

- **Blue laser scanning with marker dots.** The 22 cross laser lines are
  measured in both cameras and triangulated; the reflective marker dots that
  ship with the scanner place every frame in space. On a hand-held test sweep
  the markers fit their map to about 0.06 mm.
- **Live view**: the growing scan in 3D, the camera picture with what was
  recognised drawn over it, distance to the object, and marker counts. Dots
  that are in view but too dull to use are pointed out.
- **Export** as a surface mesh (STL, for slicers and CAD) or as points with
  normals (PLY).
- **Hiding the surface the object stands on**, so a board full of marker dots
  does not end up in the result.
- **A matte or glossy setting.** Glossy measures more strictly, to keep glare
  and stray reflections out. It has only been tried on a matte object so far,
  where it costs about a fifth of the points and nothing else.
- **Rebuilding the missing pieces of a broken vessel**, for kintsugi-style
  repairs: each gap in the wall becomes a closed, printable solid with a seam
  left around it. So far this is proven on computer-made broken bowls only
  (see below), not yet on a real scan.
- **Tooltips** on every control.
- **Factory calibration** is read from the scanner itself. Nothing to
  calibrate before the first scan.

## What does not, yet

- **Infrared (NIR) scanning without markers.** The scanner's speckle projector
  and the depth maths behind it are worked out (see `docs/PROTOCOL.md`), but
  tracking and fusion for that mode are not written.
- **The 7 parallel laser lines.** They can be switched on and measured, but the
  window only offers the cross pattern.
- **Colour.** The colour camera is not used; scans are grey.
- **Calibrating the scanner.** If it has never been calibrated, do that once
  with Creality's software.
- Other Creality scanners. Only the Raptor Pro (`2bc5:0c03`) has been tried.

Holes in a scan stay holes: the mesh covers what the lasers reached and has
open edges elsewhere.

## Scanning

1. Stick marker dots on and around the object, a few centimetres apart and
   unevenly spaced. At least four must be in view at any time. A dot only
   counts while it shines: scanning spray, dust or a fingerprint on it leaves
   it dull. Omascan3D circles dull dots in red and says so; wipe them clean.
2. Plug the scanner into a USB 3 port and start Omascan3D.
3. Aim at the object from about 30 cm. The distance bar turns green in range.
4. Press Space and move slowly. The scan grows as you sweep; if tracking is
   lost, point back at a part you already scanned.
5. Press Space to pause, E to export.

The blue lasers are bright. Don't point the scanner at anyone's eyes.

| Key | Action |
| --- | --- |
| Space | Start, pause or continue scanning |
| E | Export the scan |
| N | Start a new scan |
| R | Reset the view |
| A | Automatic laser power on / off |
| B | Hide or show the surface the object stands on |
| G | Matte or glossy surface |
| M | Find missing pieces |
| [ / ] | Less / more laser power |
| Drag | Orbit; right-drag pans, the wheel zooms |
| Q | Quit |
| ? | Show the shortcuts |

## Repairing a broken piece

1. Stand the piece upright on a board with the marker dots stuck to the board,
   not to the piece. Choose **Glossy** if it is glazed. If you coat it with
   scanning spray instead, keep the spray off the dots or wipe them afterwards.
2. Scan it, and take care to cover the wall on the inside and the outside
   around every break, and some of the board.
3. Choose **Irregular** for hand-built pieces or **Round** for wheel-thrown
   ones, set the seam, and press M. The rebuilt pieces show in colour.
4. Export. The scan is saved as `name.stl`, the pieces as `name-piece-1.stl`,
   `name-piece-2.stl`, and so on, largest first, all in the scan's millimetres.

What to expect:

- A piece is the gap between the wall's two faces, cut back by the seam all
  round. Its sides are straight cuts through the wall, not a copy of the
  break's surface; the seam is there to take up the difference.
- **Round** takes the profile from the rest of the piece, so it also rebuilds
  large missing parts. In tests on a round bowl the rebuilt wall stayed within
  0.25 mm of the true one, with a third of the bowl gone.
- **Irregular** carries the surrounding wall smoothly across a gap and bridges
  the rim from one side of it to the other, for breaks up to 6 cm wide. On a
  bowl whose wall wandered by 4 mm it stayed within 0.8 mm, and within about
  1 mm at the rim's corner.
- Anything the scanner did not reach looks like a gap too. Pieces you do not
  recognise are scan coverage to improve, or files to ignore.
- Marker dots stuck on the piece itself leave small holes; holes under 60 mm²
  are not turned into pieces.

Check the scale once before printing a piece that has to fit: scan a block you
can measure with calipers and compare.

## Without the window

```sh
omascan3d info                       # the connected scanner and its calibration
omascan3d record sweep --seconds 30  # raw stereo frames to a directory
omascan3d process sweep --mesh sweep.stl --remove-base 1
omascan3d process sweep --surface glossy --pieces 1 --shape round --seam 0.5
omascan3d open --replay sweep        # the window, fed from a recording
```

Every command takes `--json`. `omascan3d help` lists the options.

## Building

Needs Qt 6 (base, declarative), OpenCV and a C++17 compiler; on Omarchy all of
it is already there.

```sh
bin/build      # build/omascan3d
bin/test       # unit tests, no scanner needed
bin/install    # makepkg -fsi: installs the package and the launcher entry
```

Your user needs access to the scanner's video devices, which a logged-in
desktop user has by default.

## How it works

`docs/PROTOCOL.md` describes the scanner as observed: its USB layout, the
command channel, the scan modes, the light sources and where the factory
calibration lives. In short:

- The scanner is three ordinary UVC cameras. Two mono cameras form a stereo
  pair; a vendor extension unit on the first carries Orbbec's command protocol.
- Each laser line is a cone of light from a diffractive element. The stored
  cones say which line a bright pixel belongs to; the coordinate comes from
  triangulating the line between the two cameras.
- Marker dots are found as bright ellipses, measured in 3D the same way, and
  recognised from one frame to the next by their mutual distances.

`proto/` holds the Python used to work all of this out.

## License

MIT. The theme and language following, the portal file picker and the dialog
components come from [Omacut](https://github.com/omacom-io/omacut) by David
Heinemeier Hansson, under the same terms.
