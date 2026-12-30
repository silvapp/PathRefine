# PathRefine

PathRefine is a desktop application for Windows and Linux that refines CNC
toolpaths in G-code files. Preview the cutting path in 3D, smooth noisy moves,
protect sharp corners and compare the result with the original before exporting a copy.

![PathRefine start screen with no G-code file open and the Filters panel on the right](docs/images/pathrefine-start.png)

> [!WARNING]
> **Verify every exported G-code file before running it on a CNC machine.**
> Incorrect moves can cause injury or damage the machine, tool or workpiece.
> PathRefine does not simulate your controller or check for collisions.
> Independently verify the exported program for the intended machine, tooling,
> work offsets and fixtures. Follow the machine manufacturer's safety procedures.

[Windows](#run-on-windows) · [Linux](#run-on-linux) · [Workflow](#toolpath-workflow) · [Filters](#filters) · [G-code profiles](#g-code-configurator) · [Build](#build-from-source) · [Tests](#validation-and-source-layout) · [License](#license)

## Run on Windows

Extract the complete `PathRefine-<version>-Windows-x64.zip` archive and run
`PathRefine/pathrefine.exe`. Keep the bundled DLLs, Qt plugins and `profile-templates` folder
beside the executable. No Qt development installation is needed.

## Run on Linux

Place the x86_64 AppImage in a writable directory. Open a terminal there
and replace `<version>` with the version in the filename.

```sh
image="PathRefine-<version>-x86_64.AppImage"
chmod +x "$image"
"./$image"
```

The AppImage includes Qt.
The first launch creates `config.json` and a `profiles` folder beside the AppImage.
Copy both to carry your settings and profiles, or use `--config <file>`
to choose a different location. The x86_64 build uses a Debian 13 baseline and
requires X11 or XWayland and OpenGL 2.1. If FUSE mounting is unavailable, run
`"./$image" --appimage-extract-and-run`.

## Toolpath workflow

For a first run from the source checkout, try `Toolpath_Testing/noisy_3d_bowed_square.prg`.
The interface uses English labels, millimeters and US English number formatting.
Numeric fields accept a decimal point or comma. File dates and sizes follow the system settings.

1. Drag one local G-code file into the window, click **Open** or press **Ctrl+O**.
   PathRefine compares the program contents with the available `.prp` profiles.
   If a format is ambiguous or no usable path is found, the configurator opens.
2. In **Filters**, enable the stages you need and choose **Apply filters**
   (**Ctrl+Enter**). The fixed order is Corner detection, Corner rounding,
   Cubic B-spline fitting, Adaptive resampling and Collinear filter. The status bar shows the point
   counts before and after filtering, cutting length and shortest edge.
3. Use **Layers** to control which geometry is visible. Open **Inspect** for
   path measurements, filter timings, path deviation and the curvature comb.
4. Review the detected profile and excluded lines in the status bar. Click the
   profile to check the interpretation. Choose **Export** (**Ctrl+Shift+S**)
   to save a copy. The suggested name adds `_refined` before the original extension.

Import, filtering and export run in a worker thread. The camera remains usable
while an operation is running. Failed operations retain the previous document.
Repeated filtering reuses the cache when the input and active options match.

### Preview and selection

Press **F1** for mouse and keyboard controls. Use the buttons above the preview
to switch between **Top**, **Front** and **Iso**. The framing button (**F**)
fits the path from above. **F11** toggles the full-width preview. **Esc** restores
the side panel or closes settings. The scale shows millimeters at the camera's
focal plane. Press **F6** to toggle the FPS counter at the bottom of the 3D
preview. While the counter is visible, the preview renders continuously, even
with a stationary camera. The reading updates twice per second. Press **F6**
again to return to on-demand rendering.

Press **F7** to turn VSync off for the current session. Press it again to
restore synchronization. This works independently of **F6**. The graphics
driver or desktop compositor may still limit the frame rate.

- Drag with the right mouse button to pan. Hold **Ctrl** to orbit or **Alt** to zoom.
- Scroll to zoom. Hold **Ctrl** while scrolling to change the field of view.
- Double-click a cutting path to select a fragment. Set **Double-click length**
  in **Settings** (default 100 mm). Half the length extends in each direction.
  Selection stops at open ends and wraps around closed loops.
- Hold **Shift** and double-click to add a fragment. Hold **Ctrl** and drag with
  the left mouse button to draw a lasso. Click once to clear the selection.
- Right-click for **Invert selection**, **Delete selection** or **Undo selection**.
  Undo selection restores the selection before its last change.
- With the preview focused, **Delete** removes the selection and **Ctrl+Z**
  restores the last deletion. An undo button also appears after deletion.

**Layers** controls path and point colors, point size, the material block and
the origin position. Plunges are solid green. Horizontal rapid moves and
retracts are dotted red so a coincident plunge shows through the gaps.
**B-spline spans** cycles through four colors at the knots of each fitted cubic
B-spline. Unfitted edges use the toolpath colors.

PathRefine always uses a dark interface. Adjust antialiasing in **Settings**.
The OpenGL sample count shows what the driver provides, which can be lower
than the selected request.

### Path deviation

In **Inspect**, enable **Path deviation** to color cutting moves by their
3D distance from the corresponding run in the original import. This takes
precedence over span colors. Coincident paths are green. Yellow marks half
the **Deviation range**, orange marks three quarters and red marks the
threshold and above (default **0.025 mm**). The first measurement for each
path samples at the finest supported scale (**0.001 mm**) and caches the
distances in millimeters. Changing **Deviation range** updates only the colors.
The original import remains the reference after deleting parts of the path.

The maximum always uses all measured samples. The 3D view skips blocks outside
the camera view. When zoomed out, it can also draw a monotone color transition
within a quarter of a pixel as a single line segment. It keeps all toolpath
vertices, local peaks and valleys. Zooming in restores the finer samples
automatically.

## Filters

The five filters run in the following order. Each can be switched on or off
independently. Saved settings override these defaults.

| Filter | Default | Parameters |
| --- | --- | --- |
| [Corner detection](#corner-detection) | On | Outline tolerance 0.025 mm, minimum angle 30° |
| [Corner rounding](#corner-rounding) | Off | Maximum deviation 0.01 mm, chord tolerance 0.001 mm |
| [Cubic B-spline fitting](#cubic-b-spline-fitting) | On | Noise allowance 0.025 mm |
| [Adaptive resampling](#adaptive-resampling) | On | Path tolerance 0.001 mm |
| [Collinear filter](#collinear-filter) | On | Collinear tolerance 0.001 mm |

### Corner detection

**Corner detection** is enabled by default to protect sharp turns in subsequent filters.

- **Outline tolerance** defaults to **0.025 mm**. It simplifies the outline
  used to measure turns. At **0 mm**, the detector measures the input vertices directly.
- **Minimum angle** defaults to **30°**. Turns meeting the threshold
  become exact vertices for all subsequent geometry filters.

Run **Apply filters** and enable **Detected corners** in **Layers** to see red dots
and the count from the last detection run. Both stay visible while editing
filter settings and update after the next successful run. With detection disabled,
each geometry filter can round or cut turns within its own tolerance.

### Corner rounding

**Corner rounding** is disabled by default. It rounds distinct bends before
Cubic B-spline fitting. It leaves noise along the rest of the path in place.
Use **Cubic B-spline fitting** to smooth those stretches.

- **Maximum deviation** limits the change from the original path. It defaults
  to **0.01 mm** and zero bypasses rounding.
- **Chord tolerance** defaults to **0.001 mm** and limits the error when approximating the rounded curve
  with straight moves. Smaller positive values give denser sampling. Zero
  selects automatic sampling with 10% of Maximum deviation and at least five
  points per transition. Manual sampling retains both ends and the midpoint
  and adds points as needed. For fewer points, try **0.01 mm** with the
  default Maximum deviation.

**Corner detection** protects the turns it marks. To see rounding in isolation,
open `Toolpath_Testing/noisy_3d_bowed_square.prg` and enable only **Corner
rounding**. With the default tolerances, three bends are rounded. The fourth
is the fixed start of the closed path. Enabling **Corner detection** at its
default settings protects the other three as well.

At each turn the filter samples 21 positions evenly spaced along the 3D path,
up to 0.5 mm on each side. It fits two quadratic pieces meeting at a common
point and measures how much the transverse error drops when each side can
have its own tangent. Measuring across the path helps distinguish bends from
changes in point spacing. A drop in RMS error greater than 2% of the local
analysis scale qualifies a candidate. The filter keeps the strongest response
in each cluster. Shallow bends and bends obscured by heavy noise can go
unrounded.

Each transition can span several edges. A cubic B-spline matches the incoming
and outgoing straight edges with continuous curvature and zero curvature at
both joins. The filter checks the curve against the full original subpath
using 90% of the deviation allowance. When the specified chord tolerance
exceeds the remaining 10%, the filter verifies the sampled path against the
original and tightens sampling if required. Rounding alone can be exported directly. Later filters can
refine those moves within their own tolerances. Final coordinate storage and
G-code precision also affect the exported path.

After **Apply filters**, **Inspect** shows the processing time and counts of
rounded, protected and skipped candidates. Segment endpoints, closed-loop
start points and existing analytic spline stretches stay fixed. Reversals
and candidates without a verified transition count as skipped. Small
fluctuations rejected during candidate selection do not count as skipped.

### Cubic B-spline fitting

The filter keeps long straight moves linear even with **Corner detection** off.
A candidate must span at least eight times the median XYZ step of the cutting
segment. Consecutive moves in the same direction count
as one straight when their vertices follow the chord in order within 0.00001 mm
or 1% of **Noise allowance**, whichever is smaller.

The fitter checks both sides of each candidate, including across a loop's
start point. Long chords in a bend stay in the fit when neighboring chords
turn and have comparable lengths. For an isolated long chord, the fitter
also compares the bending direction and curvature of consecutive triples of
points in 3D. This lets **Corner rounding** use longer chords on broad arcs
without splitting the spline there. A fully straight segment stays linear
regardless of length. Fitting preserves its original vertices.
**Adaptive resampling** and **Collinear filter** can still simplify them.

The fitter uses the exact line ends as local boundaries. They do not add
markers to **Corner detection**. At an unprotected join within 3° of the
straight, the fit matches its tangent. If the first chord turns by less than
half the angle expected from the next turn at constant curvature, the fit
also starts or ends with zero curvature. Sharper joins keep independent tangents.

The filter processes cutting segments in parallel. Within each segment it fits
the remaining spans between straight moves and protected corners in path order.
Large fits can also use idle workers to assemble a single spline system
and integrate curvature on its fitted pieces. Sums retain their source order. To reduce waves
near bends, it also fits a curve whose tangents follow local averages of the
input direction. A tolerance-scale outline places knots around bends. When this
outline would need too many vertices, the fitter tries a single cubic B-spline
over the whole stretch. It adds simple knots near arc-length midpoints until
the curve meets the error limits or the input becomes too sparse for further
refinement. These knots keep the first and second derivatives continuous.
Every fit uses all input vertices and must meet the same RMS and maximum
deviation limits. The fitter also tries a third-derivative penalty on the
outline-guided and arc-length fits. On open spans with regular sampling it
scores accepted candidates by integrating the squared third derivative with
respect to normalized source arc length.

On closed loops without long straights or protected corners, the fitter compares evenly spaced
knots along the input arc length, including across the seam. It tries finer
spacing even after a fit meets the position limits, subject to the control
budget and available input points. The score also accounts for changes in
curvature and in the plane of bending.

For paths with uneven sampling, the fitter also tries a grid with local knot
spacing if the control budget allows it. On open spans it places a simple knot
where one edge is more than 1.5 times as long as its neighbor. On closed loops
it brackets length ratios above 2 with a pair of simple knots. Open fits
next to straight moves also use these pairs when both runs have at least
three edges. This lets a densely sampled blend meet a broad arc without
introducing a corner. Within each run of similar spacing the fitter distributes knots by
arc length. For runs of one or two edges, the fit also measures each edge at
its one-third and two-thirds points. On open spans the fitter also tries these
extra samples with the outline knots before using the direction guide.
When comparing candidates for these paths,
the fitter integrates the magnitudes of the third derivative and curvature
change rates. This favors a single short transition over repeated oscillations.

When a blend leaves a straight with zero curvature, the fitter also checks
where it meets an arc. The point spacing can stay nearly constant through
this transition. The fitter looks for low curvature followed by three
consistent turns in 3D. If the spacing grid misses the start of the arc,
it tries a simple knot there and a denser grid on the blend. The knot
allows the curvature to change continuously without fixing the curve to
that vertex. The fitter compares the candidates by total variation and
keeps the same RMS and **Noise allowance** limits.

If these grids cannot fit a closed loop, the fitter tries a sparse outline
before using the denser direction-guided fit. It compares a short chord across
each bend with the offset expected at a sharp turn. For an isolated rounded
bend, it centers the knots on the local tip and can add a second pair to follow
the blend without adding knots along the rest of the path. When several
outline vertices describe one bend, the fitter can place knots farther apart
on the longer approach. On this outline grid the smoothing distance used for
the third-derivative penalty is based on the smaller of the local and mean
knot spans. On spans shorter than half the mean, the fitter limits smoothing
to half a local span to keep a long arc from distorting an adjoining fillet.
The exact start of the loop can also receive extra knots to keep noise near
the seam local. If fitting the sides requires more knots, the fitter can
subdivide the coarse intervals in proportion to arc length while keeping
the knots around the bends.

On the first refined grid, the fitter assigns spare knots to bends with
above-average squared curvature, estimated over the same arc length along
the loop. It uses a common smoothing distance across the resulting spans
so shorter knot spacing on a rounded corner does not weaken the penalty.
Very short intervals around sharp turns and the fixed seam retain local
smoothing. A denser retry can use spare knots for densely sampled fillets.

For difficult loops, the fitter refines the coarse grid before splitting the path.
The initial fits estimate mean squared error from the vertices using the
trapezoidal rule. This can overestimate the error when the input crosses
the fit between vertices. The refined grids use five-point Gauss–Lobatto
quadrature on each input edge, split at spline knots, to integrate the
squared error exactly. The solver can give more weight to individual high
errors, while the acceptance check uses the original quadrature weights.
Within the usual control budget the integrated fit must also meet the vertex
RMS limit. A second refinement can double the control budget and use the
integrated RMS alone. The continuous deviation check still bounds
the entire curve against the full input polyline at **Noise allowance**.

Turns inside a fitted span stay free to move within tolerance.
With **Corner detection** off, the curvature comb can still show tall teeth
where the curve has to follow a sharp turn within that tolerance.

Only the selected curve is sampled. If a single curve cannot meet the limits,
local retries isolate failing regions
and bisect oversized stretches as needed. Endpoints and detector-protected corners stay exact.
At an internal retry split, the fitter estimates a shared unit tangent and a
3D curvature vector from the incoming and outgoing edges. Both fits use the
same first and second derivatives with respect to source arc length. If either
fit fails the error checks, both sides retry with the source edge direction and
zero curvature. Adjacent fitted cubics meet at a simple knot with C² continuity,
which gives G² continuity at the join. This also applies across the closing cut
of a fitted loop. Protected corners keep independent tangents. The guarantee
applies to the analytic curve. Linear G-code approximates it with chords.
Fine output tolerances can increase the point count.
When an output chord exceeds the chord tolerance, the sampler bisects its
spline interval and checks both replacement chords. Local repairs can shorten
individual steps relative to the initial graded spacing.

- **Noise allowance** bounds the deviation of the fit from the input. The default
  is **0.025 mm**. Zero bypasses fitting.

With fitting alone, the result retains the analytic B-splines. The viewport draws
a display mesh for each curve. Enable Adaptive resampling and run **Apply filters**
to generate linear G-code. Export checks the geometry of the last applied result.

### Adaptive resampling

With fitting enabled, Adaptive resampling places points directly on the fitted
B-spline. **Path tolerance** bounds the deviation of each chord from the curve
and defaults to **0.001 mm**. The spacing guide uses curvature, arc length and a
gradient of 0.02 mm/mm across adjacent fitted pieces. Endpoints, loop closure
and protected corners stay exact.
The total deviation from the imported path can reach Noise allowance plus Path
tolerance before float32 storage and export rounding. **Inspect** reports the
combined time for fitting and direct sampling.

With fitting disabled, and on stretches retained as polylines, Adaptive
resampling simplifies the original edges. Point count can only decrease or stay
the same on these stretches. Zero Path tolerance bypasses Adaptive resampling.

For polyline input the filter estimates the number of chords from local curvature, then tries a
spacing gradient of 0.02 mm per millimetre of path at that same count. If the
new placement exceeds the tolerance, the filter refines the curvature-based
placement so a tight bend can receive extra points locally.

### Collinear filter

Enable this stage to remove intermediate vertices on nearly straight XYZ runs.
**Collinear tolerance** is the maximum distance of the removed vertices from
the replacement chord. It defaults to **0.001 mm**. Zero bypasses the filter.
The filter works on imported polylines and on linear output from Adaptive
resampling. It preserves direction reversals, protected corners, endpoints,
loop closure and analytic spline stretches. When several filters are enabled,
their deviation allowances add up.

## Curvature comb

In **Inspect**, click **Calculate comb** to inspect the displayed cutting path in 3D.
**Outward** (default) points the teeth away from the local center of curvature.
Choose **Inward** to point them toward it. Switching direction flips the teeth
and their envelope immediately without recalculating the comb.
Analytic spline results use cubic derivatives. For polylines, including
resampled paths, the comb estimates curvature from three points. When the
points are too close for a reliable direction, it tries wider spacing within
the same span. It stops widening when the change exceeds the estimated effect
of coordinate rounding. A bend too small to resolve produces a zero-length
tooth. The comb can switch sides at a genuine inflection. Each side of a
protected corner is measured separately, with a break in the envelope.
**Scale** multiplies curvature in 1/mm by a
fixed factor in square millimetres. At the default scale of 100 a 20 mm radius
produces a 5 mm tooth. **Spacing** controls the distance between teeth along
the path. Keep **Curvature comb** checked to recalculate it automatically
after opening a file or applying filters successfully. Uncheck it to hide the
comb and stop automatic updates.

## G-code Configurator

Open **Settings → G-code Configurator** or click the profile in the status
bar. The two starter files cover Generic G-code and Masterwood Project
500. Masterwood uses G172 for rapid travel, G101 for cutting and reversed Y
and Z coordinates. The profile also reads material dimensions and tool data.

### Manage profile files

Choose **Open profiles folder** to find the `profiles` folder beside the active
`config.json`, including when using `--config`. Each `.prp` file holds a complete
UTF-8 JSON profile. To transfer a profile, copy its file into this folder
and reopen the configurator. PathRefine also reads this folder on each import.
If a file is invalid or a name is duplicated, the configurator identifies
the skipped file. Keep the existing keys and array sizes when editing JSON.

PathRefine creates the folder from the packaged `profile-templates` files
only when the folder is missing. **Rename** selects the editable name.
Saving updates the filename and replaces unsupported filename characters
with hyphens. **Delete** asks for confirmation. Both starter profiles can be
renamed or deleted. An empty folder stays empty, including after updates.
Opening G-code with no profiles lets you create one from the source.

**Save profiles** leaves the rules of an open document unchanged, even after
deletion. Use **Apply** to reinterpret it. If older settings contain custom
inline profiles, the first settings save preserves the original file as
`config.json.bak` (numbered if needed). Recreate custom rules as `.prp`
files in the configurator.

### Teach a format from examples

1. Open a file. Select **New** or **Copy** to start a profile. Give it a
   unique name. Editing an existing profile changes that profile directly.
2. Select a command, field or entire movement line in **Source**, choose its
   role in **Selection** and click **Assign**. For example, assign
   `MOVE|0|0|5` to **Rapid move**, then `CUT|10|20|0` to **Linear move**.
   The editor proposes the pipe separator and three numeric columns. Check
   the proposed mapping before applying it.
3. In **Motion**, set the command words, initial units and positioning mode.
   The default is absolute millimeters. The standard profile recognizes G90,
   G91, G20 and G21, including changes within the file. A program needs a
   known absolute XYZ position before relative moves can be interpreted.
4. In **Fields**, enter prefixes such as `X` or `U=`. Use `@1`, `@2` and
   `@3` for bare numeric columns after the command. Set the order using
   `XYZF` in the desired sequence. Use **Space**, **Tab**, a literal delimiter
   or an empty separator for compact words. Axis values are multiplied by
   their scale and converted to millimeters. Negative scales reverse axes.
   The writer applies the inverse transformation.
5. In **Headers**, enter one literal per line. A recognition marker anywhere
   in the program confirms a match. If none of the configured markers occur,
   PathRefine asks for confirmation. Header prefixes identify non-motion
   records. An exact position reset line clears the known position. Each
   material dimension uses its own prefix followed by whitespace and a number.
6. Check **Output sample** and **Diagnostics**. Click a diagnostic
   to jump to its source line. The editor displays 250 lines per page and
   analyzes the full file in the background. **Apply** saves profiles and
   uses the selected interpretation. **Save profiles** only saves the profile
   list. **Cancel** discards the dialog changes. Use the main 3D view after
   applying the interpretation. Export still previews any new travel moves.

### Export and limits

PathRefine edits linear XYZ runs in place in a copy of the source. It keeps
headers, comments, setup, tool and spindle changes, rapid travel, entry
plunges and trailers. An unchanged path produces a byte-identical file.
Input may be UTF-8, single-byte text with ASCII motion words or BOM-marked
UTF-16 in either byte order. Mixed line endings are preserved outside edits.

Arcs, cycles, expressions and unknown instructions are preserved verbatim.
They interrupt the path. Cutting resumes once the command, units, positioning
mode and absolute coordinates are known again. After an unknown instruction,
explicitly reestablish units and positioning mode in the source if needed.
Cycle blocks remain excluded through G80. The preview only shows recognized
geometry. PathRefine does not execute macros or simulate a machine controller.

**Output** controls coordinate precision and signs. Automatic precision uses
the highest coordinate precision of a run with a minimum of six and a maximum
of twelve decimal places. Incremental output accounts for previously rounded
positions. Line numbers stay local to the changed run. With **Number step**
set to **Automatic**, a resized run with uniform numbering uses the available
integers between its original labels. Decimal rollovers such as
`N999980 N999990 N0 N10` are supported. A positive step specifies a fixed
increment for strictly increasing runs. Each new number must fit inside
the original range. For verified decimal `*checksum` suffixes, enable XOR of
all preceding bytes on the line. Incompatible numbering or checksums block
changes to that run.

Deleting a fragment can require new travel. Set an explicit **Clearance Z**
in millimeters above both endpoints, a rapid command and a plunge feed
(or use the source plunge feed). PathRefine requires a known cutting feed
and a named feed field to restore cutting conditions. Check the new paths
and their code in **Review new travel moves**. Only **Confirm and save**
writes the reviewed bytes. This preview does not check for collisions.

PathRefine reparses generated moves before atomic saving. If it cannot
preserve a boundary position or motion state, the export stops with a line
number. Review generated programs for the intended machine before use.

Installed applications save settings in Qt's per-user configuration directory.
Use `pathrefine.exe --config C:/path/to/config.json` to select a file explicitly.

## Build from source

PathRefine uses C++17, Qt 6.8 or newer and CMake 3.24 or newer. The CMake
presets use Ninja. The 3D preview requires an OpenGL 2.1 context.

### Windows with MSYS2

Install MSYS2 in `C:\msys64` and run the following in a UCRT64 terminal.

```sh
pacman -Syu
pacman -S --needed mingw-w64-ucrt-x86_64-{gcc,cmake,ninja,qt6-base,qt6-svg,qt6-translations}
cmake --preset release
cmake --build --preset release --parallel 4
./build/release/bin/pathrefine.exe --config PathRefine/config.json
```

Use the `debug` preset for debug symbols. To create a standalone ZIP, close
the packaged application and run the following in PowerShell.

```powershell
& .\scripts\package_windows.ps1
```

The script verifies the ZIP against the staged files, publishes `dist/PathRefine/`
and `dist/PathRefine-<version>-Windows-x64.zip`, then removes older Windows ZIPs.

### Linux desktop

Install a C++17 compiler, CMake, Ninja and the Qt 6 development packages for
Base, OpenGL, SVG and Test. From the repository root, run the following commands.

```sh
cmake --preset release
cmake --build --preset release --parallel 4
./build/release/bin/pathrefine
```

### Linux AppImage

To rebuild, run `./scripts/package_appimage.sh` from the repository. The first
build downloads a Debian 13 build environment and the packaging tools into
`build/`. The script uses Bash, curl, GNU tar, coreutils, flock and bubblewrap
with unprivileged user namespaces. It checks the packaged version before
publishing `dist/PathRefine-<version>-x86_64.AppImage`.

### Package Windows x64 on Linux

On x86_64 CachyOS or a compatible Arch Linux host, run the following command
from the repository root.

```sh
./scripts/package_windows.sh
```

The host needs Bash, bubblewrap with unprivileged user namespaces, curl,
bsdtar, GNU coreutils, xargs, flock, pgrep and the system libraries required
by Wine and PowerShell. No administrator access or system-wide MSYS2
installation is required.

The first run downloads Wine, PowerShell and the MSYS2 UCRT64 toolchain
(including Qt) pinned in `scripts/windows-linux.sha256`. It checks each
SHA-256 digest before extraction. Keep about 3 GB free. The compiler,
Wine prefix and build files are cached in `build/windows-linux/`. Deleting
`build/` or changing the manifest triggers a fresh setup on the next run.

The build runs without network access and uses `scripts/package_windows.ps1`
to publish the same verified Windows bundle and ZIP as a native Windows build.
Close the packaged application first. Keep user data outside the replaceable
`dist/PathRefine/` bundle.

## Validation and source layout

- `src/compute/` implements the filtering algorithms. `src/core/` owns document
  state, the pipeline and selection. `src/gui/` contains the Qt interface and
  OpenGL preview. `src/io/` handles profiles, interpretation and source-preserving export.
- `Toolpath_Testing/` holds supplied G-code.
- `src/tools/validate.cpp` provides an optional command-line tool for auditing
  import, filtering, cache reuse and export on supplied linear G-code programs.
  It writes JSON, Markdown and generated programs under its output directory.
  The distance audit compares each sample with every target edge, so it is
  best suited to small and medium inputs.

Run the configuration tests after building the release preset.

```sh
ctest --test-dir build/release --output-on-failure
```

Build and run the optional validator from the repository root.

```sh
cmake --build --preset release --target pathrefine-validate --parallel 4
build/release/bin/pathrefine-validate --output build/release/validation \
    Toolpath_Testing/noisy_3d_bowed_square.prg \
    Toolpath_Testing/planar_wave_g2_continuity.nc
```

## License

PathRefine is licensed under the [GNU General Public License, version 3 only](LICENSE)
(`GPL-3.0-only`). You may use, modify and redistribute the program under those
terms. Sections 15–17 cover the disclaimer of warranty and limitations of
liability to the extent permitted by applicable law.

The Windows ZIP includes `PathRefine/LICENSE`. The Linux AppImage includes
`usr/share/licenses/PathRefine/LICENSE`. When distributing binaries, make the
corresponding source code available as required by section 6 of the GPL.

Qt and other third-party components retain their own licenses. Both packages
include this README and a `THIRD_PARTY.md` inventory beside `LICENSE`. The
inventory lists the libraries and plugins in that build and points to their
license texts and source packages. In the repository, the shared notes are
in `resources/THIRD_PARTY.md`.
