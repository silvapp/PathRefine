# Repository Notes

## Shape

- Native application: `src/`; entrypoint: `src/main.cpp`, executable `pathrefine`.
- GUI is Qt 6 Widgets + QOpenGLWidget. `src/gui/main_window.cpp` builds the window; keep event wiring and asynchronous workflows in `src/gui/controller.cpp`.
- GUI helpers: `filter_editor` parses parameter widgets, `camera` handles navigation, `scene` builds geometry, `gl_view` renders and handles preview input, `theme` owns styling.
- Core state and workflows: `src/core/document` owns source/current state, cache and undo; `toolpath` owns geometry/metadata conversions and rapid links; `filter_pipeline` owns stage execution/signatures; `config` owns canonical JSON settings; `selection` owns partial-edge selection and deletion.
- G-code profiles, interpretation and source-preserving export live in `src/io/gcode_profile`, `src/io/gcode` and `src/io/gcode_writer`. Keep the example editor in `src/gui/gcode_configurator`. The profile store in `src/io/profile_store` loads editable `.prp` files beside the active settings file and seeds a missing profiles directory from `resources/profile-templates`. Do not reintroduce machine names or rules in code.
- Corner detection in `src/compute/corner_detection.cpp` is the first of five fixed, independently switchable filters, followed by Corner rounding, Cubic B-spline fitting, Adaptive resampling and Collinear filter. It measures XYZ turns on an RDP outline at its own tolerance (0.025 mm by default, zero uses the complete polyline), returning vertex indices local to each cutting segment. The enabled detector supplies the anchors. Subsequent geometry filters remap them as they join spans, preserving exact occurrences through changes in sampling and self-intersections.
- Corner rounding in `src/compute/corner_rounding.cpp` starts disabled with Maximum deviation 0.01 mm and Chord tolerance 0.001 mm. Corner detection starts enabled with a 30° minimum angle. Cubic B-spline fitting starts enabled with a Noise allowance of 0.025 mm. Maximum deviation controls the blend and Chord tolerance controls sampling. It considers every change of direction, respects anchors supplied by Corner detection and checks multi-edge cubic transitions against the full source path. Automatic sampling (zero chord tolerance) reserves 10% of the maximum deviation. Coarser manual sampling also checks the replacement against the original polyline. The sampled result passes to subsequent filters without new anchors. Inspect reports rounded, protected and skipped counts from the cached filter result.
- Noise smoothing: `src/compute/noise_smoothing.cpp` fits cubic 3D B-splines using weighted constrained least squares, with bounded deviation and exact endpoints/protected corners. Spline fitting uses all input points between the anchors supplied by a preceding detector. Without anchors it fits the entire open or periodic segment. When the coarse outline exceeds the local control budget, it first tries one globally fitted spline with simple knots refined by source arc length. The same RMS and continuous deviation checks apply before accepting the fit. Spans that still fail use local retries. Output density comes from the fitted spline curvature and the chord tolerance. Adaptive subdivision provides quadrature panels. Standalone fitting retains analytic splines and a viewport mesh. Linear G-code export requires applying Adaptive resampling to a spline result. With Adaptive resampling active, the pipeline retains accepted analytic fits, joins adjacent retry pieces at simple knots with shared first and second derivatives in source arc length, and samples the curve directly with the adaptive tolerance and gradient 0.02. Noise allowance then applies to the fit itself. Three symmetric averages of consecutive arc increments smooth changes in spacing and wrap through periodic seams. Chords may cross spline knots. Each constituent Bezier control hull is certified against the complete output chord. Failed chords are bisected and both children are certified. Exact anchors are preserved. Output may contain fewer or more points.
- Reuse `src/compute/spline_math.hpp` and `src/compute/polyline.hpp` for shared numerical geometry. Spline-to-input deviation checks, output sampling and chord certification live in `src/compute/spline_sampling.cpp`.
- Adaptive resampling of polylines: `src/compute/adaptive_resampling.cpp` uses only path tolerance (application default 0.001 mm). It predicts gradually graded spacing from curvature on a balanced, tolerance-scale chord outline and samples the complete original polyline via cumulative density. The curvature predictor targets half the tolerance as chord error and budgets chords using a bidirectional spacing gradient of 0.10 mm/mm. A tighter 0.02 mm/mm gradient redistributes the same number of chords. If this proposal fails certification, refinement uses the local curvature profile to avoid spreading a sharp bend's density increase along the entire path. The outline only guides density; complete original subpaths certify replacement chords against the full tolerance with monotone projections. The gradient controls the spacing guide; normalization to the chord budget, local repairs and sparse input affect the final chord lengths. When a detector has supplied protected vertices, each span between them is resampled with exact endpoints. Without anchors the full segment is resampled with the ordinary distance certificate. Endpoints and loop closure remain exact; point count never increases. Failed global candidates retry at doubled density up to eight times, capped at one interval per source edge. Intermediate interval counts are checked after a later global candidate passes. Failed chords are split locally at source vertices near arc midpoints until each child passes the complete original-subpath certificate. The smallest certified local repair is compared with any passing global proposal; if no reduction is certified, the source is retained. Use after smoothing; final float32 storage/export rounding still apply. See `docs/path_filters.md`.
- Collinear filter in `src/compute/collinear_filter.cpp` removes intermediate polyline vertices within its independent tolerance (default 0.001 mm, zero bypasses). It preserves protected corners and analytic spline stretches.
- Corner diagnostics come from the enabled Corner detection filter. `Document` caches the detected positions with the filter result. The preview draws a red overlay with the count, including zero. Filter edits preserve the displayed diagnostics until the next successful filter run. Deleting path geometry or undoing a deletion clears them.
- Assets: `resources/icons/`. Local user data: `PathRefine/config.json`, `PathRefine/profiles/`, `PathRefine/gcodes/`.
- Use `Toolpath_Testing/noisy_3d_bowed_square.prg` as the default sample for toolpath filter testing.
- Optional G-code audit tool: `src/tools/validate.cpp` builds as `pathrefine-validate` on request and is excluded from the user bundle. Historical reference outputs are archived in `docs/history/fixtures/`.
- Build/install rules: `CMakeLists.txt`, presets: `CMakePresets.json`. Packaging: `scripts/package_windows.ps1` on Windows, `scripts/package_windows.sh` for Windows x64 from Linux and `scripts/package_appimage.sh` for x86_64 Linux.
- Documentation: [README.md](README.md) for setup, workflow and manual validation.

## Commands

- On Windows, run development commands in MSYS2 UCRT64 or prepend `C:\msys64\ucrt64\bin` to PowerShell's `$env:PATH`; the Windows scripts do this themselves.
- Configure: `cmake --preset release` (Qt >= 6.8, CMake >= 3.24, C++17, Ninja).
- Build: `cmake --build --preset release --parallel 4`.
- Debug: replace `release` with `debug` in configure/build preset commands; outputs go to `build/debug`.
- Run: `build/release/bin/pathrefine.exe`.
- Build the optional validator: `cmake --build --preset release --target pathrefine-validate --parallel 4`.
- Validate sample programs: `build/release/bin/pathrefine-validate.exe --output build/release/validation Toolpath_Testing/noisy_3d_bowed_square.prg Toolpath_Testing/planar_wave_g2_continuity.nc`.
- Windows package: `scripts/package_windows.ps1` on Windows or `./scripts/package_windows.sh` on x86_64 Linux. Linux AppImage: `./scripts/package_appimage.sh`.

## Generated files and local state

- `build/release/` is the Windows Release build; `build/debug/` is the Debug build.
- Windows packaging verifies the staged ZIP against the bundle. After publishing both, it removes older PathRefine ZIPs from `dist/`. It refuses to replace a running packaged application. Preserve the current distribution unless the task replaces it.
- Before updating the distribution, close the running packaged PathRefine normally on the user's behalf; the user has authorized this for future updates.
- `project(PathRefine VERSION ...)` in `CMakeLists.txt` is the sole version source for the application, Windows version resource and ZIP name. For every completed change to PathRefine, increment the second integer of the two-part version once before building and packaging (for example, 0.155 to 0.156).
- Both packages include LICENSE, README.md and a generated THIRD_PARTY.md. Keep the shared notes in `resources/THIRD_PARTY.md`. Check the Windows DLL mappings and AppImage runtime notices when updating dependencies. Verify the notices and corresponding source availability before publishing.
- Keep generated exports, screenshots, JUnit reports, logs and one-off benchmarks under ignored `build/`. Historical reports and the archived Noise investigation are in `docs/history/`.
- `PathRefine/config.json`, `PathRefine/profiles/` and `PathRefine/gcodes/` are user data. `Toolpath_Testing/` contains supplied sample programs; do not confuse either with disposable generated exports.

## Edit Rules

- Always use English for code, identifiers, comments, documentation, GUI text, dialogs, tooltips, status messages, errors, logs, and command-line output. Preserve user-supplied filenames, program contents, metadata, and reference fixtures in their original form.
- Before describing an algorithm or claiming it is absent, inspect its current implementation and relevant helper calls, including preprocessing and output sampling. Distinguish the main algorithm from auxiliary algorithms; names and high-level documentation alone are insufficient evidence.
- Keep new code in existing module boundaries. Avoid growing `main_window.cpp` when a controller or helper fits.
- Reuse typed `Toolpath`/`Segment` helpers for normalization, float32 storage, metadata and rapid links. Keep double precision between filter stages and retain the existing final quantization boundary.
- Use `Document` for multi-field state changes, cache invalidation and undo. Worker threads own document copies; only the GUI thread commits results or touches widgets.
- Keep parameter parsing in `FilterEditor` and config normalization in `src/core/config.cpp`.
- Use C++17, 4-space indentation, grouped includes and `snake_case` consistent with surrounding code.
- Build native targets before tests. Do not enable fast-math or floating-point contraction for numerical kernels.
- After every successful build that includes changes, update the runnable Windows PathRefine distribution and its ZIP in `dist/` to the newly built version as part of the same task. Use the existing packaging scripts; updating only the executable under `build/` is not sufficient. Preserve user configuration and G-code data during the update.
- Add focused QtTest/CTest coverage for changed filtering, G-code, configuration or GUI behavior. Reference fixtures describe expected behavior; do not regenerate them merely to make a regression pass.
- Keep independent geometric checks and import/export edge cases. Remove a duplicate test only when its inputs, options and assertions are covered elsewhere; retain unique reference outputs unchanged. See [fixture provenance](docs/history/fixtures/README.md).
- Verify documentation against current source, scripts and reports. Label historical measurements with their date and environment; do not present an old report or configured CI workflow as a current successful run.

## Architecture

- Do not preserve backward compatibility. Remove obsolete paths instead of adding compatibility layers, fallbacks, or migrations.
- Choose the simplest implementation that fully meets the current requirements. Avoid speculative abstractions, configuration, and indirection.
- Grow the system in layers. Start from the smallest version that works end to end, and add each new capability on top of a product that already works. Never trade a working product for unfinished complexity.
- Keep components modular and concerns clearly separated.
- Prefer established, well-maintained libraries when they reduce overall complexity or improve reliability. Do not reimplement common functionality without a clear reason.
- Lean on the dependencies already in the project before writing your own implementation or adding packages. Do not assume a library lacks a capability without checking its documentation and types.
- Make architectural decisions for the long term. Do not accept a stopgap that only works for now and is meant to be replaced later.
