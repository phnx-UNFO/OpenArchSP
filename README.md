# OpenArch Swept Paths

<p align="center"><img src="docs/assets/openarchsp-logo.svg" alt="OpenArchSP" width="640"></p>

OpenArch Swept Paths is a standalone desktop application built with Python, PySide6 (Qt), ezdxf and Shapely, with a small Rust helper for DWG conversion. The app imports DWG and DXF drawings and saves editable .oasp projects or DXF exports. GitHub Actions packages it on native Windows, macOS and Linux runners.

## Downloads

Open the repository’s Actions page and choose the latest successful Build installers run. Download the artifact for your platform and unzip it:

- **Windows x64:** Run the OpenArch Swept Paths Setup executable.
- **macOS Intel or Apple Silicon:** Open the matching disk image and drag the app into Applications. Builds are unsigned and not notarized, so macOS may require approval on first launch.
- **Linux x86_64:** Make the AppImage executable and launch it. It is built on Ubuntu 22.04 and targets compatible glibc-based distributions.

Actions artifacts are retained for 14 days. A matching version tag publishes permanent downloads under Releases. The current release is v0.2.4.

## Current workflow

1. Open a DWG or DXF site drawing as a base layer. DWG files are converted to a temporary DXF for processing; the original DWG is never modified.
2. Work in the dark CAD-style canvas. Middle-drag pans across an extended workspace beyond the drawing extents; the wheel zooms and View → Zoom to Extents reframes the imported drawing.
3. Choose a design vehicle. AP-G34-based editable axle and coupling profiles load automatically where available. Review **Source / model** and use **Edit template** to inspect or change the profile; the displayed length and width then come from that geometry.
4. The **ribbon** has five tabs: **Settings** (site location, vehicle library, vehicle templates), **Path** (design vehicle and **Place vehicle**, paths, drawing and editing waypoints, Steering controls, Calculate), **Site** (boundaries, drawn lines, hiding underlay elements, parking lots and the AS/NZS 2890.1 design envelope), **Visualisation** (fit view, envelope, vehicle, wheel and start/end layers, vehicles on route, playback, clearance check, the Display panel) and **Export** (paths DXF, drawing DXF, analysis report, snapshot frame). The **View** menu shows and hides the panels and pins the Steering controls; the **Vehicle** menu saves custom vehicles and applies the minimum radius. Each tab is split into named groups. Undo and Redo stay at the right of the tab row. To **place a vehicle**, choose the design vehicle on the Path tab, then **Place vehicle**: the first click sets the vehicle's steer axle (or body centre for a rigid preview vehicle), moving the pointer turns it inside a 360° protractor whose forward-facing section is bold, and a second click fixes the start. Hold Shift to snap to 15°, or press Space to turn it 45° anticlockwise. The placed position becomes the path's green first waypoint, and drawing continues so the next clicks add waypoints. Selecting the green waypoint later shows the protractor again: press and drag on the ring to turn the vehicle.
5. **Steering controls** is a floating window that opens for whichever waypoint is selected; drag its title bar to move it, or drop it on the right-hand column to dock it there. With no waypoint selected it says so. A waypoint that is driven through uses the default steering mechanics and shows the wheel angle the vehicle passes it with. Press **Full stop** to make the vehicle halt there: the gear selector appears, the leg after the stop is driven in that gear, and the road-wheel angle can be set while stopped (**As driven** keeps the angle it arrives with). The gear can only change at a full stop, so a three-point turn is drawn as forward to a full stop, then reverse. The start and the end are always stops: the start sets the first gear, the starting wheel angle and the heading, and the end sets the wheel angle at the finish. Full stops show as larger red waypoints. Older projects open with a full stop wherever they changed gear. Reversing steers the leading rear axle along the drawn path and finishes when the steer axle reaches the waypoint; articulated vehicles are not yet steered by their trailer when reversing, so tight reverse bends with trailers can jackknife.
6. The right-hand **Parameters** panel is split into collapsible **Vehicle parameters** (the vehicle, path and profile settings) and **Path parameters** sections. Path parameters lists every path with its vehicle and a collapsible log of its waypoints, gears, start heading and wheel angles. Double-click a path name to rename it. Selecting a path shows its vehicle in Vehicle parameters; selecting a waypoint selects it on the drawing.
7. Create named paths from the toolbar selector. Move the cursor to preview the next waypoint before clicking. The fast, lower-resolution candidate steer-axle path, swept envelope, body-edge traces, axle and wheel paths, and articulated vehicle pose update as the cursor moves. The candidate marker turns red when the model exceeds steering, path-following or articulation limits. Clicking commits a node; drag nodes after finishing to edit them. Right-click or press Enter to finish; Backspace removes the last node. Finishing runs the detailed preview in the background. Adjust turn radius, maximum road-wheel angle and steering lock-to-lock time to see the preview respond.
8. Use **Save project** (Ctrl+S on Windows) to keep the drawing, editable waypoints, vehicle profiles, path settings and positions together in an .oasp file. Use **Open** to resume editing. **Paths DXF** exports the swept paths, and **Drawing DXF** includes the background.
9. For configured vehicle geometry, the steering model follows the steer-axle path. Vehicles without geometry retain the rigid preview. The **Detailed swept path** action recalculates on demand. The Display panel controls the OASP-Outside, OASP-Vehicle and OASP-Wheel groups. Start and end articulated vehicle poses are shown by default; use **Vehicle on route** to add more full vehicle poses. Click a placed vehicle to select it (also while the tool is on), then press Delete or right-click to remove it. DXF export includes those selected poses as articulated vehicle blocks with steered wheels, and exports the layer visibility choices using green Outside, white Vehicle and red Wheel layers.
10. **Vehicle → Direction** sets the gear for the next route segment. While drawing, switching it before the next click makes the last waypoint a full stop where the gear changes, then continue placing waypoints. Direction arrows distinguish reverse segments on the route. Enable **Allow dry steering** to set steering while stopped. **Use minimum steer-axle radius** estimates the lead vehicle's tightest kinematic curve from its wheelbase and steering limit. The app does not model stop duration, and articulated trailer limits still need review.
11. Use **Insert waypoint** to add a node on the nearest route segment. Select nodes and press Delete to remove them; drag nodes to edit. The playback slider previews the articulated vehicle along the tracked route.
12. Select site layers in the Display panel and choose **Check clearance** for envelope intersections and nearest distance.
13. **Help → Check for Updates** checks GitHub Releases. Automatic checks can be enabled or disabled in the Help menu; available versions open the release page for the matching installer.

14. **Selecting a waypoint** draws the vehicle standing there, with its wheels turned as driven (at a full stop, as it sets off). Vehicle bodies have a rounded front bumper and an arrow showing which way they are moving. **Copy path** on the Path tab duplicates the active path.
15. **Visualisation › Playback** has **Play**, **Pause** and **Stop**. The vehicle halts at each full stop and turns its wheels in place before it sets off again.
16. **Export › Snapshot** shows a frame marking the area to copy; drag it to move it and drag a handle to resize it. **Copy image**, beside it while the frame shows, copies the area to the clipboard as a PNG. The frame is saved with the project.
17. **Site › Parking lot**: choose 90°, angled (30°–75°) or parallel bays, then click the start and end of the bays' aisle edge. The row turns in 5° steps; hold Shift for 90° steps or Alt to turn it freely. **Edit lot** changes the layout, bay and aisle sizes and side; **AS 2890.1 defaults** resets them. **Place envelope** places the AS/NZS 2890.1 Figure 5.2 parked-car envelope the same way as a vehicle: click to place, move the pointer round the protractor to turn it, click again to fix. **Lot envelopes** shows the envelope in every bay. Check the defaults against the standard for the user class in use.
18. **View › Appearance** switches between dark and light mode; the choice is remembered.
19. **Settings › Location** records the country (Australia or New Zealand), site address, lot and deposited plan. It is saved with the project and heads the analysis report. The grey text in empty fields is a made-up example and is never saved.
20. **Settings › Vehicle library** lists every vehicle loaded, with its type, size and whether it has a template; double-click one to use it. **Edit template** has a **Save to library…** button that saves the template as a new vehicle.
21. The **Playback** group has a scale of the whole route with a thick tick at every waypoint (green start, red full stops, orange end). Click or drag the scale to move the vehicle; click a tick to jump to that waypoint. Playback moves an even distance each frame between the calculated poses, and the wheels follow the curvature of the driven path.
22. **Selecting and editing:** click a path's line, a waypoint, a parking lot, a design envelope, a boundary or a drawn line to select it; the Parameters sidebar shows that element's parameters (and nothing when nothing is selected). Right-click any of them for its options, and press Delete or Backspace to delete the selection. While a path is being drawn, Backspace removes its last waypoint.
23. **Site › Boundary, Draw, Hide Elements and Reveal Hidden** each stay open until you click **Finish** (tick) to keep the changes or **Discard** (cross) to put everything back. Starting another tool also finishes them. The Draw tools (line, rectangle, circle, arcs, fillet, spline, ellipses and pick lines) appear only for Boundary and Draw. **Boundary** marks the site boundary, red and 2 px thicker than the underlay: pick underlay or drawn lines (they highlight under the pointer), drag a window round several, or draw new ones. **Draw** adds ordinary lines, as thin as the underlay; its pick tool copies underlay lines. **Hide Elements** hides the underlay lines you pick. **Reveal Hidden** turns the drawing pale and shows hidden lines 3 px thick; click the ones to bring back.
24. **Path › Draw path** draws a path by line (click waypoints) or with **Pick line**, which follows a drawn or underlay line from the end nearer the click.
25. **Parking lots** show stretch points: squares at the ends of the row (it snaps to whole bays) and arrows at the ends of the driveway, which runs the length of the bays unless stretched past them. The **+** button adds a row of bays across the driveway. **Lot envelopes** draws the AS/NZS 2890.1 Figure 5.2 envelope in every bay; **Place envelope** places a single standard bay with its envelope, with a protractor.
26. **View › Pin steering controls** fixes the Steering controls at the top of the right-hand sidebar, exactly as tall as their contents.

27. **Snapping and Ortho:** with **Snap to points** on, the cursor snaps to the ends, vertices and centres of drawn lines and of the underlay drawing (a small square marks the point). **Ortho** keeps lines and stretches horizontal or vertical; hold **Shift** to switch it on or off while drawing.
28. **Editing drawn lines:** select a line to show its end points, a spline to show its control points, and a circle or ellipse to show its centre; drag any of them to reshape or move it, or drag the line itself to move it.
29. **Path › Waypoints › Add next point** continues a finished path with new waypoints after its last one.
30. **Export › Report** opens the analysis report: study details (title, parking class, moves allowed, test clearance, standards, movement mechanics, codes, vehicle templates, notes, sources, date of study and revision) and, for each path, a conforming, non-conforming or not assessed heading and findings, with a live page preview. Only crossing a marked boundary makes a path non-conforming; too many moves or less than the test clearance is noted in the findings. A path with no boundary marked, or that the vehicle cannot complete, is not assessed. Each path gets one page: its drawing, with the vehicle standing at the start, every full stop and the finish and its wheels turned, the banner, findings, a table filled in from the analysis (quantity of moves, distance to the nearest marked boundary, boundary lines crossed), a key of the drawn elements, design vehicle and turning radius. **Save** writes an editable Word document (.docx) or a PDF; **Print** prints it.
31. **Selecting with a window:** drag on an empty part of the drawing to select everything in a rectangle.
32. **Unsaved work:** closing or opening another drawing asks to save first. Work is autosaved every two minutes and a few seconds after each change: into the project file once it has been saved, otherwise as a recovery copy (Help › Open autosave folder).
33. **Logs:** each session writes a log to the temp folder (Help › Open log folder) to help develop the app.
34. **Welcome screen:** lists the last ten drawings and projects; click one to open it.
35. **Zoom to extents:** double-click the middle mouse button (or **Fit view**) to show all the work: the visible underlay and everything drawn or placed on it.
36. **Visualisation › Vehicle on route:** point at the route to see the vehicle there with its wheels turned, and click to place it. Click a placed vehicle to select it and Delete to remove it. The Parameters sidebar lists every placed vehicle with its distance along the route, heading, wheel angle and gear. **Finish** keeps the changes and **Discard** puts them back.
37. **Lengths:** while you draw, the length shows beside the line. Select a drawn line to see it again; type a new length and press Enter to change it. A line keeps its first point; rectangles have a width and a height, circles a radius.
38. **DXF exports** use the underlay's coordinates and units, so they land on it when imported into Revit or CAD by origin.
39. **Smooth driving:** with dry steering the wheels follow the path itself instead of hunting for it, so they turn steadily in playback and when a vehicle is placed on the route, and the steer axle stays on the path. The swept area also covers the ground between calculated positions, so its outline has no steps and no longer comes out slightly small.
40. **Vertical:** add a section drawing (DWG or DXF) to the project to check ramps and headroom. Pick or draw the ground, overhead lines and boundaries, choose the vehicle and which way it faces, and the page shows the tightest spots, the area the vehicle sweeps and any grade change that needs a transition. **Copy image** and **Section DXF** take the result out; the DXF keeps the section's own position and scale. The section is saved in the project.

The source drawing is never overwritten. Saving a copy of a DWG-based project creates a DXF copy containing the converted base drawing and overlays. DXF units are read when available; unitless files default to metres and expose a drawing-units-per-metre control. DWG conversion uses bundled acadrust (MPL-2.0); see THIRD_PARTY_NOTICES.md. Conversion may not preserve every proprietary/custom object, and the viewer only displays its supported model-space entity types.

The AP-G34-23 profile set includes passenger vehicle, service vehicle, truck/bus, semi-trailer, B-double, B-triple, A-double and A-triple definitions. See [the profile source notes](docs/AP-G34-vehicle-profiles.md) for figure references and assumptions. User-edited geometry profiles are saved locally between runs.

## Model limits

Configured profiles use a low-speed, no-lateral-slip kinematic model with a pure-pursuit driver (or, with dry steering, wheels set straight from the path) and curvature-ramped paths. Steering is rate-limited unless dry steering is enabled. It calculates forward and reverse motion, inside/outside front wheel angles, trailer motion through coupling chains, axle and wheel trajectories, body envelopes, articulation, and axle off-tracking. It displays target and actual steer-axle paths, reports path error, and flags steering saturation or an incomplete turn.

This is an early kinematic milestone, not a complete vehicle dynamics or PBS assessment tool. It does not model tyre forces, load transfer, high-speed transient response, or the position and duration of stationary steering. The minimum radius control applies the lead bicycle-model geometry; articulated combinations may need a larger radius for trailer articulation and clearance. Some lateral axle tracks and multi-trailer coupling offsets are estimated from AP-G34-23 dimension figures, and the default 35° steering stop is an OpenArch assumption. Clearance analysis checks supported CAD entities on selected layers and does not infer design intent. Review profile source notes and verify project vehicle data before design use. Austroads describes its design-vehicle library, turning templates and software parameters in [AP-G34-23](https://austroads.gov.au/publications/road-design/ap-g34); NHVR's [PBS standards](https://wws.nhvr.gov.au/road-access/performance-based-standards/the-standards) define additional assessment measures and model verification requirements.

The drawing viewer currently renders model-space LINE, LWPOLYLINE, POLYLINE, CIRCLE, ARC, ELLIPSE and SPLINE entities. Section drawings also show lines inside blocks. Paper space, blocks, text and other entity types are not yet displayed.

The vertical check is a static side view of a single vehicle, without suspension travel or load. Cars use the AS/NZS 2890.1:2004 ground clearance templates and 2.2 m headroom; the ground clearance, ramp angles and headroom of trucks and buses are assumptions to confirm. Vehicle combinations are not covered.

## Development setup

Requirements: Python 3.11 or newer and a working desktop environment supported by Qt.

PowerShell:

    cd OpenArchSP
    py -m venv .venv
    .\.venv\Scripts\Activate.ps1
    python -m pip install --upgrade pip
    python -m pip install -e .
    openarchsp

On macOS or Linux, activate the environment with source .venv/bin/activate.

## Roadmap

- Populate the vehicle catalogue with verified Austroads axle, body and coupling geometry.
- Calibrate the path-following controller against Austroads paths and support measured steering behaviour for different vehicle classes.
- Add printable simulation reports and validate clearance checks against varied project drawings.
- Validate profiles and outputs against Austroads templates and jurisdictional requirements before design use.
- Broader CAD entity rendering and DWG conversion fidelity.
