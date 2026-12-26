# Drone center of mass

A browser tool that calculates a drone's 3D center of mass (COM) from its components: their masses, positions, sizes and orientations. It needs no installation: open `index.html` in Chrome, Edge, Firefox or Safari. The page loads Three.js from a CDN, so the 3D view needs internet access. Without it, the tables and calculations still work.

## Running it and sharing it

| Option | How | Who can use it | Where saved configurations live |
|---|---|---|---|
| **Run on your computer** | Double-click `index.html`, or drag it into a browser window | You | That browser's local storage |
| **GitHub Pages** (free public link) | On GitHub: **Settings → Pages → Build and deployment → Deploy from a branch → `main` / `(root)` → Save**. After about a minute the app is at `https://<your-username>.github.io/<repo-name>/` | Anyone with the link (the repo must be public, unless you have a paid GitHub plan) | Each visitor's own browser |
| **Hosted claude.ai version** | Open the artifact link and use its **Share** menu | People you share it with | Shared with the page: everyone sees the same saved list |
| **Send the file** | Email or Slack `index.html`. It is a single, self-contained file | Whoever receives it | Their browser |

Notes:

* All options need internet access for the 3D view, because Three.js loads from a CDN (`cdn.jsdelivr.net`). The tables and calculations work offline.
* To share a specific configuration with someone using GitHub Pages or a local copy, use **Download JSON** and send the file, or commit it to this repo (e.g. in `examples/`). They load it with **Save & import → Import**.
* Updating: edit `index.html`, commit and push. GitHub Pages republishes automatically.

## What it does

| Feature | Where |
|---|---|
| Total mass and combined COM (x, y, z), updated live | readout in the bottom-left of the 3D view |
| Offset of the COM from the **thrust center** (the average of parts marked as motors) or from a custom target point | readout + Optimize tab |
| 3D view of every part, the COM (drafting symbol), its drop line, and the green thrust axis | main view: orbit with left-drag, pan with right-drag, zoom with the scroll wheel |
| Move parts by **dragging them with the mouse** (horizontal plane; hold Shift to move vertically), or use the Move / Rotate gizmo for exact axes, with snapping | 3D view |
| Edit parts as numbers: mass, position, rotation, shape (box / cylinder / sphere), size, colour, opacity | Parts tab (table + editor for the selected part) |
| Turn parts on and off to compare, e.g. with and without an action camera | “On” column |
| Inertia tensor about the COM, principal moments, radii of gyration, mass breakdown | Inertia tab |
| **Optimizer**: finds the smallest part moves that put the COM on the target, within per-part limits | Optimize tab |
| Save named configurations, load them, delete them | Save & import tab |
| Export / import JSON and CSV | Save & import tab |
| **Fusion 360 import** via the bundled script | `fusion/ExportDroneCOM/` + Save & import tab |
| Undo / redo (Ctrl+Z / Ctrl+Shift+Z), keyboard shortcuts | everywhere |

Keyboard shortcuts: `W` move gizmo, `E` rotate gizmo, `F` fit the view, `D` duplicate (the copy is mirrored left/right, which is handy for motors and arms), `Del` delete, `Esc` deselect.

## Conventions

* Body axes: **x forward, y left, z up** (right-handed, FLU). Units: **millimetres and grams**.
* A part's position is **its own center of mass**. Its size and shape are used for the picture and for inertia (each part is treated as a uniform solid).
* Rotation is in degrees, applied as three.js Euler `XYZ` (R = Rx·Ry·Rz). A cylinder's axis is its local z.

## The math

* COM = Σ mᵢ·rᵢ / Σ mᵢ over the included parts.
* Inertia: each part's local tensor (box: m(b²+c²)/12 …, elliptic cylinder, ellipsoid) is rotated (R·I·Rᵀ) and shifted to the combined COM with the parallel-axis theorem. The result is shown in g·m² (= 10⁻³ kg·m²).
* Optimizer: the COM is linear in the part positions, so each axis is solved independently. It minimises Σ wᵢ·Δᵢ² (wᵢ = the part's “move cost”) subject to Σ mᵢ·Δᵢ = M·(target − COM) and each part's min/max limits. The optimum is Δᵢ = clamp(λ·mᵢ/wᵢ, loᵢ, hiᵢ), with λ found by bisection. This gives the exact optimum. When the limits make the target unreachable, it gets as close as the limits allow and reports what is left over. It does **not** check for parts colliding.

## Saving

* In the published (claude.ai) version, saved configurations are stored with the page, so anyone it is shared with sees the same list.
* When you open `index.html` locally, saves go to that browser's local storage. Use **Download JSON** to keep a file or move it to another computer.
* The current working state is also autosaved in the browser.

## Fusion 360

`.f3d` files are a closed, proprietary format, so the app does not read them directly. Instead, a Fusion script asks Fusion for each component's mass, center of mass and bounding box, and writes JSON in this app's format:

1. Assign real physical materials (or mass overrides) in Fusion. Masses come from these.
2. Copy `fusion/ExportDroneCOM/` into your Fusion Scripts folder, or create a new Python script in **Utilities → Add-Ins → Scripts and Add-Ins** and paste in `ExportDroneCOM.py`.
3. Run it with the design open. Choose one part per top-level component (a motor sub-assembly becomes one part) or one per component at every level (a parent's own bodies are separated from its children by subtracting their mass and moment). Then save the JSON.
4. In the app, open **Save & import** and choose the file. Parts named “motor…” become thrust points. If your design is Y-up, tick “Source model is Y-up”.

Imported parts are drawn as boxes the size of their bounding box, centered on their center of mass. The mass and COM are exact. Where Fusion reports them, the script also writes each part's central inertia tensor (`inertia`, g·mm², rebuilt from Fusion's principal moments and axes and checked against its XYZ moments), its surface area (`area`, mm²) and its material. The app uses a part's CAD tensor instead of the box estimate. Editing the part's mass scales the tensor, rotating it with the gizmo turns it, and changing its shape, size or rotation numbers drops it. A parent component whose children were subtracted gets no tensor. This part of the script has been checked against a mock of the Fusion API, not inside Fusion itself.

## Using it with sky3-evtol-sim

[sky3-evtol-sim](https://github.com/ManvikPasula/sky3-evtol-sim) reads these files as vehicle parts (`src/vehicle/parts.js`):

- `node scripts/parts.js export tilt-2p2` writes a sim vehicle's mass items as a drone-com file.
- Open that file here, drag parts or run the optimizer, and save.
- `node scripts/parts.js report tilt-2p2 file.json` shows what importing it changes in the sim: mass, CG, inertia, static margin and sensor mounts. `--parts file.json` flies it in `run-mission.js` or the PX4 SITL runner.

The extra fields the sim uses are kept here when you save:

- `role`: battery, motor, esc, imu, gnss, mag, rangefinder, payload and so on. When missing, the sim guesses it from the name.
- `group`
- `area`
- `material`
- `mesh`
- `rotor`
- `tiltServo`: the name of the sim tilt servo the part moves with.
- `inertia`
- a document-level `sky3` block with `origin`, the sim datum in this file's mm coordinates, and `replaceGroups`, the generated mass groups the file replaces (`["*"]` for a complete CAD model).

## File formats

JSON (`examples/sample-quad.json`):

```json
{ "format": "drone-com", "version": 1, "name": "…",
  "target": { "mode": "thrust" | "custom", "x": 0, "y": 0, "z": 0 },
  "components": [ { "name": "Battery", "mass": 190, "pos": [x,y,z], "rot": [rx,ry,rz],
                    "size": [sx,sy,sz], "shape": "box", "color": "#3a6fd8", "opacity": 1,
                    "on": true, "thrust": false,
                    "opt": { "axes": [true,true,false], "min": [-35,-8,null], "max": [10,8,null], "cost": 1 } } ] }
```

CSV (`examples/simple-parts.csv`): a header row with at least `name, mass, x, y, z`. Optional columns: `size_x, size_y, size_z, rot_x, rot_y, rot_z, shape, color, included, thrust`. Choose the CSV's units (mm/cm/m/inch, g/kg/oz/lb) when importing.

## Files

```
index.html                        the whole app (HTML + CSS + JS, single file)
fusion/ExportDroneCOM/            Fusion 360 export script + manifest
examples/sample-quad.json         the built-in 5" quad sample
examples/simple-parts.csv         a minimal CSV to try the importer
```

## Possible next steps

* Collision / overlap checks, so the optimizer respects physical space
* STEP or STL import for drawing real part shapes
* Discrete optimization (e.g. pick a battery mounting slot from a list)
