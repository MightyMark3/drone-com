"""
Export Drone COM - Autodesk Fusion (Fusion 360) script.

Writes the components of the open design (mass, center of mass and
bounding box) to a JSON file that the "Drone center of mass" app imports.

Install: Utilities > Add-Ins > Scripts and Add-Ins, create a Python script
named ExportDroneCOM and replace its code with this file. Then Run it.

Output units are millimetres and grams in the design's root coordinates.
Masses come from the physical materials assigned in Fusion, so assign real
materials (or override the masses in the app) before exporting.

Each part also carries, where Fusion provides it:
  inertia   central inertia tensor (g*mm^2, root axes, about the part's own
            centre of mass), built from Fusion's principal moments and axes
            and checked against its XYZ moments; omitted when the check fails
            or when a parent component's children were subtracted
  area      surface area (mm^2), used by sky3-evtol-sim's thermal model
  material  physical material name of the first solid body
sky3-evtol-sim (src/vehicle/parts.js) reads these; the drone-com app keeps them.
"""
import json
import re
import traceback

import adsk.core
import adsk.fusion

CM_TO_MM = 10.0
KG_TO_G = 1000.0
PALETTE = ["#3a6fd8", "#e0643c", "#1f8a4c", "#8a5cd6",
           "#c9a227", "#2aa3b8", "#d6457a", "#6b7280"]
THRUST_NAME = re.compile(r"motor", re.IGNORECASE)


def physical(entity):
    """Physical properties at high accuracy where the API offers it."""
    try:
        return entity.getPhysicalProperties(
            adsk.fusion.CalculationAccuracy.HighCalculationAccuracy)
    except Exception:
        return entity.physicalProperties


def central_inertia(pp):
    """Central inertia tensor (g*mm^2, root axes) or None.

    Built as sum(l_i a_i a_i^T) from the principal moments l_i and principal
    axes a_i, which carry no sign-convention ambiguity, and accepted only when
    its diagonal matches the XYZ moments about the origin shifted to the
    centre of mass (parallel axis theorem; the diagonal terms are unambiguous).
    """
    try:
        ok, l1, l2, l3 = pp.getPrincipalMomentsOfInertia()
        ok2, a1, a2, a3 = pp.getPrincipalAxes()
        ok3, xx, yy, zz, _xy, _yz, _xz = pp.getXYZMomentsOfInertia()
        if not (ok and ok2 and ok3):
            return None
        lam = [l1, l2, l3]
        axes = [[a.x, a.y, a.z] for a in (a1, a2, a3)]
        for a in axes:
            n = sum(v * v for v in a) ** 0.5
            if n < 1e-12:
                return None
            a[:] = [v / n for v in a]
        tensor = [[sum(lam[k] * axes[k][i] * axes[k][j] for k in range(3))
                   for j in range(3)] for i in range(3)]
        m = pp.mass
        c = pp.centerOfMass
        c = [c.x, c.y, c.z]
        c2 = sum(v * v for v in c)
        diag_o = [xx, yy, zz]
        diag_c = [diag_o[i] - m * (c2 - c[i] * c[i]) for i in range(3)]
        scale = max(abs(v) for v in diag_c + lam) or 1.0
        if any(abs(tensor[i][i] - diag_c[i]) > 1e-3 * scale + 1e-12 for i in range(3)):
            return None
        # kg*cm^2 -> g*mm^2
        return [[round(v * 1e5, 3) for v in row] for row in tensor]
    except Exception:
        return None


def extras(pp, bodies=None):
    """Optional fields for sky3-evtol-sim: inertia, area, material."""
    out = {}
    inertia = central_inertia(pp)
    if inertia:
        out["inertia"] = inertia
    try:
        if pp.area > 0:
            out["area"] = round(pp.area * 100.0, 1)   # cm^2 -> mm^2
    except Exception:
        pass
    for b in bodies or []:
        try:
            if b.material:
                out["material"] = b.material.name
                break
        except Exception:
            pass
    return out


def box_of(bb):
    return ([bb.minPoint.x, bb.minPoint.y, bb.minPoint.z],
            [bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z])


def union(boxes):
    boxes = [b for b in boxes if b]
    if not boxes:
        return None
    lo = [min(b[0][i] for b in boxes) for i in range(3)]
    hi = [max(b[1][i] for b in boxes) for i in range(3)]
    return lo, hi


def make_part(name, mass_kg, moment, box, index, on):
    """moment = mass * center of mass (kg*cm); box = (lo, hi) in cm."""
    lo, hi = box
    if mass_kg > 0:
        com = [m / mass_kg for m in moment]
    else:
        com = [(a + b) / 2.0 for a, b in zip(lo, hi)]
    return {
        "name": name,
        "mass": round(mass_kg * KG_TO_G, 4),
        "pos": [round(v * CM_TO_MM, 3) for v in com],
        "size": [round(max((b - a) * CM_TO_MM, 0.1), 3) for a, b in zip(lo, hi)],
        "rot": [0, 0, 0],
        "shape": "box",
        "color": PALETTE[index % len(PALETTE)],
        "on": bool(on),
        "thrust": bool(THRUST_NAME.search(name)),
    }


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox("Open a design (not a drawing) first.", "Export Drone COM")
            return
        root = design.rootComponent

        answer = ui.messageBox(
            "How should parts be grouped?\n\n"
            "Yes: one part per top-level component\n"
            "      (a motor sub-assembly becomes one part)\n"
            "No:  one part per component, at every level",
            "Export Drone COM",
            adsk.core.MessageBoxButtonTypes.YesNoCancelButtonType,
            adsk.core.MessageBoxIconTypes.QuestionIconType)
        if answer == adsk.core.DialogResults.DialogCancel:
            return
        top_only = answer == adsk.core.DialogResults.DialogYes

        parts, massless = [], []

        # Bodies that live directly in the root component.
        for body in root.bRepBodies:
            if not body.isSolid:
                continue
            pp = physical(body)
            c = pp.centerOfMass
            part = make_part(body.name, pp.mass,
                             [pp.mass * c.x, pp.mass * c.y, pp.mass * c.z],
                             box_of(body.boundingBox), len(parts),
                             body.isLightBulbOn)
            part.update(extras(pp, [body]))
            parts.append(part)

        occurrences = root.occurrences if top_only else root.allOccurrences
        for occ in occurrences:
            pp = physical(occ)
            mass = pp.mass
            c = pp.centerOfMass
            moment = [mass * c.x, mass * c.y, mass * c.z]
            box = box_of(occ.boundingBox)
            name = occ.name if top_only else occ.fullPathName.replace("+", " / ")
            subtracted = False

            if not top_only and occ.childOccurrences.count > 0:
                # Keep only this component's own bodies: subtract the children,
                # which are exported as parts of their own.
                for child in occ.childOccurrences:
                    cp = physical(child)
                    cc = cp.centerOfMass
                    mass -= cp.mass
                    moment = [moment[0] - cp.mass * cc.x,
                              moment[1] - cp.mass * cc.y,
                              moment[2] - cp.mass * cc.z]
                own = [b for b in occ.bRepBodies if b.isSolid]
                if not own:
                    continue
                box = union([box_of(b.boundingBox) for b in own]) or box
                if mass < 1e-9:
                    mass = 0.0
                subtracted = True

            if mass <= 0:
                massless.append(name)
            part = make_part(name, mass, moment, box, len(parts), occ.isVisible)
            if not subtracted:
                # inertia / area describe the whole occurrence, so they only
                # apply when no children were subtracted
                solids = [b for b in occ.bRepBodies if b.isSolid]
                if not solids:
                    # material of a sub-assembly: the first solid of a child
                    for child in occ.childOccurrences:
                        solids = [b for b in child.bRepBodies if b.isSolid]
                        if solids:
                            break
                part.update(extras(pp, solids))
            else:
                solids = [b for b in occ.bRepBodies if b.isSolid]
                material = extras(None, solids).get("material") if solids else None
                if material:
                    part["material"] = material
            parts.append(part)

        if not parts:
            ui.messageBox("No solid bodies found in this design.", "Export Drone COM")
            return

        doc_name = app.activeDocument.name if app.activeDocument else "drone"
        out = {
            "format": "drone-com",
            "version": 1,
            "name": doc_name,
            "source": "fusion360",
            "units": {"length": "mm", "mass": "g"},
            "target": {"mode": "thrust", "x": 0, "y": 0, "z": 0},
            "components": parts,
        }

        dlg = ui.createFileDialog()
        dlg.title = "Save parts for the Drone center of mass app"
        dlg.filter = "JSON files (*.json)"
        dlg.initialFilename = re.sub(r'[\\/:*?"<>|]+', "_", doc_name) + "-parts.json"
        if dlg.showSave() != adsk.core.DialogResults.DialogOK:
            return
        with open(dlg.filename, "w", encoding="utf-8") as fh:
            json.dump(out, fh, indent=2)

        total = sum(p["mass"] for p in parts)
        msg = "Exported {} parts, {:.1f} g in total, to\n{}".format(len(parts), total, dlg.filename)
        if massless:
            msg += "\n\nNo mass (assign a material or set the mass in the app):\n  " + \
                   "\n  ".join(massless[:15]) + ("\n  ..." if len(massless) > 15 else "")
        msg += "\n\nIf this design is Y-up, tick 'Source model is Y-up' when importing."
        ui.messageBox(msg, "Export Drone COM")
    except Exception:
        if ui:
            ui.messageBox("Export failed:\n{}".format(traceback.format_exc()), "Export Drone COM")
