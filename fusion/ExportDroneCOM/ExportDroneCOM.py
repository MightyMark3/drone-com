"""
Export Drone COM - Autodesk Fusion (Fusion 360) script.

Writes the components of the open design (mass, center of mass and
bounding box) to a JSON file that the "Drone center of mass" app imports.

Install: Utilities > Add-Ins > Scripts and Add-Ins, create a Python script
named ExportDroneCOM and replace its code with this file. Then Run it.

Output units are millimetres and grams in the design's root coordinates.
Masses come from the physical materials assigned in Fusion, so assign real
materials (or override the masses in the app) before exporting.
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
            parts.append(make_part(body.name, pp.mass,
                                   [pp.mass * c.x, pp.mass * c.y, pp.mass * c.z],
                                   box_of(body.boundingBox), len(parts),
                                   body.isLightBulbOn))

        occurrences = root.occurrences if top_only else root.allOccurrences
        for occ in occurrences:
            pp = physical(occ)
            mass = pp.mass
            c = pp.centerOfMass
            moment = [mass * c.x, mass * c.y, mass * c.z]
            box = box_of(occ.boundingBox)
            name = occ.name if top_only else occ.fullPathName.replace("+", " / ")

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

            if mass <= 0:
                massless.append(name)
            parts.append(make_part(name, mass, moment, box, len(parts), occ.isVisible))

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
