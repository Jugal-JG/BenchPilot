"""Runs ONE OT-2 protocol through Opentrons' own simulator and prints the result as JSON.

Run as a separate process by SimOT2 (ot2_sim.py), never imported:

    python ot2_sim_worker.py path/to/protocol.py

A separate process is used so that abort() can kill the simulation, and so
that Opentrons (slow to import, chatty on stderr) stays out of the orchestrator.

Output: the last stdout line starts with "BENCHPILOT_RESULT " followed by JSON:
    {"ok": true, "liquid_moves": [...], "labware": {...}, "log": [...], ...}
or  {"ok": false, "error_type": "...", "error": "..."}
"""

import json
import re
import sys
import time
import traceback

MARKER = "BENCHPILOT_RESULT "


def short_error(exc):
    """Opentrons wraps protocol errors in several layers of ErrorOccurrence(...).
    Dig out the readable root cause and the protocol line number."""
    text = str(exc).strip()
    details = re.findall(r"detail='(.*?)', errorInfo", text) or re.findall(r'detail="(.*?)", errorInfo', text)
    if not details:
        return text[:400]
    line = re.search(r"\[line (\d+)\]", details[0])
    root = next((d for d in details if re.match(r"\w+(Error|Exception): ", d) and "[line" not in d), details[0])
    return (f"line {line.group(1)}: " if line else "") + root


def labware_info(lw):
    a1 = lw.wells()[0]
    return {
        "slot": str(lw.parent),
        "load_name": lw.load_name,
        "display_name": lw.name,
        "is_tiprack": bool(lw.is_tiprack),
        "n_wells": len(lw.wells()),
        "well_shape": "circular" if a1.diameter else "rectangular",
        "well_diameter_mm": a1.diameter,
        "well_x_mm": a1.length,
        "well_y_mm": a1.width,
        "well_depth_mm": a1.depth,
        "well_max_ul": a1.max_volume,
    }


def main(protocol_path):
    t0 = time.time()
    try:
        import opentrons
        from opentrons import simulate

        with open(protocol_path, encoding="utf-8") as f:
            runlog, _bundle = simulate.simulate(f, file_name=protocol_path.replace("\\", "/").split("/")[-1])
    except Exception as exc:  # e.g. misspelled labware name, bad API level, syntax error
        return {"ok": False, "error_type": type(exc).__name__, "error": short_error(exc),
                "trace_tail": traceback.format_exc().strip().splitlines()[-3:]}

    moves, labware, log_lines, tips = [], {}, [], 0
    for entry in runlog:
        payload = entry["payload"]
        text = str(payload.get("text", ""))
        log_lines.append("  " * (entry.get("level", 1) - 1) + text)
        if text.startswith("Picking up tip"):
            tips += 1
        kind = "aspirate" if text.startswith("Aspirating") else "dispense" if text.startswith("Dispensing") else None
        if kind is None:
            continue
        loc = payload.get("location")
        well = loc.labware.as_well() if hasattr(loc, "labware") else loc  # a Location or a Well
        lw = well.parent
        labware.setdefault(str(lw.parent), labware_info(lw))
        moves.append({"kind": kind, "volume_ul": float(payload["volume"]),
                      "slot": str(lw.parent), "well": well.well_name})

    return {
        "ok": True,
        "opentrons_version": opentrons.__version__,
        "sim_seconds": round(time.time() - t0, 2),
        "tips_used": tips,
        "liquid_moves": moves,
        "labware": labware,
        "log": log_lines,
    }


if __name__ == "__main__":
    result = main(sys.argv[1])
    print(MARKER + json.dumps(result))
