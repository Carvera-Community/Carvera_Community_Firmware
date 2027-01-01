"""Build an offline C1 wire replay. Run from the firmware root with a host compiler."""
from pathlib import Path
import os
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[2]
tools = root / "src/modules/tools"
grid = (tools / "zprobe/CartGridStrategy.cpp").read_text(encoding="utf8")
probe = (tools / "zprobe/ZProbe.cpp").read_text(encoding="utf8")
atc = (tools / "atc/ATCHandler.cpp").read_text(encoding="utf8")
serial = (root / "src/modules/communication/SerialConsole2.cpp").read_text(encoding="utf8")
player = (root / "src/modules/utils/player/Player.cpp").read_text(encoding="utf8")


def section(source, start, end):
    i = source.index(start)
    return source[i:source.index(end, i)]


# Compile the actual methods with a fake board. Keep the LPC headers, ISR,
# file player and motion scheduler out of the host executable.
parts = {
    "probe": section(probe, "bool ZProbe::run_probe(", "bool ZProbe::doProbeAt"),
    "scan": section(grid, "bool CartGridStrategy::pcb_cancelled(", "bool CartGridStrategy::doProbe("),
    "cancel": section(grid, "void CartGridStrategy::cancel_pcb(", "bool CartGridStrategy::handleGcode"),
    "halt": section(probe, "void ZProbe::on_abort(", "void ZProbe::on_gcode_received"),
    "play": section(player, "if(THEKERNEL->pcb_review.job) THEKERNEL->pcb_review.start(0);", "char buf[130]"),
    "grid": section(grid, "void CartGridStrategy::print_bed_level(", "// Flex compensation methods"),
    "save": section(grid, "bool CartGridStrategy::can_save_grid(", "void CartGridStrategy::save_grid("),
    "clear": section(grid, "if(gcode->m == 370 ||", "} else if(gcode->m == 374)") + "}",
    "read": section(grid, "if(gcode->m == 375)", "} else if(gcode->m == 380)") + "}",
    "ramp": section(grid, "bool CartGridStrategy::add_x_ramp(", "void CartGridStrategy::setAdjustFunction("),
    "dispatch": section(grid, "if(gcode->m == 377)", "if(gcode->m == 495"),
    "g32": section(grid, "if(!doProbe(gcode))", "if(!THEKERNEL->pcb_review.held()"),
    "mode": section(atc, "if(pcb_job) {\n                int mode", "if (gcode->has_letter('Q')"),
    "change": section(atc, "if(gcode->m == 377 &&", "// gcode->stream->printf(\"Has m"),
    "lift": section(atc, "const auto phase = THEKERNEL->pcb_review.recovery;", 'THEKERNEL->streams->printf("Return to XY position:'),
    "docked": section(atc, 'THEKERNEL->streams->printf("Done ATC', "} else if (g28_triggered)"),
    "power": section(serial, "if(review.recovery == PcbReview::docked && review.charge_seconds", "\n                   }"),
}

exe = Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory() as tmp:
    for name, text in parts.items():
        (Path(tmp) / (name + ".inc")).write_text(text, encoding="utf8")
    source = str(root / "tests/pcb/replay.cpp")
    includes = ["-I" + str(root / "src"), "-I" + tmp]
    if os.name == "nt":
        cmd = ["cl", "/nologo", "/EHsc", "/std:c++17", *includes, source, "/Fe" + str(exe)]
    else:
        cmd = ["c++", "-std=c++17", *includes, source, "-o", str(exe)]
    subprocess.run(cmd, check=True, cwd=tmp)


def replay(case, *actions):
    result = subprocess.run([exe, case], input="\n".join(actions), text=True, capture_output=True, timeout=5)
    assert result.returncode == 0, (case, result.stdout, result.stderr)
    return result.stdout


retry = "M377.3 Q653951 I20 R1"
park = "M377.4 Q653951 I20 R1 D60"
pickup = "M377.5 Q653951 I20 R1"
approve = "M377.1 Q653951"
for case in ("partial", "pin", "xy", "z", "miss-z", "pretrigger", "ref"):
    output = replay(case)
    assert "Aborted by halt" in output and "PCB MISS" not in output and "PCB REVIEW" not in output, case
assert "PCB READY 653951 R2 W1" in replay("valid")
assert "PCB REVIEW" in replay("valid")
for case in ("drift", "lost-z", "lost-ref"):
    output = replay(case, retry)
    assert "Aborted by halt" in output and "PCB REVIEW" not in output
assert "PCB MISS 653951 20 2" in replay("repeat", retry)
assert "PCB REVIEW" not in replay("miss", "M377.3 Q653951 I20 R2", approve)
assert "PCB APPROVED" not in replay("miss", "abort", retry, approve)
for case, actions in [("lost-ref", [park]), ("rack-z", [park]), ("lost-docked-ref", [park, pickup]),
                      ("late-pin", [retry, approve])]:
    output = replay(case, *actions)
    assert "Aborted by halt" in output and "PCB APPROVED" not in output
    if case != "late-pin":
        assert "PCB verify" not in output
for actions in ([retry], [park, pickup]):
    output = replay("miss", *actions, approve)
    assert "0.1100 0.1100 nan median nan spread nan retry 0 missed trigger" in output
    assert output.index("PCB MISS") < output.index("PCB verify") < output.index("PCB end")
    assert output.count("PCB POINT") == 25 and output.index("PCB REVIEW") < output.index("PCB APPROVED")
first = "M377.6 Q653951 R1 L2 I1 V450"
second = "M377.6 Q653951 R2 L2 I15 V900"
edited = approve + " R2"
wire = replay("valid", first, second, edited)
assert wire.index("PCB EDITABLE") < wire.index("PCB REVIEW") < wire.index("PCB EDIT 653951 1 2 1 0.0450")
assert wire.index("PCB EDIT 653951 2 2 15 0.0900") < wire.index("PCB APPROVED")
assert "PCB APPROVED" not in replay("valid", first, second)
assert "PCB APPROVED" not in replay("valid", first, "abort", second, edited)
assert "PCB EDIT " not in replay("valid", first.replace("653951", "653952"))
assert "PCB EDIT " not in replay("late-pin", retry, first)
for bad in ([first, approve], [first, edited], [first, second, approve], [first, first],
            [second], [first, second.replace("I15", "I1")], [first, second.replace("L2", "L3")],
            [first.replace("I1", "I0")], [first.replace("I1", "I25")], [first.replace("V450", "V2000")],
            [first.replace("V450", "Vnan")], [first.replace("V450", "")]):
    result = replay("valid", *bad)
    assert "Aborted by halt" in result and "PCB APPROVED" not in result, bad
points = (6, 7, 11, 12, 13, 16, 17, 19)
cap = [f"M377.6 Q653951 R{seq} L8 I{i} V1000" for seq, i in enumerate(points, 1)]
wire = replay("pads", *cap, approve + " R8")
assert "PCB POINT 653951 12 0.1900" in wire
assert wire.count("PCB EDIT ") == 8 and wire.index("PCB EDIT 653951 8 8 19 0.1000") < wire.index("PCB APPROVED")


def readback(*actions):
    output = replay("valid", *actions, "M375.1").split("@command")[-1]
    rows = [line.split("|")[1].split() for line in output.splitlines() if "|" in line]
    assert len(rows) == 5 and all(len(row) == 5 for row in rows)
    return [z for row in reversed(rows) for z in row], "inspection only" in output


playing = [first, second, edited, "play"]
finished = [*playing, "finish"]
values, inactive = readback(*finished)
assert not inactive and "nan" not in values and values[1] == "0.0450" and values[15] == "0.0900"
assert readback(*finished, "halt") == (values, True)
assert readback(*finished, "halt", "M375.1", "halt", "M375") == (values, True)
assert readback(*finished, "halt", "M375.3 I0 J0 Z1", "M375.4") == (values, True)
short = replay("valid", *finished, "halt", "M375.1 S").split("@command")[-1]
assert "inspection only" in short and "Cartesian grid: inactive" in short and "|" not in short
for replacement in (["M376 X0 I0.001"], ["M375.2 X0 Y0 A5 B5 I2 J2",
                    "M375.3 I0 J0 Z0", "M375.3 I0 J1 Z0", "M375.3 I1 J0 Z0", "M375.3 I1 J1 Z0", "M375.4"]):
    output = replay("valid", *finished, "halt", *replacement, "M375.1").split("@command")[-1]
    assert "Cartesian grid: active" in output and "inspection only" not in output and output.count("|") == 2
for actions in (["halt"], [first, "halt"], [approve, "halt"], [*playing, "abort"], [*playing, "halt"],
                [*finished, "sleep"], [*finished, "fault"], [*finished, "halt", "M370"],
                [*finished, "halt", "M561"], [*finished, "halt", "abort"]):
    assert readback(*actions) == (["nan"] * 25, False), actions
print("C1 wire replay passed")
