#!/usr/bin/env python3
"""Inspect real firmware builds without opening a probe."""
import json
from pathlib import Path
import shlex

BUILD = Path(__file__).resolve().parents[1] / "build"


def check(directory, seven):
    root = BUILD / directory
    flags = {
        Path(row["file"]).name: shlex.split(row["command"])
        for row in json.loads((root / "compile_commands.json").read_text())
    }
    for source in ("main.c", "freertos.c", "motor_bridge.c", "motor_control_v2.c",
                   "microros_usb_transport.c"):
        args = flags[source]
        assert [v for v in args if v.startswith("-O")] == ["-O2"], source
        assert "-fno-fast-math" in args and "-ffast-math" not in args
        assert "-DNDEBUG" not in args
    assert "-DSTM32_ICACHE=1" in flags["main.c"]
    for source in ("motor_bridge.c", "motor_control_v2.c"):
        args = flags[source]
        assert ("-DMOTOR_POSVEL_URDF_PROFILE=1" in args) == seven
        for opt in ("BENCH_JOINT7_POSVEL", "TRACK_SMOOTHING", "COMPACT_FEEDBACK", "TIMING_TRACE"):
            assert f"-DMOTOR_{opt}=1" not in args
    image = (root / "rebotarm_executor.bin").read_bytes()
    assert b"/stm32/joint_states\0" in image and b"/stm32/joint_states_compact" not in image
    return image


if __name__ == "__main__":
    assert check("Performance", False) != check("PosVelSevenPerformance", True)
    print("Performance build flags, separate capability profiles and standard feedback verified")
