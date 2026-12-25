# /// script
# requires-python = ">=3.9"
# dependencies = ["pyelftools==0.32", "unicorn==2.1.4"]
# ///
"""Count executed Thumb instructions in the linked FDCAN event handler.

Needs pyelftools and unicorn. No device I/O. Untraced, standard firmware only.
The two scheduler calls are stubbed and excluded from the instruction count.
Pass one or more unstripped Debug or Performance ELFs from matching profiles.
The comparison normalizes the older bool array to a mask and then checks
the complete motor state. The counts exclude hardware timing.
"""

import argparse
import binascii
import csv
import struct
import sys
from pathlib import Path

from elftools.elf.elffile import ELFFile
from unicorn import UC_ARCH_ARM, UC_HOOK_CODE, UC_MODE_MCLASS, UC_MODE_THUMB, Uc
from unicorn.arm_const import (
    UC_ARM_REG_C1_C0_2,
    UC_ARM_REG_FPEXC,
    UC_ARM_REG_LR,
    UC_ARM_REG_PC,
    UC_ARM_REG_R0,
    UC_ARM_REG_SP,
    UC_CPU_ARM_CORTEX_M7,
)

END = 0x080FF000


class Arm:
    def __init__(self, path):
        self.cpu = u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M7)
        for base, n in (
            (0x08000000, 0x100000),
            (0x20000000, 0x20000),
            (0x24000000, 0x50000),
            (0x30000000, 0x8000),
        ):
            u.mem_map(base, n)
        with path.open("rb") as f:
            elf = ELFFile(f)
            if not elf.has_dwarf_info(strict=True) or not elf.get_section_by_name(".symtab"):
                raise ValueError(f"{path} needs debug info and symbols")
            for p in elf.iter_segments():
                if p["p_type"] == "PT_LOAD" and p["p_filesz"]:
                    u.mem_write(p["p_vaddr"], p.data())
            syms = {
                s.name: (s.entry.st_value, s.entry.st_size)
                for s in elf.get_section_by_name(".symtab").iter_symbols()
            }
            self.state, self.size = syms["state"]
            self.rx, n = syms["fdcan1_rx_queue"]
            if n != 268 or "timing" in syms:
                raise ValueError(
                    "Expected 16 x 16-byte RX frames and 12 bytes of metadata with DWT off"
                )
            self.fn = syms["motor_bridge_service_events"][0]
            self.skip = {syms[name][0] & ~1 for name in ("vTaskSuspendAll", "xTaskResumeAll")}
            dwarf = elf.get_dwarf_info()
            offsets = {}
            for cu in dwarf.iter_CUs():
                name = cu.get_top_DIE().attributes["DW_AT_name"].value
                if not name.endswith(b"motor_bridge.c"):
                    continue
                for d in cu.iter_DIEs():
                    if d.tag != "DW_TAG_typedef" or "DW_AT_name" not in d.attributes:
                        continue
                    t = d.attributes["DW_AT_name"].value
                    if t not in (b"MotorBridgeState", b"MotorBridgeSnapshot"):
                        continue
                    typ = d.get_DIE_from_attribute("DW_AT_type")
                    for field in typ.iter_children():
                        if field.tag == "DW_TAG_member":
                            offsets[t, field.attributes["DW_AT_name"].value] = field.attributes[
                                "DW_AT_data_member_location"
                            ].value
                break
            if (
                (b"MotorBridgeState", b"observed_feedback_mask") in offsets
                or (b"MotorBridgeState", b"track") in offsets
                or "motor_bench_diagnostics" in syms
            ):
                raise ValueError("Use standard feedback with smoothing and bench mode disabled")
            self.mode = (
                offsets[b"MotorBridgeState", b"snapshot"] + offsets[b"MotorBridgeSnapshot", b"mode"]
            )
            self.valid = offsets[b"MotorBridgeState", b"feedback_valid_mask"]
            self.time = offsets[b"MotorBridgeState", b"received_feedback_ms"]
            self.have = offsets[b"MotorBridgeState", b"have_command"]
            self.selection = offsets[b"MotorBridgeState", b"mit_joint_mask"]
            self.legacy = (b"MotorBridgeState", b"motor_enabled") in offsets
            if self.legacy:
                assert offsets[b"MotorBridgeState", b"motor_enabled"] == self.have + 1
            else:
                assert offsets[b"MotorBridgeState", b"enabled_joint_mask"] == self.have + 4
            assert offsets[b"MotorBridgeState", b"enable_pending"] == self.have + 8
        u.reg_write(UC_ARM_REG_C1_C0_2, 0x00F00000)
        u.reg_write(UC_ARM_REG_FPEXC, 1 << 30)

        def count(uc, addr, n, ctx):
            if addr in self.skip:
                uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))
            else:
                self.instructions += 1

        u.hook_add(UC_HOOK_CODE, count)

    def run(self, frames, tail, active):
        u = self.cpu
        assert len(frames) <= 15
        # BspFdcanFrame is 16 bytes on this ABI. Check head/tail after the run.
        raw = bytearray(268)
        expected = {}
        for i, (can_id, data) in enumerate(frames):
            at = 900 + i
            struct.pack_into("<IHB8sx", raw, 16 * ((i + tail) % 16), at, can_id, len(data), data)
            if (
                len(data) == 8
                and 0x11 <= can_id <= 0x17
                and not (data[1] <= 15 and data[2] in (0x33, 0x55))
            ):
                expected[can_id - 0x11] = at
        raw[256] = (tail + len(frames)) % 16
        raw[257] = tail
        u.mem_write(self.rx, bytes(raw))
        st = bytearray(self.size)
        st[self.mode] = 1 if active else 3
        if active:
            st[self.have] = 1
            struct.pack_into("<I", st, self.selection, 0x7F)
        u.mem_write(self.state, bytes(st))
        self.instructions = 0
        u.reg_write(UC_ARM_REG_SP, 0x2404FFF0)
        u.reg_write(UC_ARM_REG_LR, END | 1)
        u.reg_write(UC_ARM_REG_R0, 920)
        u.emu_start(self.fn | 1, END, timeout=1000000, count=50000)
        assert u.reg_read(UC_ARM_REG_PC) == END
        assert u.mem_read(self.rx + 257, 1)[0] == raw[256]
        out = u.mem_read(self.state, self.size)
        assert struct.unpack_from("<I", out, self.valid)[0] == sum(1 << i for i in expected)
        assert struct.unpack_from("<7I", out, self.time) == tuple(
            expected.get(i, 0) for i in range(7)
        )
        # Compare the same feedback semantics across the two private layouts.
        if self.legacy:
            mask = sum(out[self.have + 1 + i] << i for i in range(7))
            out[self.have + 1 : self.have + 8] = struct.pack("<3xI", mask)
        return self.instructions, bytes(out)


def normal(i):
    return (0x11 + i, bytes([i + 1, 128, 1 + i, 128, i, 127, 40, 41]))


def cases():
    burst = [normal(i) for i in range(7)]
    yield "empty", [], 0, None
    for i in range(7):
        yield f"axis{i + 1}", [normal(i)], 0, None
    yield "all7", burst, 0, None
    yield "wrap15", burst * 2 + [normal(2)], 14, None
    yield "unrelated15", [(0x20 + i, normal(0)[1]) for i in range(15)], 7, None
    yield (
        "mixed",
        [
            (16, normal(1)[1]),
            (18, b"xyz"),
            (17, b"\x01\0\x33\x0a\1\0\0\0"),
            (18, b"\x02\0\x55\x0a\1\0\0\0"),
            (24, normal(0)[1]),
        ]
        + burst,
        13,
        None,
    )

    for mask in range(128):
        frames = []
        for i, (can_id, data) in enumerate(burst):
            status = 0x10 if mask & (1 << i) else 0
            frames.append((can_id, bytes([data[0] | status]) + data[1:]))
        yield f"track_mask_{mask:02x}", frames, mask % 16, mask


def main():
    if not __debug__:
        raise SystemExit("Turn off Python optimization to enable the assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "elf", type=Path, nargs="+", help="ELF with DWARF, standard feedback and DWT disabled"
    )
    args = parser.parse_args()
    arms = [Arm(p) for p in args.elf]
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(["case", *(str(p) for p in args.elf), "state_crc32"])
    for name, frames, tail, mask in cases():
        counts = []
        baseline = None
        for arm in arms:
            count, state = arm.run(frames, tail, mask is not None)
            counts.append(count)
            assert struct.unpack_from("<I", state, arm.have + 4)[0] == (mask or 0), name
            assert state[arm.mode] == (3 if mask is None else 1), name
            if baseline is None:
                baseline = state
            else:
                assert state == baseline, f"{name} changed motor state"
        writer.writerow([name, *counts, f"{binascii.crc32(baseline):08x}"])


if __name__ == "__main__":
    main()
