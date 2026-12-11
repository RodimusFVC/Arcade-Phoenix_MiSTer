#!/usr/bin/env python3
"""Generate MRAs for the Phoenix core straight from MAME source. Engine: RodimusCoresMaster_MiSTer/tools/mra_lib.py
(its docstring has the release layout, the ioctl index map and the game-ID block).

Index 1 byte 2 = board options (OPT_*), index 5 = the discrete sound engine program (tools/dsnd_phoenix.py,
tools/dsnd_pleiads.py; machines without one get no index 5 and a silent engine).

Usage:
    gen_mra.py <releases_dir> [set ...]      (no sets: every supported set)
    gen_mra.py --check                       every GAME() in DRIVERS accounted for, every ROM_START parsed
"""
import sys
from pathlib import Path
sys.path.insert(0, "/Work/Projects/RodimusCoresMaster_MiSTer/tools")
sys.path.insert(0, str(Path(__file__).resolve().parent))
import mra_lib
import dsnd_phoenix                                     # noqa: E402  discrete sound engine programs (MRA index 5)
import dsnd_pleiads                                     # noqa: E402

OPT_ONEPROM, OPT_COINDSW, OPT_Z80, OPT_PLEIADS_PROT = 0x01, 0x02, 0x04, 0x08
SOUND_PROGRAMS = {"phoenix": dsnd_phoenix.phoenix, "condor": dsnd_phoenix.phoenix, "pleiads": dsnd_pleiads.pleiads}


class Core(mra_lib.Core):
    RBF = "Phoenix"
    MRA_TIMESTAMP = "20261023000000"
    DRIVERS = ["src/mame/phoenix/phoenix.cpp"]
    ARTWORK = False
    CLK_HZ, FRAME_HZ = 44_000_000, 5_500_000 / (352 * 256)
    HISCORE_INIT_FRAME = {}         # none measured yet: hiscores are added in one final pass
    INDEX0_COMMENT = "Index 0: MAME regions, layout in rtl/phoenix_dispatcher.sv"

    # region -> (base in ioctl index 0, size taken)
    REGIONS = {
        "maincpu": (0x0000, 0x4000),
        "bgtiles": (0x4000, 0x1000),
        "fgtiles": (0x5000, 0x1000),
        "proms":   (0x6000, 0x0200),
    }
    # melody: Epson 7910 (NO_DUMP); soundproms: griffono, "not used by the emulation"; plds: unused by MAME
    IGNORED_REGIONS = {"melody", "soundproms", "plds"}

    # (machine config, init) -> board variant byte (rtl/boards/phoenix/phx_board.sv)
    SUPPORTED = {
        ("phoenix", "empty_init"): 0,
        ("condor", "empty_init"): 0, ("condor", "init_oneprom"): 0, ("condor", "init_coindsw"): 0,
        ("condor", "init_oneprom_coindsw"): 0,
        ("pleiads", "empty_init"): 1,
        ("survival", "empty_init"): 2,
    }

    # board ports: index 1 idle bytes 4-9, DIP selects 10-15, input map 16-63 (first name present wins)
    PORTS = [("IN0",), ("CTRL", "IN1"), ("DSW0",), ("DSW1",), ("CAB",), ("FAKE",)]

    SERIES_BY_PARENT = {"phoenix": ("Phoenix", "Shooter"), "pleiads": ("Pleiads", "Shooter"),
                        "germwars": ("Survival", "Shooter")}

    def __init__(self):
        super().__init__()
        self._sound = {}

    def dsnd_program(self, g):
        f = SOUND_PROGRAMS.get(g["machine"])
        if f is None:
            return None
        if f not in self._sound:
            self._sound[f] = f().binary()
        return self._sound[f]

    def setup(self, g):
        s = super().setup(g)
        o = (OPT_ONEPROM if "oneprom" in g["init"] else 0) | (OPT_COINDSW if "coindsw" in g["init"] else 0)
        o |= OPT_Z80 if g["machine"] == "condor" else 0
        o |= OPT_PLEIADS_PROT if any(f.get("custom") == "pleiads_protection_r" for f in s["ports"].get("IN0", [])) else 0
        s["cfg"][2] = o
        return s


if __name__ == "__main__":
    Core().main(sys.argv)
