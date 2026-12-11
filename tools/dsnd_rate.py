"""This core's discrete sound engine rate for the master assembler (RodimusCoresMaster_MiSTer/tools/dsnd.py).
Every board module imports this before `from dsnd import ...`: the master copy comes first on sys.path and gets
FS = 44 MHz / TICK 917 (rtl/rodimus/dsnd_engine/dsnd_engine.sv), 47982.6 Hz."""
import sys
sys.path.insert(0, "/Work/Projects/RodimusCoresMaster_MiSTer/tools")
import dsnd                                             # noqa: E402

dsnd.set_fs(44000000.0 / 917)
