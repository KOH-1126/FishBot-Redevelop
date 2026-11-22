"""micro_ros_platformio joins flags as strings; Espressif32 8 nests flag lists."""
Import("env")
from SCons.Util import flatten
from pathlib import Path

prepare_framework = env.ProcessProgramDeps

def prepare_flags(build_env):
    prepare_framework()
    # Framework flags exist only after ProcessProgramDeps, before lib discovery.
    for name in ("CFLAGS", "CCFLAGS", "CXXFLAGS"):
        build_env.Replace(**{name: flatten(build_env.get(name, []))})
    # GCC 14's newlib headers need the selected board's sdkconfig.h in CMake too.
    for path in build_env.get("CPPPATH", []):
        include = build_env.subst(str(path))
        if (Path(include) / "sdkconfig.h").is_file():
            build_env.Append(CCFLAGS=["-I" + include])

env.AddMethod(prepare_flags, "ProcessProgramDeps")
