# Re-configure the ESP-IDF build dir with Ninja generator.
# Fixes build/CMakeCache.txt being switched to "Visual Studio 17 2022" by the
# VSCode CMake Tools extension (breaks "Re-running CMake" in ninja builds).
#
# Why a Python wrapper: IDF's cmake scripts refuse to run when the MSYSTEM env
# var is present ("MSys/Mingw is no longer supported"), and Git Bash re-injects
# it even with `env -u MSYSTEM`. Popping it inside this process before spawning
# cmake works.
#
# Usage (Git Bash):
#   rm -rf build/CMakeCache.txt build/CMakeFiles
#   /e/ESP32.espressif/python_env/idf5.3_py3.11_env/Scripts/python.exe tools/reconfigure.py
import os
import subprocess
import sys

IDF_PATH = r"C:\Users\21826\esp\v5.3.4\esp-idf"
IDF_TOOLS_PATH = r"E:\ESP32.espressif"
BUILD_DIR = r"E:\ESP32\esp32-project\20251128\build"
CMAKE = os.path.join(IDF_TOOLS_PATH, "tools", "cmake", "3.30.2", "bin", "cmake.exe")
NINJA = os.path.join(IDF_TOOLS_PATH, "tools", "ninja", "1.12.1", "ninja.exe")
TOOLCHAIN = os.path.join(
    IDF_TOOLS_PATH, "tools", "xtensa-esp-elf", "esp-13.2.0_20240530",
    "xtensa-esp-elf", "bin")
PYVENV = os.path.join(IDF_TOOLS_PATH, "python_env", "idf5.3_py3.11_env", "Scripts")

env = os.environ.copy()
env.pop("MSYSTEM", None)
env.pop("TERM", None)
env["IDF_PATH"] = IDF_PATH
env["IDF_TOOLS_PATH"] = IDF_TOOLS_PATH
# Python venv must be first in PATH: IDF derives the python env dir name from the
# python it finds; system Python 3.14 would make it look for idf5.3_py3.14_env
# (does not exist). Toolchain dir is needed by cmake tool checks.
env["PATH"] = PYVENV + os.pathsep + TOOLCHAIN + os.pathsep + env.get("PATH", "")

cmd = [
    CMAKE,
    "-B", BUILD_DIR,
    "-G", "Ninja",
    "-DCMAKE_MAKE_PROGRAM=" + NINJA,
]
print("Running:", " ".join(cmd))
sys.exit(subprocess.run(cmd, env=env).returncode)
