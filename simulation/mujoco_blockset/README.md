# MuJoCo block, compiled for Windows

The C++ code that connects Simulink to MuJoCo, with the compiled files, so the simulation runs without a compiler.

`src/` is the source of the [MuJoCo Simulink Blockset](https://github.com/mathworks-robotics/mujoco-simulink-blockset) by MathWorks, unchanged. `blocks/` holds the block library and the files built from that source with MinGW for 64-bit Windows.

| File | Origin | Licence |
|---|---|---|
| `mj_*.mexw64`, `*.m`, `mjLib.slx`, `src/` | MathWorks | `license.txt` (for use with MathWorks products) |
| `mujoco.dll` 3.3.6 | [Google DeepMind](https://github.com/google-deepmind/mujoco) | Apache 2.0, `LICENSE-mujoco.txt` |
| `glfw3.dll` 3.3.7 | [GLFW](https://github.com/glfw/glfw) | zlib, `LICENSE-glfw.txt` |
| `libstdc++-6.dll`, `libgcc_s_seh-1.dll` | [GCC](https://gcc.gnu.org/) runtime | [GPL 3 with the Runtime Library Exception](https://gcc.gnu.org/onlinedocs/libstdc++/manual/license.html) |
| `libwinpthread-1.dll` | [mingw-w64](https://www.mingw-w64.org/) | MIT and BSD |

For Linux or another compiler, build from the original repository.
