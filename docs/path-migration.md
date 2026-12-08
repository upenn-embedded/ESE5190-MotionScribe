# Engineering path migration

This map covers the move from portfolio release `1a25359`. Published course reports and recorded results retain their historical meaning.

| Prior path | Current path and scope |
| --- | --- |
| `interface/raspberry-pi/` (formerly Haoyu's MVP UI) | [software/user-interface](../software/user-interface/) contains the original UI, I²C client, boot installer and launcher. The original Pi captures and print evidence remain in [coursework](../coursework/). |
| `Ray/Adaptive_Resampling/` | [software/path-processing](../software/path-processing/) retains the complete independent capture project, shared Core, HAL and vendor licenses. CubeMX-generated `Core/Inc`, `Core/Src`, `Drivers` and the project identity keep their original names because the independent build uses them. |
| `FangDong/STM32F411RE_BareMetal/` | [software/motion-control](../software/motion-control/) retains the production CMake targets, APIs and separate Host and bench tests. |
| `FangDong/.vscode/` | Open [software/motion-control](../software/motion-control/) as the VS Code folder to use its relative launch configuration. |
| `FangDong/STM32F411RE_BareMetal/ARM_MODEL.md` and `docs/arm-geometry.svg` within that module | [hardware/arm-model.md](../hardware/arm-model.md) and [hardware/arm-geometry.svg](../hardware/arm-geometry.svg). |
| `FangDong/STM32F411RE_BareMetal/Note.md` | [software/motion-control/developer-notes.zh.md](../software/motion-control/developer-notes.zh.md). |
| `docs/` and `coursework/` | Existing Pages deployment root and historical archive remain in place. |

The production Ray source matched the previously extracted revision `d9d30e6` before the move. CMake now uses the checked-in sibling Core for ARM and Host. No second source library or separate Git ref is required. Original implementation files removed in earlier consolidation remain available in the Git history, including the pre-MVP Pi prototypes. Current Pi code, the Ray fixture, and its vendor licenses are tracked in the modules above.

For an existing CubeIDE workspace, import or link the new motion-control directory and rebuild. Select the new ELF in both **Main** and **Startup**, refresh source lookup if it still points to the former checkout, and retain SWD download verification. Existing per-user workspaces keep their old local settings until reconfigured. [Detailed instructions](engineering.md#stm32-build-and-verification)
