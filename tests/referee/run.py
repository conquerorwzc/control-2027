"""用本机 GCC 运行裁判链路回放，所有编译产物都放在临时目录。"""

import os
from pathlib import Path
import subprocess
import tempfile


root = Path(__file__).resolve().parents[2]
rtos = Path("Hardware/stm32-f4/Middlewares/Third_Party/FreeRTOS/Source")
crc = Path("Modules/algorithm/crc_navigator")
sources = [
    "tests/referee/replay.c",
    "Bsp/usart/bsp_usart.c",
    "Modules/daemon/daemon.c",
    "Modules/referee/referee.c",
    "Modules/referee/referee_UI.c",
    str(crc / "crc_func.c"),
    str(rtos / "stream_buffer.c"),
]

with tempfile.TemporaryDirectory(prefix="referee-") as build:
    out = Path(build) / "replay.exe"
    # 保留真实的 BSP 和消息缓冲区，只替换板级依赖及单线程测试用不到的调度器。
    for name in ("main", "usart", "bsp_log", "bsp_dwt", "buzzer", "FreeRTOSConfig", "portmacro", "task"):
        (out.parent / f"{name}.h").write_text('#include "host.h"\n', encoding="utf-8")

    includes = [build, "tests/referee", "Bsp/usart", "Modules/daemon", "Modules/referee", crc, rtos / "include"]
    flags = ["-std=c11", "-Wall", "-O2"]
    if os.name == "nt":
        flags.append("-mno-ms-bitfields")  # 和 ARM GCC 一样按紧凑位域布局
    subprocess.run(
        [os.environ.get("CC", "gcc"), *flags, *(f"-I{d}" for d in includes), *sources, "-o", str(out)],
        cwd=root, check=True,
    )
    subprocess.run([str(out)], check=True, timeout=10)
