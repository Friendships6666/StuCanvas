import pathlib
import struct
import sys

spv_path = pathlib.Path(sys.argv[1])
hdr_path = pathlib.Path(sys.argv[2])
var_name = sys.argv[3]

data = spv_path.read_bytes()
words = struct.unpack(f"<{len(data) // 4}I", data)

hdr_path.parent.mkdir(parents=True, exist_ok=True)
lines = [
    "#pragma once",
    "#include <cstdint>",
    f"alignas(16) inline constexpr std::uint32_t {var_name}[] = {{",
]
for i in range(0, len(words), 8):
    chunk = ", ".join(f"0x{w:08x}u" for w in words[i : i + 8])
    lines.append(f"    {chunk},")
lines.append("};")
hdr_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
