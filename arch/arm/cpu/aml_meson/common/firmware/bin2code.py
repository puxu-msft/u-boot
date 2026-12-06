#!/usr/bin/env python3
"""将二进制固件转换为 C const unsigned 数组（替代原仓库 32 位 i386 预编译 bin2code）。"""
import struct
import sys


def main() -> int:
    if len(sys.argv) != 4:
        print("usage: bin2code.py <name> <in.bin> <out.dat>")
        return 0
    name, src, dst = sys.argv[1], sys.argv[2], sys.argv[3]
    with open(src, "rb") as f:
        data = f.read()
    pad = (-len(data)) % 4
    if pad:
        data += b"\x00" * pad
    words = struct.unpack("<%dI" % (len(data) // 4), data)
    with open(dst, "w", encoding="ascii") as f:
        f.write("const unsigned %s[]={\n" % name)
        for i in range(0, len(words), 4):
            grp = words[i:i + 4]
            line = "\t" + " , ".join("0x%08x" % w for w in grp)
            f.write(line + (",\n" if i + 4 < len(words) else "\n"))
        f.write("};\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
