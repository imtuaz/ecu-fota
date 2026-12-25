"""
build_all.py - Build toan bo phan Blue Pill va chuan bi cho ESP32.

Chay:  python tools/build_all.py

Lam 4 viec:
 1. Build bootloader, app v1 (co ban), v2 (an toan), v3 (tro lai), v4-treo (ban loi co tinh) -> thu muc build/
 2. Tao build/full_v1.hex = bootloader + app v1 + metadata (nap 1 lan bang ST-Link)
 3. Sinh esp32_gateway/fw_images.h tu cac file .bin (bin2h)
 4. Chep common/ sang esp32_gateway/src/common/ (Arduino chi build file trong thu muc sketch)

Tim trinh bien dich theo thu tu: bien moi truong ARM_GCC_DIR, PATH,
Simplicity Studio, STM32CubeIDE.
"""
import glob
import os
import shutil
import struct
import subprocess
import sys
import zlib

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(ROOT, "build")
COMMON = os.path.join(ROOT, "common")
STM_COMMON = os.path.join(ROOT, "stm32", "common")
ESP_DIR = os.path.join(ROOT, "esp32_gateway")

BL_ADDR = 0x08000000
APP_ADDR = 0x08004000
META_ADDR = 0x0800FC00
APP_MAX = 23 * 1024          # vung A; vung B (ban du phong) cung 23KB, xem flash_layout.h
BL_MAX = 16 * 1024
META_MAGIC = 0x31554345


def find_gcc_dir():
    cands = []
    if os.environ.get("ARM_GCC_DIR"):
        cands.append(os.environ["ARM_GCC_DIR"])
    on_path = shutil.which("arm-none-eabi-gcc")
    if on_path:
        cands.append(os.path.dirname(on_path))
    cands += sorted(glob.glob(r"C:\SiliconLabs\SimplicityStudio\*\developer\toolchains\gnu_arm\*\bin"), reverse=True)
    cands += sorted(glob.glob(r"C:\ST\STM32CubeIDE*\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*\tools\bin"), reverse=True)
    cands += sorted(glob.glob(r"C:\Program Files*\Arm GNU Toolchain*\*\bin"), reverse=True)
    for d in cands:
        exe = os.path.join(d, "arm-none-eabi-gcc" + (".exe" if os.name == "nt" else ""))
        if os.path.isfile(exe):
            return d
    sys.exit("Khong tim thay arm-none-eabi-gcc. Cai STM32CubeIDE hoac dat ARM_GCC_DIR=<thu muc bin>.")


def run(cmd):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        print(" ".join(cmd))
        print(r.stdout, r.stderr)
        sys.exit("LOI BUILD")
    if r.stderr.strip():
        print(r.stderr.strip())


def build_target(gcc_dir, name, sources, origin, length, defines=()):
    gcc = os.path.join(gcc_dir, "arm-none-eabi-gcc")
    objcopy = os.path.join(gcc_dir, "arm-none-eabi-objcopy")
    size = os.path.join(gcc_dir, "arm-none-eabi-size")

    with open(os.path.join(STM_COMMON, "stm32f103.ld.in"), encoding="utf-8") as f:
        ld = f.read().replace("@FLASH_ORIGIN@", hex(origin)).replace("@FLASH_LENGTH@", f"{length // 1024}K")
    ld_path = os.path.join(BUILD, name + ".ld")
    with open(ld_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(ld)

    elf = os.path.join(BUILD, name + ".elf")
    binf = os.path.join(BUILD, name + ".bin")
    cmd = [gcc, "-mcpu=cortex-m3", "-mthumb", "-Os", "-g", "-std=c11",
           "-Wall", "-Wextra", "-ffunction-sections", "-fdata-sections", "-ffreestanding",
           "-I", COMMON, "-I", STM_COMMON]
    cmd += [f"-D{d}" for d in defines]
    cmd += sources
    cmd += ["-nostartfiles", "--specs=nano.specs", "--specs=nosys.specs",
            "-Wl,--gc-sections", f"-Wl,-Map={os.path.join(BUILD, name + '.map')}",
            "-T", ld_path, "-o", elf]
    run(cmd)
    run([objcopy, "-O", "binary", elf, binf])
    run([objcopy, "-O", "ihex", elf, os.path.join(BUILD, name + ".hex")])
    r = subprocess.run([size, elf], capture_output=True, text=True)
    print(r.stdout.strip().splitlines()[-1])
    with open(binf, "rb") as f:
        data = f.read()
    if len(data) > length:
        sys.exit(f"{name}: {len(data)} byte, vuot {length} byte")
    print(f"  -> {name}.bin {len(data)} byte, CRC32 0x{zlib.crc32(data) & 0xFFFFFFFF:08X}")
    return data


def meta_bytes(app, version):
    crc = zlib.crc32(app) & 0xFFFFFFFF
    return struct.pack("<IIIHHI", META_MAGIC, len(app), crc, version, 0xFFFF, (~META_MAGIC) & 0xFFFFFFFF)


def ihex(chunks):
    """chunks: list (dia_chi, bytes) -> chuoi Intel HEX"""
    lines = []

    def rec(addr16, rtype, data):
        b = bytes([len(data), (addr16 >> 8) & 0xFF, addr16 & 0xFF, rtype]) + data
        return ":" + (b + bytes([(-sum(b)) & 0xFF])).hex().upper()

    for base, data in chunks:
        upper = None
        for off in range(0, len(data), 16):
            addr = base + off
            if (addr >> 16) != upper:
                upper = addr >> 16
                lines.append(rec(0, 4, struct.pack(">H", upper)))
            lines.append(rec(addr & 0xFFFF, 0, data[off:off + 16]))
    lines.append(":00000001FF")
    return "\n".join(lines) + "\n"


def c_array(name, data):
    out = [f"static const uint8_t {name}[{len(data)}] = {{"]
    for i in range(0, len(data), 16):
        out.append("  " + ", ".join(f"0x{b:02X}" for b in data[i:i + 16]) + ",")
    out.append("};")
    return "\n".join(out)


def write_fw_images(images):
    """images: list (ten, version, bytes)"""
    parts = [
        "/* TU DONG SINH boi tools/build_all.py - khong sua tay. */",
        "#pragma once",
        "#include <stdint.h>",
        "",
        "typedef struct { const char *name; uint16_t version; const uint8_t *data; uint32_t size; uint32_t crc32; } fw_image_t;",
        "",
    ]
    for name, _, data in images:
        parts += [c_array(f"FW_{name.upper().replace('-', '_')}_DATA", data), ""]
    parts.append("static const fw_image_t FW_IMAGES[] = {")
    for name, ver, data in images:
        arr = f"FW_{name.upper().replace('-', '_')}_DATA"
        parts.append(f"  {{ \"{name}\", {ver}, {arr}, {len(data)}u, 0x{zlib.crc32(data) & 0xFFFFFFFF:08X}u }},")
    parts += ["};", f"#define FW_IMAGE_COUNT {len(images)}", ""]
    with open(os.path.join(ESP_DIR, "fw_images.h"), "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(parts))


def sync_common():
    dst = os.path.join(ESP_DIR, "src", "common")
    os.makedirs(dst, exist_ok=True)
    for fn in os.listdir(COMMON):
        shutil.copy2(os.path.join(COMMON, fn), os.path.join(dst, fn))


def main():
    os.makedirs(BUILD, exist_ok=True)
    gcc_dir = find_gcc_dir()
    print("Trinh bien dich:", gcc_dir)

    common_src = [os.path.join(COMMON, f) for f in ("ring_buffer.c", "crc.c", "protocol.c")]
    stm_src = [os.path.join(STM_COMMON, f) for f in ("startup.c", "system.c", "uart1.c", "ecu_link.c")]

    print("[1] Bootloader")
    bl = build_target(gcc_dir, "bootloader",
                      common_src + stm_src + [os.path.join(ROOT, "stm32", "bootloader", f) for f in ("main.c", "flash.c")],
                      BL_ADDR, BL_MAX)
    app_src = common_src + stm_src + [os.path.join(ROOT, "stm32", "app", f) for f in ("main.c", "adas.c", "blackbox.c")]
    print("[2] App v1 (co ban)")
    v1 = build_target(gcc_dir, "app_v1", app_src, APP_ADDR, APP_MAX, ["APP_VERSION=1"])
    print("[3] App v2 (an toan: den pha tu dong, phanh gap, qua toc do)")
    v2 = build_target(gcc_dir, "app_v2", app_src, APP_ADDR, APP_MAX, ["APP_VERSION=2"])
    print("[3b] App v3 (tro lai: cruise, tu phanh, tu ne, bao va cham, hop den)")
    v3 = build_target(gcc_dir, "app_v3", app_src, APP_ADDR, APP_MAX, ["APP_VERSION=3"])
    print("[3c] App v4-treo (loi co tinh: treo khi khoi dong, de demo tu quay ve ban cu)")
    v4 = build_target(gcc_dir, "app_v4_treo", app_src, APP_ADDR, APP_MAX, ["APP_VERSION=4", "APP_BUG_HANG=1"])

    with open(os.path.join(BUILD, "full_v1.hex"), "w", newline="\n") as f:
        f.write(ihex([(BL_ADDR, bl), (APP_ADDR, v1), (META_ADDR, meta_bytes(v1, 1))]))
    print("[4] build/full_v1.hex = bootloader + app v1 + metadata")

    write_fw_images([("v1", 1, v1), ("v2", 2, v2), ("v3", 3, v3), ("v4-treo", 4, v4)])
    sync_common()
    print("[5] Da sinh esp32_gateway/fw_images.h va chep common/ sang esp32_gateway/src/common/")
    print("XONG")


if __name__ == "__main__":
    main()
