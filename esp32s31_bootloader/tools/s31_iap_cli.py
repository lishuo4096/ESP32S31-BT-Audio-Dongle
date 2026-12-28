#!/usr/bin/env python3
"""
ESP32-S31 USB IAP Host CLI (Zero third-party dependencies on Windows).

Uses Windows built-in setupapi.dll + winusb.dll via ctypes to talk directly to
the MS OS 2.0 driverless WinUSB Bulk interface ({7E2A91B4-4F62-4C31-A8D5-E31B00000001})
exposed by BOTH esp32s31_bootloader (1209:31B0) and esp32s31_demo_app (1209:31B1).
"""

import argparse
import ctypes
from ctypes import wintypes
import hashlib
import os
import struct
import sys
import time
import zlib

# ---------------- Protocol Constants (must match s31_iap_proto.h) ----------------
MAGIC = b"S3"
HDR_FMT = "<2sBBIIHH"
HDR_SIZE = struct.calcsize(HDR_FMT)  # 16
MAX_PAYLOAD = 4096

OP_INFO = 0x01
OP_SLOT_LIST = 0x02
OP_BEGIN = 0x03
OP_WRITE = 0x04
OP_COMMIT = 0x05
OP_SELECT_SLOT = 0x06
OP_ERASE_SLOT = 0x07
OP_RUN = 0x08
OP_LOADER = 0x09
OP_ECHO = 0x0A
OP_CONFIG = 0x0B
OP_ROM_DL = 0x0C
OP_TF_LIST = 0x10
OP_TF_FLASH = 0x11
OP_MSC_CTRL = 0x12

STATUS_NAMES = {
    0: "OK",
    1: "BAD_REQUEST",
    2: "RANGE",
    3: "STATE",
    4: "FLASH",
    5: "CRC",
    6: "INVALID_IMAGE",
    7: "NO_SLOT",
    8: "PROTECTED",
    9: "LOADER_ONLY",
    10: "NO_SD",
    11: "IO_ERROR",
    12: "BUSY",
    13: "UNSUPPORTED",
}

MODE_NAMES = {1: "FACTORY_IAP", 2: "USER_APP"}

EP_OUT = 0x01
EP_IN = 0x81

# {7E2A91B4-4F62-4C31-A8D5-E31B00000001}
INFO_FMT = "<BBBBBBBBIIIIIB3s16s32s32s"
SLOT_FMT = "<BBHIII16s32s32s24s8s"
BEGIN_FMT = "<I32sB3s"
TF_ENTRY_FMT = "<I60s"


def status_str(code: int) -> str:
    return STATUS_NAMES.get(code, f"ERR_{code}")


def pack_request(op: int, seq: int, arg0: int = 0, arg1: int = 0, payload: bytes = b"", flags: int = 0) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"Payload too large: {len(payload)} > {MAX_PAYLOAD}")
    return struct.pack(HDR_FMT, MAGIC, op & 0xFF, seq & 0xFF, arg0 & 0xFFFFFFFF, arg1 & 0xFFFFFFFF, len(payload), flags & 0xFFFF) + payload


def unpack_header(buf: bytes):
    if len(buf) < HDR_SIZE:
        raise RuntimeError(f"Short reply header: {len(buf)} bytes")
    magic, op, seq, arg0, arg1, plen, flags = struct.unpack(HDR_FMT, buf[:HDR_SIZE])
    if magic != MAGIC:
        raise RuntimeError(f"Bad reply magic: {magic!r}")
    return op, seq, arg0, arg1, plen, flags


def decode_cstr(raw: bytes) -> str:
    return raw.split(b"\x00", 1)[0].decode("utf-8", errors="replace")


def parse_info(payload: bytes) -> dict:
    vals = struct.unpack(INFO_FMT, payload[:struct.calcsize(INFO_FMT)])
    fw = vals[8]
    return {
        "proto_ver": vals[0],
        "run_mode": vals[1],
        "run_mode_name": MODE_NAMES.get(vals[1], f"MODE_{vals[1]}"),
        "active_slot": vals[2],
        "running_slot": vals[3],
        "slot_count": vals[4],
        "sd_present": bool(vals[5]),
        "msc_mounted": bool(vals[6]),
        "double_plug_en": bool(vals[7]),
        "fw_version": f"{(fw >> 16) & 0xFF}.{(fw >> 8) & 0xFF}.{fw & 0xFF}",
        "flash_size": vals[9],
        "psram_size": vals[10],
        "rx_received": vals[11],
        "rx_total": vals[12],
        "updating_slot": vals[13],
        "chip_name": decode_cstr(vals[15]),
        "app_name": decode_cstr(vals[16]),
        "app_ver": decode_cstr(vals[17]),
    }


def parse_slots(payload: bytes) -> list:
    sz = struct.calcsize(SLOT_FMT)
    slots = []
    for off in range(0, len(payload) - (len(payload) % sz), sz):
        vals = struct.unpack(SLOT_FMT, payload[off:off + sz])
        flags = vals[2]
        slots.append({
            "slot_id": vals[0],
            "subtype": vals[1],
            "flags": flags,
            "valid": bool(flags & (1 << 0)),
            "boot": bool(flags & (1 << 1)),
            "running": bool(flags & (1 << 2)),
            "pending": bool(flags & (1 << 3)),
            "aborted": bool(flags & (1 << 4)),
            "factory": bool(flags & (1 << 5)),
            "offset": vals[3],
            "size": vals[4],
            "ota_state": vals[5],
            "label": decode_cstr(vals[6]),
            "project_name": decode_cstr(vals[7]),
            "version": decode_cstr(vals[8]),
            "date_time": decode_cstr(vals[9]),
            "sha256_prefix": vals[10].hex(),
        })
    return slots


def parse_tf_entries(payload: bytes) -> list:
    sz = struct.calcsize(TF_ENTRY_FMT)
    out = []
    for off in range(0, len(payload) - (len(payload) % sz), sz):
        size, raw_name = struct.unpack(TF_ENTRY_FMT, payload[off:off + sz])
        out.append({"name": decode_cstr(raw_name), "size": size})
    return out


# ---------------- Native Windows WinUSB Transport (zero deps) ----------------
if sys.platform == "win32":
    class GUID(ctypes.Structure):
        _fields_ = [
            ("Data1", wintypes.DWORD),
            ("Data2", wintypes.WORD),
            ("Data3", wintypes.WORD),
            ("Data4", ctypes.c_ubyte * 8),
        ]

    class SP_DEVICE_INTERFACE_DATA(ctypes.Structure):
        _fields_ = [
            ("cbSize", wintypes.DWORD),
            ("InterfaceClassGuid", GUID),
            ("Flags", wintypes.DWORD),
            ("Reserved", ctypes.c_size_t),
        ]

    S31_WINUSB_GUID = GUID(
        0x7E2A91B4, 0x4F62, 0x4C31,
        (ctypes.c_ubyte * 8)(0xA8, 0xD5, 0xE3, 0x1B, 0x00, 0x00, 0x00, 0x01),
    )

    setupapi = ctypes.WinDLL("setupapi", use_last_error=True)
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    winusb = ctypes.WinDLL("winusb", use_last_error=True)

    setupapi.SetupDiGetClassDevsW.argtypes = [ctypes.POINTER(GUID), wintypes.LPCWSTR, wintypes.HWND, wintypes.DWORD]
    setupapi.SetupDiGetClassDevsW.restype = wintypes.HANDLE
    setupapi.SetupDiEnumDeviceInterfaces.argtypes = [
        wintypes.HANDLE, ctypes.c_void_p, ctypes.POINTER(GUID), wintypes.DWORD, ctypes.POINTER(SP_DEVICE_INTERFACE_DATA)
    ]
    setupapi.SetupDiEnumDeviceInterfaces.restype = wintypes.BOOL
    setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [
        wintypes.HANDLE, ctypes.POINTER(SP_DEVICE_INTERFACE_DATA), ctypes.c_void_p, wintypes.DWORD,
        ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p
    ]
    setupapi.SetupDiGetDeviceInterfaceDetailW.restype = wintypes.BOOL
    setupapi.SetupDiDestroyDeviceInfoList.argtypes = [wintypes.HANDLE]
    setupapi.SetupDiDestroyDeviceInfoList.restype = wintypes.BOOL

    kernel32.CreateFileW.argtypes = [
        wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE
    ]
    kernel32.CreateFileW.restype = wintypes.HANDLE
    kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
    kernel32.CloseHandle.restype = wintypes.BOOL

    winusb.WinUsb_Initialize.argtypes = [wintypes.HANDLE, ctypes.POINTER(wintypes.HANDLE)]
    winusb.WinUsb_Initialize.restype = wintypes.BOOL
    winusb.WinUsb_Free.argtypes = [wintypes.HANDLE]
    winusb.WinUsb_Free.restype = wintypes.BOOL
    winusb.WinUsb_SetPipePolicy.argtypes = [wintypes.HANDLE, ctypes.c_ubyte, wintypes.ULONG, wintypes.ULONG, ctypes.c_void_p]
    winusb.WinUsb_SetPipePolicy.restype = wintypes.BOOL
    winusb.WinUsb_WritePipe.argtypes = [
        wintypes.HANDLE, ctypes.c_ubyte, ctypes.c_void_p, wintypes.ULONG, ctypes.POINTER(wintypes.ULONG), ctypes.c_void_p
    ]
    winusb.WinUsb_WritePipe.restype = wintypes.BOOL
    winusb.WinUsb_ReadPipe.argtypes = [
        wintypes.HANDLE, ctypes.c_ubyte, ctypes.c_void_p, wintypes.ULONG, ctypes.POINTER(wintypes.ULONG), ctypes.c_void_p
    ]
    winusb.WinUsb_ReadPipe.restype = wintypes.BOOL


class WinUsbIAPDevice:
    def __init__(self, timeout_ms: int = 5000, pid_filter: str = None):
        self.hfile = None
        self.hwinusb = None
        self.seq = 1
        self.timeout_ms = timeout_ms
        self.pid_filter = pid_filter.lower().replace("0x", "") if pid_filter else None
        self.device_path = ""

    @staticmethod
    def find_devices() -> list:
        if sys.platform != "win32":
            raise RuntimeError("Native WinUSB transport requires Windows")
        DIGCF_PRESENT = 0x02
        DIGCF_DEVICEINTERFACE = 0x10
        hinfo = setupapi.SetupDiGetClassDevsW(ctypes.byref(S31_WINUSB_GUID), None, None, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE)
        if hinfo == wintypes.HANDLE(-1).value:
            return []
        paths = []
        try:
            idx = 0
            while True:
                did = SP_DEVICE_INTERFACE_DATA()
                did.cbSize = ctypes.sizeof(SP_DEVICE_INTERFACE_DATA)
                if not setupapi.SetupDiEnumDeviceInterfaces(hinfo, None, ctypes.byref(S31_WINUSB_GUID), idx, ctypes.byref(did)):
                    break
                idx += 1
                req = wintypes.DWORD(0)
                setupapi.SetupDiGetDeviceInterfaceDetailW(hinfo, ctypes.byref(did), None, 0, ctypes.byref(req), None)
                if req.value <= 4:
                    continue
                buf = ctypes.create_string_buffer(req.value)
                cb = 8 if ctypes.sizeof(ctypes.c_void_p) == 8 else 6
                struct.pack_into("<I", buf, 0, cb)
                if setupapi.SetupDiGetDeviceInterfaceDetailW(hinfo, ctypes.byref(did), buf, req.value, None, None):
                    path = ctypes.wstring_at(ctypes.addressof(buf) + 4)
                    paths.append(path)
        finally:
            setupapi.SetupDiDestroyDeviceInfoList(hinfo)
        return paths

    def open(self) -> None:
        paths = self.find_devices()
        if self.pid_filter:
            needle = f"pid_{self.pid_filter}"
            paths = [p for p in paths if needle in p.lower()]
        if not paths:
            hint = f" matching PID 0x{self.pid_filter.upper()}" if self.pid_filter else ""
            raise RuntimeError(f"No ESP32-S31 IAP/App WinUSB device found{hint} (GUID {{7E2A91B4-4F62-4C31-A8D5-E31B00000001}})")
        self.device_path = paths[0]
        GENERIC_READ = 0x80000000
        GENERIC_WRITE = 0x40000000
        FILE_SHARE_RW = 0x03
        OPEN_EXISTING = 3
        FILE_FLAG_OVERLAPPED = 0x40000000
        hf = kernel32.CreateFileW(self.device_path, GENERIC_READ | GENERIC_WRITE, FILE_SHARE_RW, None, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, None)
        if hf == wintypes.HANDLE(-1).value:
            raise OSError(f"CreateFileW failed: err={ctypes.get_last_error()}")
        hw = wintypes.HANDLE()
        if not winusb.WinUsb_Initialize(hf, ctypes.byref(hw)):
            err = ctypes.get_last_error()
            kernel32.CloseHandle(hf)
            raise OSError(f"WinUsb_Initialize failed: err={err}")
        self.hfile = hf
        self.hwinusb = hw
        PIPE_TRANSFER_TIMEOUT = 0x03
        to = wintypes.ULONG(self.timeout_ms)
        winusb.WinUsb_SetPipePolicy(self.hwinusb, EP_OUT, PIPE_TRANSFER_TIMEOUT, ctypes.sizeof(to), ctypes.byref(to))
        winusb.WinUsb_SetPipePolicy(self.hwinusb, EP_IN, PIPE_TRANSFER_TIMEOUT, ctypes.sizeof(to), ctypes.byref(to))

    def close(self) -> None:
        if self.hwinusb:
            winusb.WinUsb_Free(self.hwinusb)
            self.hwinusb = None
        if self.hfile:
            kernel32.CloseHandle(self.hfile)
            self.hfile = None

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def _read_exact(self, length: int) -> bytes:
        chunks = bytearray()
        while len(chunks) < length:
            need = length - len(chunks)
            buf = ctypes.create_string_buffer(need)
            got = wintypes.ULONG(0)
            if not winusb.WinUsb_ReadPipe(self.hwinusb, EP_IN, buf, need, ctypes.byref(got), None):
                raise OSError(f"WinUsb_ReadPipe failed: err={ctypes.get_last_error()}")
            if got.value == 0:
                raise RuntimeError("Zero-length read from device")
            chunks.extend(buf.raw[:got.value])
        return bytes(chunks)

    def xfer(self, op: int, arg0: int = 0, arg1: int = 0, payload: bytes = b""):
        seq = self.seq
        self.seq = (self.seq + 1) & 0xFF
        pkt = pack_request(op, seq, arg0, arg1, payload)
        written = wintypes.ULONG(0)
        cbuf = ctypes.create_string_buffer(pkt, len(pkt))
        if not winusb.WinUsb_WritePipe(self.hwinusb, EP_OUT, cbuf, len(pkt), ctypes.byref(written), None):
            raise OSError(f"WinUsb_WritePipe failed: err={ctypes.get_last_error()}")
        if written.value != len(pkt):
            raise RuntimeError(f"Short write: {written.value}/{len(pkt)}")

        hdr_bytes = self._read_exact(HDR_SIZE)
        r_op, r_seq, status, r_arg1, r_len, _ = unpack_header(hdr_bytes)
        if r_op != (op | 0x80) or r_seq != seq:
            raise RuntimeError(f"Reply mismatch: op=0x{r_op:02x} seq={r_seq} (expected 0x{op|0x80:02x}/{seq})")
        r_payload = self._read_exact(r_len) if r_len > 0 else b""
        return status, r_arg1, r_payload


def wait_for_mode(want_mode: int, timeout_s: float = 12.0, pid_filter: str = None) -> dict:
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        try:
            with WinUsbIAPDevice(timeout_ms=2000, pid_filter=pid_filter) as dev:
                st, _, payload = dev.xfer(OP_INFO)
                if st == 0:
                    info = parse_info(payload)
                    if info["run_mode"] == want_mode:
                        return info
        except Exception:
            pass
        time.sleep(0.3)
    raise TimeoutError(f"Timed out waiting for mode {MODE_NAMES.get(want_mode, want_mode)}")


def cmd_info(args):
    with WinUsbIAPDevice(pid_filter=args.pid) as dev:
        st, _, payload = dev.xfer(OP_INFO)
        if st != 0:
            raise RuntimeError(f"OP_INFO failed: {status_str(st)}")
        info = parse_info(payload)
        print(f"Chip       : {info['chip_name']}")
        print(f"Mode       : {info['run_mode_name']} (proto v{info['proto_ver']}, fw v{info['fw_version']})")
        print(f"Running App: {info['app_name']} {info['app_ver']}")
        print(f"Memory     : Flash {info['flash_size'] // (1024*1024)} MB | PSRAM {info['psram_size'] // (1024*1024)} MB")
        print(f"Slots      : {info['slot_count']} user slots | ActiveBoot={info['active_slot']} | Running={info['running_slot']}")
        print(f"Storage    : TF={'present' if info['sd_present'] else 'absent'} | MSC={'USB' if info['msc_mounted'] else 'MCU'}")
        print(f"Anti-Brick : 3s double-plug={'ON' if info['double_plug_en'] else 'OFF'}")


def cmd_slots(args):
    with WinUsbIAPDevice(pid_filter=args.pid) as dev:
        st, _, payload = dev.xfer(OP_SLOT_LIST)
        if st != 0:
            raise RuntimeError(f"OP_SLOT_LIST failed: {status_str(st)}")
        slots = parse_slots(payload)
        print(f"{'ID':<4} {'Label':<9} {'Offset':<10} {'Size':<8} {'Flags':<6} {'Project / Version':<34} {'SHA256[0..7]'}")
        for s in slots:
            sid = "FAC" if s["factory"] else str(s["slot_id"])
            flg = "".join([
                "V" if s["valid"] else "-",
                "B" if s["boot"] else "-",
                "R" if s["running"] else "-",
                "P" if s["pending"] else "-",
                "A" if s["aborted"] else "-",
            ])
            proj = f"{s['project_name']} {s['version']}".strip() if s["project_name"] else "(empty)"
            print(f"{sid:<4} {s['label']:<9} 0x{s['offset']:06X}   {s['size']//1024:>4} KB  {flg:<6} {proj:<34} {s['sha256_prefix']}")


def cmd_flash(args):
    data = open(args.bin_path, "rb").read()
    crc = zlib.crc32(data) & 0xFFFFFFFF
    sha = hashlib.sha256(data).digest()
    print(f"Image: {os.path.basename(args.bin_path)} ({len(data)} bytes, CRC32=0x{crc:08X})")

    # If currently in User App, seamlessly reboot into Factory IAP first
    with WinUsbIAPDevice(pid_filter=args.pid) as dev:
        st, _, payload = dev.xfer(OP_INFO)
        if st == 0 and parse_info(payload)["run_mode"] != 1:
            print("Device is in USER_APP mode, requesting reboot into FACTORY_IAP...")
            dev.xfer(OP_LOADER)
    info = wait_for_mode(1, timeout_s=12.0, pid_filter="31b0")
    print(f"Connected to {info['run_mode_name']} v{info['fw_version']}")

    t0 = time.time()
    with WinUsbIAPDevice(timeout_ms=15000, pid_filter="31b0") as dev:
        begin_payload = struct.pack(BEGIN_FMT, crc, sha, 1, b"\x00\x00\x00")
        st, _, _ = dev.xfer(OP_BEGIN, args.slot, len(data), begin_payload)
        if st != 0:
            raise RuntimeError(f"OP_BEGIN failed: {status_str(st)}")

        off = 0
        total = len(data)
        while off < total:
            chunk = data[off:off + MAX_PAYLOAD]
            st, recvd, _ = dev.xfer(OP_WRITE, off, 0, chunk)
            if st != 0:
                raise RuntimeError(f"OP_WRITE @ 0x{off:X} failed: {status_str(st)}")
            off = recvd
            pct = (off * 100) // total
            sys.stdout.write(f"\rFlashing slot ota_{args.slot}: {off}/{total} bytes ({pct}%)")
            sys.stdout.flush()
        print()

        set_boot = 0 if args.no_set_boot else 1
        st, active, _ = dev.xfer(OP_COMMIT, set_boot, 0)
        if st != 0:
            raise RuntimeError(f"OP_COMMIT failed: {status_str(st)}")
        dt = max(time.time() - t0, 0.001)
        print(f"Commit OK in {dt:.2f}s ({(total / 1024.0) / dt:.1f} KB/s), active_slot={active}")

        if args.run:
            st, _, _ = dev.xfer(OP_RUN, args.slot, 1 if args.skip_arm else 0)
            if st != 0:
                raise RuntimeError(f"OP_RUN failed: {status_str(st)}")
            print(f"Booting ota_{args.slot}...")


def cmd_simple(args):
    with WinUsbIAPDevice(timeout_ms=15000, pid_filter=args.pid) as dev:
        if args.cmd == "select":
            st, val, _ = dev.xfer(OP_SELECT_SLOT, args.slot)
        elif args.cmd == "erase":
            st, val, _ = dev.xfer(OP_ERASE_SLOT, args.slot)
        elif args.cmd == "run":
            st, val, _ = dev.xfer(OP_RUN, 0xFF if args.slot is None else args.slot, 1 if args.skip_arm else 0)
        elif args.cmd == "loader":
            st, val, _ = dev.xfer(OP_LOADER)
        elif args.cmd == "romdl":
            st, val, _ = dev.xfer(OP_ROM_DL)
        elif args.cmd == "echo":
            st, val, payload = dev.xfer(OP_ECHO, 0, 0, args.text.encode("utf-8"))
            print(f"Status={status_str(st)} Echo={payload.decode('utf-8', errors='replace')!r}")
            return
        elif args.cmd == "msc":
            st, val, _ = dev.xfer(OP_MSC_CTRL, 1 if args.owner == "usb" else 0)
        elif args.cmd == "tf-list":
            st, _, payload = dev.xfer(OP_TF_LIST)
            if st != 0:
                raise RuntimeError(f"OP_TF_LIST failed: {status_str(st)}")
            for e in parse_tf_entries(payload):
                print(f"  {e['name']:<44} {e['size']} bytes")
            return
        elif args.cmd == "tf-flash":
            st, val, _ = dev.xfer(OP_TF_FLASH, args.slot, 1, args.filename.encode("utf-8"))
        elif args.cmd == "double-plug":
            if args.mode == "get":
                st, val, _ = dev.xfer(OP_CONFIG, 0, 0)
            else:
                st, val, _ = dev.xfer(OP_CONFIG, 1, 1 if args.mode == "on" else 0)
        else:
            raise RuntimeError("Unknown command")
        print(f"Status={status_str(st)} Result={val}")
        if st != 0:
            sys.exit(2)


def main():
    p = argparse.ArgumentParser(description="ESP32-S31 USB IAP Host CLI (WinUSB zero-dep)")
    p.add_argument("--pid", default=None, help="Filter target WinUSB device by hex PID (e.g. 31B0, 31B4, 31B6)")
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("info", help="Show device & IAP info").set_defaults(func=cmd_info)
    sub.add_parser("slots", help="List factory & ota_x slots").set_defaults(func=cmd_slots)

    pf = sub.add_parser("flash", help="Flash a standard ESP-IDF .bin to target ota_x slot")
    pf.add_argument("bin_path")
    pf.add_argument("--slot", type=int, default=0, help="Target OTA slot (0..2)")
    pf.add_argument("--no-set-boot", action="store_true")
    pf.add_argument("--run", action="store_true", help="Reboot into target slot after commit")
    pf.add_argument("--skip-arm", action="store_true", help="Skip 3s double-plug arming once")
    pf.set_defaults(func=cmd_flash)

    ps = sub.add_parser("select", help="Set default boot slot")
    ps.add_argument("slot", type=int)
    ps.set_defaults(func=cmd_simple)

    pe = sub.add_parser("erase", help="Erase user OTA slot")
    pe.add_argument("slot", type=int)
    pe.set_defaults(func=cmd_simple)

    pr = sub.add_parser("run", help="Reboot into active or specified OTA slot")
    pr.add_argument("slot", nargs="?", type=int, default=None)
    pr.add_argument("--skip-arm", action="store_true")
    pr.set_defaults(func=cmd_simple)

    sub.add_parser("loader", help="Reboot device into Factory IAP mode").set_defaults(func=cmd_simple)
    sub.add_parser("romdl", help="Reboot device into ESP32-S31 ROM USBHS Download Mode").set_defaults(func=cmd_simple)

    pec = sub.add_parser("echo", help="Link loopback self-test")
    pec.add_argument("text", nargs="?", default="ESP32-S31-IAP-OK")
    pec.set_defaults(func=cmd_simple)

    pm = sub.add_parser("msc", help="Switch TF/storage ownership (usb | app)")
    pm.add_argument("owner", choices=["usb", "app"])
    pm.set_defaults(func=cmd_simple)

    sub.add_parser("tf-list", help="List .bin files in storage/TF card").set_defaults(func=cmd_simple)

    ptf = sub.add_parser("tf-flash", help="Flash .bin from storage/TF card into slot")
    ptf.add_argument("filename")
    ptf.add_argument("--slot", type=int, default=0)
    ptf.set_defaults(func=cmd_simple)

    pdp = sub.add_parser("double-plug", help="Get/set 3s double-plug IAP detection")
    pdp.add_argument("mode", choices=["get", "on", "off"])
    pdp.set_defaults(func=cmd_simple)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
