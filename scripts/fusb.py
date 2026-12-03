#!/usr/bin/env python3
"""Use the W25Q flash on the board over USB, without mounting it.

Type "usb" on the board first, then:

  w25q_usb.py --ls [DIR]               list files (default: /)
  w25q_usb.py --read REMOTE [LOCAL]    copy a file from the board
  w25q_usb.py --write LOCAL [REMOTE]   copy a file to the board
  w25q_usb.py --scan                   map of blank / not blank blocks

  --dev /dev/sdX   which disk (default: the only 4 MB removable disk)

Type "usboff" on the board when you're done. Each command opens the drive,
does its job and lets go, so there is nothing to unmount.

Needs littlefs-python (it has the same littlefs 2.11 as the board).
"""

import argparse
import csv
import struct
import glob
import mmap
import os
import sys
import time
if sys.platform == 'darwin':
    import fcntl


try:
    from littlefs import LittleFS, UserContext
    from littlefs.errors import LittleFSError
except ImportError:
    sys.exit("littlefs-python is missing: pip install littlefs-python")

# Must match the board (driver/w25q_lfs.c, driver/w25q_lfs.h).
# cache_size must equal W25Q_LFS_CACHE_SIZE: littlefs stores small files inline
# up to a size derived from the cache, and a reader with a smaller cache than
# the writer cannot open them safely.
BLOCK_SIZE = 4096
LFS_CONFIG = dict(
    block_size=BLOCK_SIZE,
    read_size=16,
    prog_size=16,
    cache_size=4096,
    lookahead_size=128,
    block_cycles=500,
    name_max=255,
)
CHIP_SIZES = (4 << 20, 8 << 20, 16 << 20)   # W25Q32 / 64 / 128


# ----------------------------------------------------------------------------
# The USB disk as a littlefs block device
# ----------------------------------------------------------------------------

class UsbDisk(UserContext):
    """littlefs reads and writes go straight to the board, one 4 KB block at a time.

    The disk is opened with O_DIRECT, so Linux keeps no copy of it in RAM: every
    read really comes from the board, and every write is read back from the
    board to check it landed. The last block littlefs touched is kept here and
    written out when littlefs moves on to another block or syncs.

    USB has no erase command, so erase fills the block with 0xFF: the board
    sees bits going from 0 to 1 and erases the sector itself (usb_msc.c).
    """

    def __init__(self, path, writable):
        flags = os.O_RDWR if writable else os.O_RDONLY
        try:
            try:
                if sys.platform == "darwin":
                    self.fd = os.open(path, flags)
                    fcntl.fcntl(self.fd, fcntl.F_NOCACHE, 1)
                else:
                    self.fd = os.open(path, flags | os.O_DIRECT)
            except OSError:
                self.fd = os.open(path, flags)    # plain file that can't do O_DIRECT (tests)
        except PermissionError:
            sys.exit(f"no permission for {path}: run  sudo chown $USER {path}")
        self.size = os.lseek(self.fd, 0, os.SEEK_END)
        if self.size == 0:
            sys.exit(f"{path} has no medium: type usb on the board first")
        self.buf = mmap.mmap(-1, BLOCK_SIZE)      # page aligned, as O_DIRECT needs
        self.check = mmap.mmap(-1, BLOCK_SIZE)
        self.cur = None                           # block number held in buf
        self.dirty = False
        self.failed = []                          # blocks whose write did not stick

    def _fail(self, msg):
        # Not passed on to littlefs: littlefs-python crashes (assertion) when a
        # file close fails. The command checks disk.failed at the end instead.
        if self.cur not in self.failed:
            self.failed.append(self.cur)
            print(f"WRITE FAILED: {msg}", file=sys.stderr)

    def _flush(self):
        """Writes buf to the board and reads it back to check it landed"""
        if not self.dirty:
            return
        self.dirty = False
        where = f"block {self.cur} (0x{self.cur * BLOCK_SIZE:06X})"
        try:
            os.pwritev(self.fd, [self.buf], self.cur * BLOCK_SIZE)
            os.preadv(self.fd, [self.check], self.cur * BLOCK_SIZE)
        except OSError as e:
            self._fail(f"{where}: USB error ({e.strerror})")
            return
        if self.check[:] != self.buf[:]:
            diff = sum(a != b for a, b in zip(self.check[:], self.buf[:]))
            self._fail(f"{where} reads back with {diff} wrong bytes")

    def _load(self, block):
        if self.cur != block:
            self._flush()
            os.preadv(self.fd, [self.buf], block * BLOCK_SIZE)   # an error here fails the read
            self.cur = block

    def read(self, cfg, block, off, size):
        self._load(block)
        return bytearray(self.buf[off:off + size])

    def prog(self, cfg, block, off, data):
        try:
            self._load(block)
        except OSError as e:
            self.cur = block                      # carry on, but the command will fail
            self.failed.append(block)
            print(f"WRITE FAILED: block {block}: USB error ({e.strerror})", file=sys.stderr)
        self.buf[off:off + len(data)] = data
        self.dirty = True
        return 0

    def erase(self, cfg, block):
        if self.cur != block:
            self._flush()
            self.cur = block
        self.buf[:] = b"\xff" * BLOCK_SIZE
        self.dirty = True
        return 0

    def sync(self, cfg):
        self._flush()
        return 0

    def read_raw(self, block):
        """One block straight from the board (for --scan)"""
        os.preadv(self.fd, [self.check], block * BLOCK_SIZE)
        return bytes(self.check)

    def close(self):
        self._flush()
        os.close(self.fd)


def find_disk():
    """The removable disk whose size is a W25Q chip (the ST-LINK drive is 1 MB)"""
    found = []
    for sysdir in glob.glob("/sys/block/sd*"):
        try:
            removable = open(f"{sysdir}/removable").read().strip() == "1"
            size = int(open(f"{sysdir}/size").read()) * 512
        except OSError:
            continue
        if removable and size in CHIP_SIZES:
            found.append("/dev/" + os.path.basename(sysdir))
    if len(found) == 1:
        return found[0]
    if not found:
        sys.exit("no 4 MB USB disk found: is CN13 plugged in and did you type usb on the board?\n"
                 "(lsblk shows it; pass it with --dev /dev/sdX)")
    sys.exit(f"several possible disks {found}: pick one with --dev")


def open_fs(path, writable):
    disk = UsbDisk(path, writable)
    try:
        # mount=False + mount(): LittleFS(mount=True) FORMATS the chip if mounting fails
        fs = LittleFS(context=disk, block_count=disk.size // BLOCK_SIZE, mount=False, **LFS_CONFIG)
        fs.mount()
    except LittleFSError as e:
        disk.close()
        sys.exit(f"no littlefs on {path} ({e}). The board formats it at boot; nothing was changed here.")
    return disk, fs


def close_fs(disk, fs):
    fs.unmount()
    disk.close()


def why(e):
    """Short reason for a littlefs error (littlefs-python raises OSError for some)"""
    if isinstance(e, FileNotFoundError):
        return "no such file or directory"
    if isinstance(e, IsADirectoryError):
        return "is a directory"
    return str(e) or type(e).__name__


def kb(n):
    return f"{n / 1024:.1f} KB"


# ----------------------------------------------------------------------------
# Commands
# ----------------------------------------------------------------------------

def cmd_ls(dev, path):
    disk, fs = open_fs(dev, writable=False)
    try:
        entries = sorted(fs.scandir(path), key=lambda e: (e.type != 2, e.name))
        for e in entries:
            if e.type == 2:
                print(f"  {e.name}/")
            else:
                print(f"  {e.name:<24} {e.size:>9} bytes")
        if not entries:
            print("  (empty)")
        used = fs.used_block_count
        total = disk.size // BLOCK_SIZE
        print(f"{used} of {total} blocks used, {kb((total - used) * BLOCK_SIZE)} free")
    except (LittleFSError, OSError) as e:
        sys.exit(f"ls {path}: {why(e)}")
    finally:
        close_fs(disk, fs)


# data.bin from "logbin": one record = uint32 seq + 50 float32, little endian
BIN_REC = struct.Struct("<I50f")


def bin_to_csv(data, path):
    """Writes logbin records as CSV: seq, v0..v49. Returns (records, runs, missing)."""
    if len(data) % BIN_REC.size:
        print(f"warning: {len(data) % BIN_REC.size} bytes at the end are not a whole record", file=sys.stderr)
    records = runs = missing = 0
    expect = 0
    with open(path, "w", newline="") as out:
        w = csv.writer(out)
        w.writerow(["seq"] + [f"v{i}" for i in range(50)])
        for rec in BIN_REC.iter_unpack(data[:len(data) - len(data) % BIN_REC.size]):
            seq = rec[0]
            if seq == 0:
                runs += 1                 # seq restarts at 0 on every logbin
            elif seq > expect:
                missing += seq - expect   # samples the board dropped
            expect = seq + 1
            w.writerow([seq] + [f"{v:.7g}" for v in rec[1:]])
            records += 1
    return records, runs, missing


def cmd_read(dev, remote, local, as_csv=False):
    if local is None:
        local = os.path.basename(remote.rstrip("/"))
    elif os.path.isdir(local):
        local = os.path.join(local, os.path.basename(remote))

    disk, fs = open_fs(dev, writable=False)
    try:
        t0 = time.monotonic()
        with fs.open(remote, "rb") as f:
            data = f.read()
        dt = time.monotonic() - t0
    except (LittleFSError, OSError) as e:
        sys.exit(f"read {remote}: {why(e)}")
    finally:
        close_fs(disk, fs)

    print(f"{remote}: {len(data)} bytes in {dt:.1f} s ({kb(len(data) / max(dt, 1e-3))}/s)")
    if as_csv:
        if local.endswith(".bin"):
            local = local[:-4] + ".csv"
        records, runs, missing = bin_to_csv(data, local)
        print(f"-> {local}: {records} records in {runs} runs, {missing} missing")
    else:
        with open(local, "wb") as out:
            out.write(data)
        print(f"-> {local}")


def cmd_write(dev, local, remote):
    if remote is None:
        remote = "/" + os.path.basename(local)
    with open(local, "rb") as f:
        data = f.read()

    disk, fs = open_fs(dev, writable=True)
    try:
        parent = os.path.dirname(remote.rstrip("/"))
        if parent not in ("", "/"):
            fs.makedirs(parent, exist_ok=True)
        t0 = time.monotonic()
        with fs.open(remote, "wb") as f:
            f.write(data)
        close_fs(disk, fs)   # unmount: everything is on the board now (and checked)
        dt = time.monotonic() - t0
        if disk.failed:
            sys.exit(f"write {remote}: FAILED, {len(disk.failed)} blocks did not stick on the board.\n"
                     f"The filesystem on the board may now be damaged: check with --ls, or format on the board.")
    except (LittleFSError, OSError) as e:
        close_fs(disk, fs)
        sys.exit(f"write {remote}: {why(e)}")
    print(f"{local} -> {remote}: {len(data)} bytes in {dt:.1f} s ({kb(len(data) / max(dt, 1e-3))}/s)")


def cmd_scan(dev):
    """Reads the whole chip. '.' = blank (all 0xFF), '#' = not blank."""
    disk = UsbDisk(dev, writable=False)
    total = disk.size // BLOCK_SIZE
    not_blank = []
    t0 = time.monotonic()
    print(f"reading {total} blocks...")
    for b in range(total):
        data = disk.read_raw(b)
        if data.count(0xFF) != BLOCK_SIZE:
            off = next(i for i, v in enumerate(data) if v != 0xFF)
            not_blank.append((b, off, data[off], BLOCK_SIZE - data.count(0xFF)))
    dt = time.monotonic() - t0
    dirty = {b for b, *_ in not_blank}

    # Map: one character per block, 64 blocks per row, row label = first block
    print()
    for row in range(0, total, 64):
        line = "".join("#" if b in dirty else "." for b in range(row, min(row + 64, total)))
        print(f"  {row:4d}   {line}")

    print(f"\n{len(not_blank)} of {total} blocks not blank ({dt:.1f} s)")
    for b, off, val, n in not_blank[:40]:
        print(f"  block {b:4d} (0x{b * BLOCK_SIZE:06X}): first non-FF at +{off:<4d} = {val:02X}, {n} bytes not FF")
    if len(not_blank) > 40:
        print(f"  ... and {len(not_blank) - 40} more")

    # Compare with what littlefs says it uses: the rest is what lfsprep would erase
    try:
        fs = LittleFS(context=disk, block_count=total, mount=False, **LFS_CONFIG)
        fs.mount()
        used = fs.used_block_count
        fs.unmount()
        print(f"littlefs uses {used} blocks, so about {max(len(not_blank) - used, 0)} free blocks are dirty")
    except LittleFSError:
        print("no littlefs on the chip")
    disk.close()


def main():
    p = argparse.ArgumentParser(
        prog="fusb.py",
        description="Read and write the board's W25Q flash over USB.\n"
                    "Type usb on the board first, and usboff when you're done.",
        epilog="examples:\n"
               "  fusb.py --ls                         list /\n"
               "  fusb.py --ls /notes                  list a folder\n"
               "  fusb.py --read flight.bin            copy to ./flight.bin\n"
               "  fusb.py --read flight.bin ~/logs/    copy into a folder\n"
               "  fusb.py --read data.bin --csv        logbin data -> ./data.csv\n"
               "  fusb.py --write notes.txt            copy to /notes.txt on the board\n"
               "  fusb.py --write a.txt /cfg/a.txt     copy to a path (folders are created)\n"
               "  fusb.py --scan                       map of blank / not blank blocks\n"
               "  fusb.py --dev /dev/sdc --ls          pick the disk yourself\n",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dev", metavar="/dev/sdX",
                   help="the disk (default: the only 4 MB removable disk)")
    g = p.add_mutually_exclusive_group()
    g.add_argument("--ls", nargs="?", const="/", metavar="DIR",
                   help="list files in DIR (default: /)")
    g.add_argument("--read", nargs="+", metavar=("REMOTE", "LOCAL"),
                   help="copy REMOTE from the board to LOCAL (default: same name, here)")
    g.add_argument("--write", nargs="+", metavar=("LOCAL", "REMOTE"),
                   help="copy LOCAL to REMOTE on the board (default: /<same name>)")
    p.add_argument("--csv", action="store_true",
                   help="with --read: convert logbin records (data.bin) to CSV")
    g.add_argument("--scan", action="store_true",
                   help="read the whole chip, show which blocks are not blank (~20 s)")
    a = p.parse_args()

    # No command given (just "fusb.py" or only --dev): show the help
    if a.ls is None and not a.read and not a.write and not a.scan:
        p.print_help()
        return

    dev = a.dev or find_disk()
    if a.ls is not None:
        cmd_ls(dev, a.ls)
    elif a.read:
        if len(a.read) > 2:
            p.error("--read takes REMOTE [LOCAL]")
        cmd_read(dev, a.read[0], a.read[1] if len(a.read) > 1 else None, a.csv)
    elif a.write:
        if len(a.write) > 2:
            p.error("--write takes LOCAL [REMOTE]")
        cmd_write(dev, a.write[0], a.write[1] if len(a.write) > 1 else None)
    elif a.scan:
        cmd_scan(dev)


if __name__ == "__main__":
    main()
