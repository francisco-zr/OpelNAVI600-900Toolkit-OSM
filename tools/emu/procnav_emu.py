#!/usr/bin/env python3
"""Run single functions of ProcNav.elf (firmware v2.08) under Unicorn.

The navigation process is a 32-bit MIPS IV executable built for the O64 ABI
(64-bit registers, 32-bit pointers; e_flags 0x30982001). This module maps its
two PT_LOAD segments into a MIPS64 little-endian Unicorn CPU (NEC VR5432
model), and replaces a few runtime functions with Python:

* malloc / free use a simple bump heap;
* trace and log calls return 0;
* any `syscall` stops the run with an error naming the service code in $v0.

`call(addr, *args)` runs one function: the first four arguments go in
$a0-$a3, the rest in the caller's stack slots at sp+0x20, sp+0x28, ...
(8 bytes each, as the O64 ABI expects).

The firmware is not included in this repository. Pass the path of your own
extracted ProcNav.elf (see tools/xozl_tool.py).
"""

from __future__ import annotations

import os
import struct

from unicorn import Uc, UcError, UC_ARCH_MIPS, UC_MODE_MIPS64, UC_MODE_LITTLE_ENDIAN
from unicorn import UC_HOOK_CODE, UC_HOOK_INTR, UC_HOOK_MEM_UNMAPPED, UC_PROT_ALL
from unicorn import mips_const as M

# Addresses in firmware v2.08 ProcNav.elf.
V208 = {
    'malloc': 0x7fb778,
    'free': 0x7fb970,
    'trace': (0x7f7808, 0x7f7500, 0x7f75d8, 0x7f7620, 0x7f77a4, 0x9fadd8, 0x7f6ddc, 0x7f74b8),
    'unwind_resume': 0x808060,
}

STACK_TOP = 0x7ff00000
STACK_SIZE = 0x100000
HEAP_BASE = 0x40000000
HEAP_SIZE = 0x4000000
RETURN_MAGIC = 0x7fff0000  # mapped page with no code; reaching it ends a call

ARG_REGS = (M.UC_MIPS_REG_A0, M.UC_MIPS_REG_A1, M.UC_MIPS_REG_A2, M.UC_MIPS_REG_A3)


class EmuError(RuntimeError):
    pass


def _page_down(x: int) -> int:
    return x & ~0xfff


def _page_up(x: int) -> int:
    return (x + 0xfff) & ~0xfff


class ProcNav:
    def __init__(self, elf_path: str, addrs: dict = V208, trace_calls: bool = False):
        self.addrs = addrs
        self.trace_calls = trace_calls
        self.uc = Uc(UC_ARCH_MIPS, UC_MODE_MIPS64 | UC_MODE_LITTLE_ENDIAN)
        try:
            self.uc.ctl_set_cpu_model(M.UC_CPU_MIPS64_VR5432)
        except (AttributeError, UcError):
            pass
        # Enable the FPU (CU1) in 64-bit register mode (FR): the code uses
        # odd-numbered registers for doubles, e.g. `ldc1 $f1`. On MIPS IV CPUs the XX bit
        # (bit 31, CU3) enables the MIPS IV FPU extensions (madd.d, ldxc1, cvt.d.l, ...):
        # without it they raise "reserved instruction".
        status = self.uc.reg_read(M.UC_MIPS_REG_CP0_STATUS)
        self.uc.reg_write(M.UC_MIPS_REG_CP0_STATUS, status | (1 << 31) | (1 << 29) | (1 << 26))
        self._load_elf(elf_path)
        self._guard_hooks()
        self.uc.mem_map(STACK_TOP - STACK_SIZE, STACK_SIZE + 0x1000, UC_PROT_ALL)
        self.uc.mem_map(_page_down(RETURN_MAGIC), 0x1000, UC_PROT_ALL)
        self.uc.mem_map(HEAP_BASE, HEAP_SIZE, UC_PROT_ALL)
        self.heap_next = HEAP_BASE
        self.allocs: dict[int, int] = {}
        self.log: list = []
        self._stubs = {addrs['malloc']: self._malloc, addrs['free']: self._free}
        for t in addrs['trace']:
            self._stubs[t] = self._ret0
        self._stubs[addrs['unwind_resume']] = self._unwind
        for a in self._stubs:
            self.uc.hook_add(UC_HOOK_CODE, self._on_stub, begin=a, end=a)
        self.uc.hook_add(UC_HOOK_INTR, self._on_intr)
        self.uc.hook_add(UC_HOOK_MEM_UNMAPPED, self._on_unmapped)
        self._error: str | None = None
        # syscall service code -> fn(self) returning $v0; default_syscall (if not None) answers the rest
        self.syscalls: dict = {}
        self.default_syscall: int | None = None
        self.syscall_log: list = []

    # ---- hook safety ---------------------------------------------------
    def in_delay_slot(self, addr: int) -> bool:
        """True if the instruction before addr is a branch or jump (addr is its delay slot)."""
        try:
            w = struct.unpack('<I', bytes(self.uc.mem_read(addr - 4, 4)))[0]
        except UcError:
            return False
        op = w >> 26
        if op == 0:
            return (w & 0x3f) in (0x08, 0x09)                        # jr, jalr
        if op == 0x11:
            return (w >> 21 & 0x1f) == 8                             # bc1f/bc1t(l)
        return op in (0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x14, 0x15, 0x16, 0x17)

    def _guard_hooks(self) -> None:
        """Unicorn 2.1 resumes an instruction interrupted by a hook in a branch-likely delay
        slot wrongly (the loop counter is advanced twice: seen at ProcNav 0x34dc88, where a
        no-op memory-write hook halved a fill loop and changed a route result).
        So: refuse code hooks on delay slots, and warn about memory read/write hooks."""
        raw = self.uc.hook_add
        from unicorn import UC_HOOK_MEM_WRITE, UC_HOOK_MEM_READ

        def checked(htype, cb, user_data=None, begin=1, end=0, *a, **k):
            if htype & UC_HOOK_CODE and begin <= end and end - begin < 0x100:
                for x in range(begin, end + 1, 4):
                    if self.in_delay_slot(x):
                        raise EmuError(f'code hook at {x:#x} is in a delay slot: results would be unreliable')
            if htype & (UC_HOOK_MEM_WRITE | UC_HOOK_MEM_READ) and not os.environ.get('EMU_ALLOW_MEM_HOOKS'):
                import warnings
                warnings.warn('memory read/write hooks can change ProcNav results under Unicorn 2.1 '
                              '(delay-slot restart bug); use them only for diagnosis', RuntimeWarning, 2)
            return raw(htype, cb, user_data, begin, end, *a, **k)
        self.uc.hook_add = checked

    # ---- loading -------------------------------------------------------
    def _load_elf(self, path: str) -> None:
        data = open(path, 'rb').read()
        if data[:4] != b'\x7fELF' or data[4] != 1 or data[5] != 1:
            raise EmuError('not a 32-bit little-endian ELF')
        e_phoff, = struct.unpack_from('<I', data, 0x1c)
        e_phentsize, e_phnum = struct.unpack_from('<HH', data, 0x2a)
        self.segments = []
        for i in range(e_phnum):
            p_type, off, vaddr, _, filesz, memsz, flags, _ = struct.unpack_from(
                '<8I', data, e_phoff + i * e_phentsize)
            if p_type != 1:
                continue
            lo, hi = _page_down(vaddr), _page_up(vaddr + memsz)
            self.uc.mem_map(lo, hi - lo, UC_PROT_ALL)
            self.uc.mem_write(vaddr, data[off:off + filesz])
            self.segments.append((vaddr, memsz))

    # ---- memory helpers ------------------------------------------------
    def alloc(self, size: int, data: bytes | None = None) -> int:
        addr = self._bump(size)
        if data:
            self.uc.mem_write(addr, bytes(data))
        return addr

    def _bump(self, size: int) -> int:
        addr = (self.heap_next + 15) & ~15
        if addr + size > HEAP_BASE + HEAP_SIZE:
            raise EmuError('emulated heap exhausted')
        self.heap_next = addr + max(size, 1)
        self.uc.mem_write(addr, b'\0' * size)
        self.allocs[addr] = size
        return addr

    def read(self, addr: int, n: int) -> bytes:
        return bytes(self.uc.mem_read(addr, n))

    def u32(self, addr: int) -> int:
        return struct.unpack('<I', self.read(addr, 4))[0]

    def reg(self, r: int) -> int:
        return self.uc.reg_read(r) & 0xffffffff

    # ---- stubs ---------------------------------------------------------
    def _return(self, value: int) -> None:
        self.uc.reg_write(M.UC_MIPS_REG_V0, value)
        self.uc.reg_write(M.UC_MIPS_REG_PC, self.uc.reg_read(M.UC_MIPS_REG_RA))

    def _malloc(self) -> None:
        n = self.reg(M.UC_MIPS_REG_A0)
        a = self._bump(n)
        if self.trace_calls:
            self.log.append(('malloc', n, hex(a)))
        self._return(a)

    def _free(self) -> None:
        if self.trace_calls:
            self.log.append(('free', hex(self.reg(M.UC_MIPS_REG_A0))))
        self._return(0)

    def _ret0(self) -> None:
        if self.trace_calls:
            self.log.append(('trace', hex(self.reg(M.UC_MIPS_REG_PC)), hex(self.reg(M.UC_MIPS_REG_RA))))
        self._return(0)

    def _unwind(self) -> None:
        self._error = f'exception unwind reached from {self.reg(M.UC_MIPS_REG_RA):#x}'
        self.uc.emu_stop()

    def _on_stub(self, uc, address, size, user) -> None:
        self._stubs[address]()

    def _on_intr(self, uc, intno, user) -> None:
        pc = self.reg(M.UC_MIPS_REG_PC)
        code = self.reg(M.UC_MIPS_REG_V0)
        if intno == 17 and (code in self.syscalls or self.default_syscall is not None):
            # The syscall stubs pass their arguments in a block at $a0 (8-byte slots).
            h = self.syscalls.get(code)
            v = h(self) if h else self.default_syscall
            self.syscall_log.append((code, self.reg(M.UC_MIPS_REG_RA), v))
            self.uc.reg_write(M.UC_MIPS_REG_V0, _sx32(v) & 0xffffffffffffffff)
            return
        self._error = (f'syscall/exception {intno} at {pc:#x} (called from {self.reg(M.UC_MIPS_REG_RA):#x}), '
                       f'service code $v0={self.reg(M.UC_MIPS_REG_V0):#x}')
        uc.emu_stop()

    def _on_unmapped(self, uc, access, address, size, value, user) -> bool:
        self._error = (f'unmapped access at {address:#x} (pc {self.reg(M.UC_MIPS_REG_PC):#x}, '
                       f'ra {self.reg(M.UC_MIPS_REG_RA):#x}); stack: {self.backtrace()}')
        return False

    def backtrace(self, depth: int = 12) -> str:
        """Return addresses found on the stack (heuristic: words that follow a jal/jalr)."""
        sp = self.reg(M.UC_MIPS_REG_SP); out = []
        lo, hi = self.segments[0][0], self.segments[0][0] + self.segments[0][1]
        for a in range(sp, min(sp + 0x4000, STACK_TOP), 8):
            v = self.u32(a)
            if lo <= v - 8 < hi and v & 3 == 0:
                op = self.u32(v - 8)
                if op >> 26 == 3 or (op >> 26 == 0 and op & 0x3f == 9):
                    out.append(f'{v - 8:#x}')
                    if len(out) >= depth:
                        break
        return ' '.join(out)

    def stub(self, addr: int, fn=None, ret: int = 0, hook: bool = True) -> None:
        """Replace the function at `addr`: call fn(self) and return its value (or `ret`).

        fn may also redirect execution itself and return the string 'jumped'.
        hook=False: the caller has already put one code hook (self._on_stub) over a range that holds addr. Unicorn
        walks the whole hook list on every hooked instruction, so thousands of one-address hooks (fake vtables)
        slow down every stubbed call.
        """
        def run() -> None:
            v = fn(self) if fn else ret
            if v != 'jumped':
                self._return(_sx32(v or 0) & 0xffffffffffffffff)
        new = addr not in self._stubs
        self._stubs[addr] = run
        if new and hook:
            self.uc.hook_add(UC_HOOK_CODE, self._on_stub, begin=addr, end=addr)

    def arg(self, i: int) -> int:
        """Argument i (0-based) of the function being entered (O64: stack args at sp+0x20+8k)."""
        if i < 4:
            return self.reg(ARG_REGS[i])
        sp = self.reg(M.UC_MIPS_REG_SP)
        return self.u32(sp + 0x20 + 8 * (i - 4))

    def write(self, addr: int, data: bytes) -> None:
        self.uc.mem_write(addr, bytes(data))

    # ---- calling -------------------------------------------------------
    def call(self, addr: int, *args: int, max_insns: int = 50_000_000) -> int:
        sp = STACK_TOP - 0x1000
        stack_args = args[4:]
        sp -= 0x20 + 8 * len(stack_args) + 0x10
        sp &= ~0xf
        for i, v in enumerate(stack_args):
            self.uc.mem_write(sp + 0x20 + 8 * i, struct.pack('<q', _sx32(v)))
        for r, v in zip(ARG_REGS, args[:4]):
            self.uc.reg_write(r, _sx32(v) & 0xffffffffffffffff)
        self.uc.reg_write(M.UC_MIPS_REG_SP, sp)
        self.uc.reg_write(M.UC_MIPS_REG_RA, RETURN_MAGIC)
        self._error = None
        try:
            self.uc.emu_start(addr, RETURN_MAGIC, count=max_insns)
        except UcError as ex:
            raise EmuError(self._error or f'{ex} at pc {self.reg(M.UC_MIPS_REG_PC):#x}') from None
        if self._error:
            raise EmuError(self._error)
        if self.reg(M.UC_MIPS_REG_PC) != RETURN_MAGIC:
            raise EmuError(f'stopped at {self.reg(M.UC_MIPS_REG_PC):#x} (instruction limit?)')
        return self.reg(M.UC_MIPS_REG_V0)


def _sx32(v: int) -> int:
    v &= 0xffffffff
    return v - (1 << 32) if v & 0x80000000 else v
