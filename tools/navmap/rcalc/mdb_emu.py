"""The map database thread (MDB, mdb_tclMapDataBase) in the emulator, with the RNW data server it talks to.

Work in progress (guidance chain). Built next to ri_emu.RouteInfo, which supplies the thread glue (channels, error
log, message sends). What it does, as the radio would after start-up:

- constructs the thread (0x166b2c, thread id 0x19) and runs its init (vtable slot 13, 0x16867c);
- announces the services MDB waits for (service-state messages, header byte 0x18 = 0): 7 RawData, 0x12 RNW data
  server, 6 ResInf;
- system state Normal: Normal::vOnEnter only calls 0x1714b0 on the internal state chart;
- dap_resinffi DefaultDatasetStatus (service 6, property 7, handler 0x16ab7c): MediumID 1, the card's DataSetId,
  data available. MDB then loads its tables through the DAPI RNW loader and its internal chart goes to state 2
  (data access).

The RNW data server (service 0x12) is another process on the radio; no ProcNav thread serves it. The loader
sends dap_rnwfi requests synchronously through the app object's slot 16 and gets the data in a shared memory it
created (name in the request). This module answers from the card copy:
  0x100 GetRootFileHeader          the first u32(root, 0) bytes of nav_root.dat
  0x102 GetGlobalInstructionRecord nav_root.dat range of root record 0x2c (guess, not asked yet)
  0x103 GetGlobalAreaRecord        nav_root.dat range of root record 0x2b
  0x101 readcluster                blocks of navNNNNN.dat and their annexes in aex/aexNNNNN.dat
Each answer is a MethodResult (opcode 7) with positions (fi_tcl_MemPos: offset, size) in that shared memory.

Emulator glue (no OS): shared memory create/map (0x7fb730 / 0x7fbbc0), its name (0x9fd624: sprintf gives nothing),
sleep (0x7fc020), MDB's error report (0x165088, logged), the persistent cache file /dev/ffs/cfg/navi/mdbcomp.ini
(0x7d50dc: not there), the static initialiser of the empty message part 0xfb3190. Record 0x53 (ReqPerm table) is
absent from this card's root header: MDB reports it and goes on, as the radio must.

GetRoadPathInfo (get_road_path_info) runs the handler, then the thread loop's request processing until the pool is
empty, and returns the answer parts for RouteInfo.deliver_road_path_info. See procnav_emu_README.md.
"""
import os, struct
import navpaths  # noqa: F401  (paths)
from rdb_emu import EmuError, M, RNW, Tiles

MDB_SIZE = 0x500
MSG_VTABLE = 0xbba4e0   # amt message object
# message object tail as the firmware leaves it after serialising (seen on fi_msg results)
MSG_TAIL = bytes.fromhex('10e7c800200000000800000001000000') + bytes(4)


class MapDataBase:
    def __init__(s, ri, medium=1):
        s.ri = ri; emu = s.emu = ri.emu
        s.root = open(os.path.join(RNW, 'nav_root.dat'), 'rb').read()
        s.shm = {}          # handle -> [name, size, address]
        s.requests = []     # (function, request bytes)
        s._names = 0
        s.tiles = Tiles(); s._aex = {}
        s.clusters = []    # (key, parts, positions, error) served by readcluster

        def _shm_create(e):
            name = bytes(emu.read(e.arg(0), 64)).split(b'\0')[0]; h = 0x6000 + len(s.shm)
            s.shm[h] = [name, e.arg(2), None]; return h

        def _shm_map(e):
            h = e.arg(0); a = emu.alloc(e.arg(2)); s.shm[h][2] = a; return a

        def _shm_name(e):
            s._names += 1; emu.write(e.arg(0), b'dap_emu_%d\0' % s._names); return 0

        def _mdb_err(e):
            txt = bytes(emu.read(e.arg(1), 100)).split(b'\0')[0].decode('latin1') if e.arg(1) else ''
            ri.errors.append(('MDB error', [hex(e.arg(0)), txt], hex(e.reg(M.UC_MIPS_REG_RA)))); return 0

        emu.stub(0x7fb730, _shm_create); emu.stub(0x7fbbc0, _shm_map); emu.stub(0x9fd624, _shm_name)
        emu.stub(0x7fc020, ret=0)        # sleep (retry delay)
        emu.stub(0x165088, _mdb_err)
        emu.stub(0x7d50dc, ret=-1)       # open the persistent cache file: not there

        # static initialiser 0x523c(1, 0xffff): the empty message part 0xfb3190 that new messages start with
        if not emu.u32(0xfb3190): emu.call(0x523c, 1, 0xffff)
        s.out = 0
        def _open(e):   # the component's slot 6 opens a client channel (DAPI_INTNAVIFI, DAPI_TMCFI, DATASERVER_LI)
            s.out += 1; i = s.out
            return ri.fk.obj(f'mdb_out{i}', impl={4: lambda e2, i=i: ri._send(e2, f'mdb_out{i}')})
        app = ri.fk.component('mdb_app', impl={16: s._transceive})
        s.mdb = mdb = emu.alloc(MDB_SIZE)
        emu.call(0x166b2c, mdb, app, ri.fk.component('mdb_component', impl={6: _open}), emu.call(0x172a8c),
                 max_insns=200_000_000)
        r = emu.call(0x16867c, mdb, max_insns=500_000_000) & 0xffffffff
        if r: raise EmuError(f'MDB init: {r:#x}')
        for h in (0x16b348, 0x16b20c, 0x16ae40):   # services 7 RawData, 0x12 RNW data server, 6 ResInf available
            emu.call(h, mdb, s._service_state(0), max_insns=500_000_000)
        emu.call(0x1714b0, emu.u32(mdb + 0x200))   # system state Normal
        emu.call(0x16ab7c, mdb, s._default_dataset(medium, ri.dsid), max_insns=500_000_000)
        if emu.call(0x7de394, emu.u32(mdb + 0x200), 2) != 1:
            raise EmuError(f'MDB has no data access: {ri.errors[-5:]}')

    # ---- messages to MDB --------------------------------------------------------------------------------
    def _service_state(s, state):
        emu = s.emu; fi = emu.alloc(0x40); emu.call(0x6e610, fi); m = s.ri.fi_msg(fi)
        emu.write(emu.u32(m + 4) + 0x18, bytes([state])); return m

    def _default_dataset(s, medium, dsid):
        """dap_resinffi_tclMsgdap_ri_DefaultDatasetStatus (ctor 0x6e610): fi_tcl_DapDataSetInfo at +0x18 (MediumID
        +4, DatasetID +8, fi_tcl_e8_DapDataAvailable value +0x10)."""
        emu = s.emu; fi = emu.alloc(0x40); emu.call(0x6e610, fi)
        emu.write(fi + 0x18 + 4, struct.pack('<II', medium, dsid)); emu.write(fi + 0x18 + 0x10, struct.pack('<I', 1))
        m = s.ri.fi_msg(fi); emu.write(emu.u32(m + 4) + 0x1b, b'\2'); return m

    def get_road_path_info(s, msg):
        """IntNaviFI GetRoadPathInfo MethodStart (0x20602) -> 0x16bbe0. The data access state chart loads the route's
        clusters (tclDvdAccessOptimizer -> readcluster) and the answer goes out on the thread's own queue (send(message,
        6, target)). Returns the answers as messages for RI: header service 0x16, function 0x602, opcode 7 for a
        single answer, 0xa / 0xb / 0xc for first / middle / last parts (bSendResultStream 0x1f9088)."""
        emu = s.emu; k = len(s.ri.sent)
        r = emu.call(0x16bbe0, s.mdb, msg, max_insns=4_000_000_000) & 0xffffffff
        if r: raise EmuError(f'GetRoadPathInfo: MDB returned {r:#x}')
        # the thread loop 0x16cdfc: while the road data server's request pool is not empty (rds+0xcc), each
        # bProcessRoadDataRequests (0x206950) sends the next part; then RequestPoolEmpty to the internal chart
        rds = emu.u32(s.mdb + 0x204); chart = emu.u32(s.mdb + 0x200)
        for _ in range(10000):
            if not struct.unpack('<h', emu.read(rds + 0xcc, 2))[0]: break
            emu.call(0x206950, rds, max_insns=4_000_000_000)
        else:
            raise EmuError('GetRoadPathInfo: request pool never empties')
        if emu.call(0x7de394, chart, 0) & 0xff: emu.call(0x1659b8, chart, max_insns=100_000_000)
        out = [m for m, a2, fn, ch in s.ri.sent[k:] if str(ch) == f'self@{s.mdb:#x}']
        ops = [7] if len(out) == 1 else [0xa] + [0xb] * (len(out) - 2) + [0xc]
        msgs = []
        for m, op in zip(out, ops):
            n = emu.u32(m + 8); d = bytearray(emu.read(emu.u32(m + 4), n))
            d[0x14:0x16] = struct.pack('<H', 0x16); d[0x18:0x1a] = struct.pack('<H', 0x602); d[0x1a] = op
            dp = emu.alloc(n + 8, bytes(d))
            msgs.append(emu.alloc(0x28, struct.pack('<IIIII', MSG_VTABLE, dp, n, 1, dp) + MSG_TAIL))
        return msgs

    # ---- the RNW data server ----------------------------------------------------------------------------
    def _root_rec(s, t):
        off, cnt = struct.unpack_from('<HH', s.root, 0x10); p = off
        for _ in range(cnt):
            sz, ty = struct.unpack_from('<HH', s.root, p)
            if ty & 0x7fff == t: return s.root[p:p + sz]
            p += sz

    def _reply(s, req, payload, opcode=7):
        """A result message built in Python (a stub must not run firmware code): the request's 0x20-byte header with
        the opcode changed, then the payload; message object with a kind-1 handle (the data pointer itself)."""
        emu = s.emu; h = bytearray(req[:0x20]); n = 0x20 + len(payload)
        h[4:8] = struct.pack('<I', n); h[0x1a] = opcode
        h[0xe:0x10] = req[0xc:0xe]   # the client's application id, checked by the sync receiver (0xb679f4)
        data = emu.alloc(n + 8, bytes(h) + payload)
        return emu.alloc(0x28, struct.pack('<IIIII', MSG_VTABLE, data, n, 1, data) + MSG_TAIL)

    def _transceive(s, e):
        """app slot 16 (message in/out, timeout, &flag): one synchronous request to the data server."""
        emu = s.emu; pm = e.arg(1); m = emu.u32(pm); n = emu.u32(m + 8)
        d = bytes(emu.read(emu.u32(m + 4), n)); fn = struct.unpack_from('<H', d, 0x18)[0]
        s.requests.append((fn, d))
        if os.environ.get('MDB_TRACE'): print('RNW request', d[:0x20].hex(), d[0x20:0x60].hex())
        if fn in (0x100, 0x102, 0x103):
            name = d[0x20 + 13:].split(b'\0')[0]
            shm = next((v[2] for v in s.shm.values() if v[0] == name), None)
            if shm is None: return 1
            if fn == 0x100:
                data = s.root[:struct.unpack_from('<I', s.root, 0)[0]]
            else:
                o, sz = struct.unpack_from('<II', s._root_rec(0x2c if fn == 0x102 else 0x2b), 4); data = s.root[o:o + sz]
            emu.write(shm, data)
            emu.write(pm, struct.pack('<I', s._reply(d, struct.pack('<II', 0, len(data))))); return 0
        if fn == 0x101:
            return s._read_cluster(d, pm)
        s.ri.errors.append(('RNW request not served', [hex(fn), d[0x20:].hex()], ''))
        return 1

    def _annex(s, f, blk):
        """The block's annex in aexNNNNN.dat: section 0 record 0x45 = (u32 offset, u16 size)."""
        mask, toff = struct.unpack_from('<HH', blk, 0x16)   # section mask, section table offset
        if not mask & 1: return None
        o0, n0 = struct.unpack_from('<HH', blk, toff); p = o0
        for _ in range(n0):
            sz, ty = struct.unpack_from('<HH', blk, p)
            if ty == 0x45:
                ao, asz = struct.unpack_from('<IH', blk, p + 4)
                a = s._aex.get(f)
                if a is None:
                    a = s._aex[f] = open(os.path.join(RNW, 'aex', 'aex' + f[3:]), 'rb').read()
                return a[ao:ao + asz]
            p += sz

    def _read_cluster(s, d, pm):
        """dap_rnw_readcluster (0x101). Request: u8 order type, u32 DataSetId, u32, u32, shared memory name, string,
        then a list of (u32 flags, u16 used size, u16 tile id >> 16, u8 parts). Result: the same list, each element
        a fi_tcl_ClusterResultInfo: NavClusterId (8 bytes as requested), fi_tcl_StructureReference = four
        fi_tcl_MemPos (offset, size) in the shared memory, u16 error. Parts (bits of the request byte, see the
        loader's copy 0xb683ac): 1 = the cluster (its first u16, the used size, is checked against the key),
        2 = the block's annex (aexNNNNN.dat), 8 = the fourth position (not served yet)."""
        emu = s.emu; q = d[0x20:]
        name = q[13:].split(b'\0')[0]; p = 13 + len(name) + 1
        p = q.index(b'\0', p) + 1
        h = next((k for k, v in s.shm.items() if v[0] == name), None)
        if h is None: return 1
        shm, cap = s.shm[h][2], s.shm[h][1]
        n, = struct.unpack_from('<I', q, p); p += 4
        out = [struct.pack('<I', n)]; at = 0
        for _ in range(n):
            key8 = q[p:p + 8]; parts = q[p + 8]; p += 9
            pos = [(0xffffffff, 0)] * 4; err = 0
            try:
                f, page, blk = s.tiles.block(key8)
                blk = blk[:struct.unpack_from('<H', blk, 0)[0]]
                want = [(1, 0, blk)]
                if parts & 2:
                    want.append((2, 1, s._annex(f, blk)))
                for bit, i, data in want:
                    if data is None: continue
                    if at + len(data) > cap: raise KeyError('shared memory full')
                    emu.write(shm + at, data); pos[i] = (at, len(data)); at = (at + len(data) + 15) & ~15
            except KeyError as ex:
                err = 0x204; s.ri.errors.append(('RNW readcluster', [key8.hex(), str(ex)], ''))
            out.append(key8 + b''.join(struct.pack('<II', o, z) for o, z in pos) + struct.pack('<H', err))
            s.clusters.append((key8.hex(), parts, pos, err))
        emu.write(pm, struct.pack('<I', s._reply(d, b''.join(out)))); return 0
