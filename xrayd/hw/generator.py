"""Pixarray 100 generator driver for xrayd. Drop-in replacement for xrayd/hw/generator.py.
 
Derived from xrayd (https://github.com/Codgedodger/faxitron-bioptics-reverse-engineering), GPL-3.0.
 
The Pixarray 100 (PIC18F8490) speaks an older dialect than the BioVision unit xrayd was written for.
This driver turns it into what controller.py expects, so no other xrayd file changes:
- "CB" is answered ACK ESC ESC ACK CR, not ESC ACK CR.
- Beam on/off and the Start button are signalled on DSR and CTS, not as TDTR1/TDTR0/TRTS1 messages.
- PC RTS on stops the beam, so RTS stays off here (pyserial turns it on by default).
- CMSS, CCAL0 and RVER do not exist. Their letters would change the mode, so they are never sent.
Needs a null-modem cable that crosses the handshake lines (4-6 and 7-8, both ways).
"""
import queue, re, threading, time
import serial
 
ESC, CR, ACK, NAK = b'\x1b', b'\r', '<ACK>', '<NAK>'
KV_MIN, KV_MAX = 10, 50          # raise KV_MAX to 50 only with the modified firmware
MS_MIN, MS_MAX = 100, 19900
BEAM_SIGNAL_S = 0.5              # no DSR this long after CX1: stop, as the beam cannot be monitored
 
 
class Generator:
    def __init__(self, port='/dev/xray-gen', log=print):
        self.log = log
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, 19200, 0.05
        self.s.rts, self.s.dtr = False, True     # set before opening
        self.s.open()
        self.q = queue.Queue(); self.alive = True
        self.tx = threading.Lock()
        self.fired = None                        # time of a CX1 still waiting for beam-on
        self.reader = threading.Thread(target=self._reader, daemon=True); self.reader.start()
        self.lines = threading.Thread(target=self._lines, daemon=True); self.lines.start()
        self._write(ESC + CR); time.sleep(0.1)   # clears a half-received command; a bare CR would give NAK
        self.send('CX0'); time.sleep(0.1)
        self.drain()
 
    # ---------------------------------------------------------------- receive
    def _put(self, msg):
        self.q.put((time.time(), msg)); self.log('RX', msg)
 
    def _reader(self):
        buf = b''
        while self.alive:
            buf += self.s.read(64)
            # these replies have no CR, so take them out before splitting into lines
            while b'\x15\x15\n' in buf:
                buf = buf.replace(b'\x15\x15\n', b'', 1); self._put(NAK)
            buf = buf.replace(b'\x06\x06\n', b'')                # CX0
            buf = buf.replace(b'\x1b\x1b\x06\x1d\x1d', b'')      # CX1 (not proof of beam)
            while CR in buf:
                frame, buf = buf.split(CR, 1)
                if frame.endswith(b'\x06'):
                    self._put(ACK); continue
                m = re.search(rb'[ -~]+$', frame)
                if m: self._put(self._modern(m[0].decode()))
 
    @staticmethod
    def _modern(msg):
        """TBA024.000000.2004900 -> TBA024.00000.200004900 (kV, mA, ms), as controller.py slices it."""
        m = re.fullmatch(r'(TB[MVEA])(\d{3}\.\d\d)(\d{4}\.\d)(\d{6})', msg)
        return f'{m[1]}{m[2]}{float(m[3]):06.2f}{int(m[4]):07d}' if m else msg
 
    def _lines(self):
        """DSR = beam on, CTS = Start pressed (CTS is also on during the beam)."""
        dsr, cts = self.s.dsr, self.s.cts
        while self.alive:
            d, c = self.s.dsr, self.s.cts
            if d != dsr:
                dsr = d; self.fired = None
                self._put('TDTR1' if d else 'TDTR0')
            if c != cts:
                cts = c
                if c and not d: self._put('TRTS1')
            t = self.fired
            if t and time.time() - t > BEAM_SIGNAL_S:
                self.fired = None
                self.log('ERR', 'no beam-on signal on DSR after CX1: beam stopped. Check doors and cable')
                self._stop()
            time.sleep(0.005)
 
    @property
    def link_up(self):
        return self.reader.is_alive() and self.lines.is_alive()
 
    def drain(self):
        while not self.q.empty(): self.q.get_nowait()
 
    # ---------------------------------------------------------------- send
    def _write(self, data):
        with self.tx: self.s.write(data)
 
    def _stop(self):
        """Two independent ways to stop the beam: the CX0 command and the RTS line."""
        try:
            self.s.rts = True
            self._write(ESC + b'CX0' + CR); time.sleep(0.02)
        finally:
            self.s.rts = False
 
    def send(self, cmd):
        self.log('TX', cmd)
        if cmd == 'CX0':
            self.fired = None; self._stop()
        elif cmd == 'CX1':
            if self.s.dsr: raise RuntimeError('beam-on signal already present: not firing')
            self.fired = time.time(); self._write(ESC + b'CX1' + CR)
        elif cmd == 'RB':
            self._write(ESC + b'RB' + CR)
        elif cmd.startswith('CB'):
            self._write(ESC + self._checked(cmd).encode() + CR)
        elif cmd == 'RVER':
            self._put('TVERPIXARRAY100')         # no version command on this unit
        elif not cmd.startswith(('CMSS', 'CCAL')):
            raise ValueError(f'command {cmd!r} is not supported on the Pixarray 100')
 
    @staticmethod
    def _checked(cmd):
        m = re.fullmatch(r'CB[MVEA](\d{3}\.\d\d)(\d{3}\.\d\d)(\d{6})', cmd)
        if not m: raise ValueError(f'malformed settings {cmd!r}')
        kv, ma, ms = float(m[1]), float(m[2]), int(m[3])
        if not (KV_MIN <= kv <= KV_MAX and kv == int(kv)):
            raise RuntimeError(f'{kv} kV: this unit takes whole kV from {KV_MIN} to {KV_MAX}')
        if not (MS_MIN <= ms <= MS_MAX and ms % 100 == 0):
            raise RuntimeError(f'{ms} ms: this unit takes {MS_MIN} to {MS_MAX} ms in steps of 100')
        if ma != 0.2:
            raise RuntimeError(f'{ma} mA: current is fixed on this unit; its readback is always 0.2, so set 0.2')
        return cmd
 
    def wait_for(self, pred, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                t, m = self.q.get(timeout=0.02)
                if pred(m): return t, m
            except queue.Empty: pass
        return None
 
    def query(self, cmd, prefix, timeout=1.0):
        self.drain(); self.send(cmd); r = self.wait_for(lambda m: m.startswith(prefix), timeout); return r and r[1]
 
    def safe(self):
        self.send('CX0'); time.sleep(0.4); self.send('CX0')
 
    def close(self):
        try: self.send('CX0')
        finally:
            self.alive = False; time.sleep(0.1); self.s.close()
 
