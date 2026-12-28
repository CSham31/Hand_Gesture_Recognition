"""board_link.py: talk to the PYNQ-Z2 program over the serial port and parse its answers.

The board program (vitis/ps_filters/helloworld_ps_filters.c, USE_ACCEL) understands these keys:
   g = start a gesture capture,  s = stop it (the board then builds the windows and runs CNN and SNN on raw, FIR and IIR),  q = stream printing on/off.
After 's' it prints  '# WINDOW ...', '#G,...' (raw samples), '#W,...' (the 64 x 6 window), six '# PRED ...' lines and '# GESTURE done'.
"""
import os
import re
import csv
import time
import datetime
import numpy as np

CLASSES = ['circle', 'square', 'triangle', 'stroke', 'idle']
MODELS = ('cnn', 'snn')
STREAMS = ('raw', 'fir', 'iir')
CONFIGS = [(m, s) for m in MODELS for s in STREAMS]

_PRED = re.compile(r'# PRED model=(\w+) stream=(\w+) class=(\d+) (\w+) seq=(\d+) ts=(\d+) logits_q88=(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+) time_us=(\d+)')
_MODEL = re.compile(r'# MODEL loaded=(\w+)')
_ML = re.compile(r'ml=(ON|OFF)')
_SWAP = re.compile(r'# DFX SWAP to=(\w+) bytes=(\d+) shutdown_us=(\d+) decouple_us=(\d+) pcap_us=(\d+) release_us=(\d+) first_inference_us=(\d+) total_downtime_us=(\d+) samples_arrived=(\d+) ring_slots=(\d+) lost=(\d+)')
_REPLAY = re.compile(r'# REPLAY SUMMARY model=(\w+) (\d+) of (\d+)')
_WIN = re.compile(r'# WINDOW stream=(\w+) samples=(\d+) kept=(-?\d+) time_us=(\d+) seq=(\d+)\.\.(\d+)')


def confidence(logits_q88):
    """Softmax over the five logits (Q8.8 -> divide by 256). Returns 5 probabilities. A relative confidence of the network, not a calibrated probability."""
    z = np.asarray(logits_q88, float) / 256.0
    z = z - z.max()
    p = np.exp(z)
    return p / p.sum()


def parse_gesture(lines):
    """lines: the text lines between pressing 's' and '# GESTURE done'. Returns a dict (preds: {(model, stream): {...}})."""
    out = dict(preds={}, G=[], W=[], R=[], samples=None, kept=None, window_us=None, seq=None, stream=None, model=None)
    for ln in lines:
        ln = ln.strip()
        if ln.startswith('#G,'):
            out['G'].append([int(v) for v in ln.split(',')[2:8]])
        elif ln.startswith('#R,'):
            # recording mode: sequence number, time stamp (PL ticks), then the six raw counts
            out['R'].append([int(v) for v in ln.split(',')[1:9]])
        elif ln.startswith('#W,'):
            out['W'].append([int(v) / 1000.0 for v in ln.split(',')[2:8]])
        else:
            mm = _MODEL.search(ln)
            if mm:
                out['model'] = mm.group(1)
                continue
            m = _PRED.search(ln)
            if m:
                out['preds'][(m.group(1), m.group(2))] = dict(cls=int(m.group(3)), name=m.group(4), seq=int(m.group(5)), ts=int(m.group(6)),
                                                              logits=[int(m.group(i)) for i in range(7, 12)], us=int(m.group(12)))
                continue
            m = _WIN.search(ln)
            if m:
                out.update(stream=m.group(1), samples=int(m.group(2)), kept=int(m.group(3)), window_us=int(m.group(4)), seq=int(m.group(6)))
    out['G'] = np.array(out['G'], dtype=int).reshape(-1, 6)
    out['W'] = np.array(out['W'], dtype=float).reshape(-1, 6)
    out['R'] = np.array(out['R'], dtype=np.int64).reshape(-1, 8)
    # DFX program: only the loaded model answers (3 configurations). Older program: all six.
    out['configs'] = [(out['model'], s) for s in STREAMS] if out['model'] else list(CONFIGS)
    out['complete'] = all(c in out['preds'] for c in out['configs'])
    if len(out['R']):                 # a recording has no predictions, it is complete when the samples arrived
        out['configs'], out['complete'] = [], True
    return out


def parse_swap(lines):
    """lines printed after key w (up to '# SWAP done'). Returns dict: ok, model, timings in us, samples_arrived, lost, replay_ok, replay_n, error."""
    out = dict(ok=False, model=None, bytes=None, shutdown_us=None, decouple_us=None, pcap_us=None, release_us=None, first_inference_us=None,
               total_downtime_us=None, samples_arrived=None, ring_slots=None, lost=None, replay_ok=None, replay_n=None, error=None, lines=lines)
    for ln in lines:
        m = _SWAP.search(ln)
        if m:
            k = ['bytes', 'shutdown_us', 'decouple_us', 'pcap_us', 'release_us', 'first_inference_us', 'total_downtime_us', 'samples_arrived', 'ring_slots', 'lost']
            out['model'] = m.group(1)
            out.update({key: int(m.group(i + 2)) for i, key in enumerate(k)})
            out['ok'] = True
        m = _REPLAY.search(ln)
        if m:
            out['replay_ok'], out['replay_n'] = int(m.group(2)), int(m.group(3))
        if 'DFX ERROR' in ln or 'SWAP refused' in ln:
            out['error'] = ln
    return out



def list_ports():
    """All serial ports the computer sees: [(device, description)]."""
    from serial.tools import list_ports as lp
    return [(p.device, p.description) for p in lp.comports()]


def find_port(baud=115200):
    """Find the board's UART: try every USB serial port and keep the one where the board program answers the key q ("# STREAM printing ...").
    (The board's USB cable is an FTDI with two channels: one is JTAG, one is the UART, so the first port is not always the right one.)"""
    import serial
    ports = [d for d, _ in list_ports() if any(k in d for k in ('cu.usbserial', 'cu.usbmodem', 'ttyUSB', 'ttyACM')) or d.upper().startswith('COM')]
    for dev in ports:
        try:
            ser = serial.Serial(dev, baud, timeout=0.3)
        except Exception:
            continue
        ok = False
        try:
            ser.reset_input_buffer(); ser.write(b'q'); t0, txt = time.time(), b''
            while time.time() - t0 < 1.2:
                txt += ser.read(256)
            ok = b'# STREAM' in txt
            if ok:
                ser.write(b'q'); time.sleep(0.3)          # toggle back
        except (serial.SerialException, OSError):
            ok = False                                    # this port vanished or is not the uart (JTAG channel), try the next one
        finally:
            try:
                ser.close()
            except Exception:
                pass
        if ok:
            return dev
    raise RuntimeError('the board program did not answer on any port. Is the program running (SD boot / XSCT con) and is the cable in? Ports tried: %s. '
                       'Set PORT by hand, e.g. PORT = "%s".' % (ports, ports[-1] if ports else 'COM4'))


class Board:
    """Real board on a serial port (pip install pyserial). port='auto' finds it; or give 'COM4' (Windows) / '/dev/cu.usbserial-XXXX' (Mac)."""

    def __init__(self, port='auto', baud=115200):
        import serial
        if port in (None, 'auto'):
            port = find_port(baud)
        print('serial port:', port, 'at', baud)
        self.ser = serial.Serial(port, baud, timeout=0.3)

    def _lines(self, seconds):
        t0, lines = time.time(), []
        while time.time() - t0 < seconds:
            raw = self.ser.readline()
            if raw:
                lines.append(raw.decode('ascii', errors='replace').strip())
        return lines

    def ensure_quiet(self):
        """Make sure the sample stream is not printing (key q toggles). Returns True when it is quiet."""
        self.ser.reset_input_buffer()
        for _ in range(2):
            self.ser.write(b'q')
            text = ' '.join(self._lines(1.0))
            if 'printing OFF' in text:
                return True
        return False

    def start(self, hint=None):
        """Press g: the board starts storing the gesture (it stops by itself after 5 s)."""
        self.ser.reset_input_buffer()
        self.ser.write(b'g')

    def record(self, draw_s=3.5, timeout=40, hint=None):
        """Press g, wait draw_s seconds (you draw the gesture), press s, read the answer. Returns parse_gesture(...)."""
        self.start(hint)
        time.sleep(draw_s)
        return self.stop(timeout)

    def stop(self, timeout=40):
        """Press s and read the answer until '# GESTURE done'. Returns parse_gesture(...)."""
        self.ser.write(b's')
        lines, t0 = [], time.time()
        while time.time() - t0 < timeout:
            raw = self.ser.readline()
            if not raw:
                continue
            ln = raw.decode('ascii', errors='replace').strip()
            lines.append(ln)
            if ln.startswith('# GESTURE done'):
                return parse_gesture(lines)
        raise TimeoutError('no "# GESTURE done" from the board (is the program running? is USE_ACCEL on?)')


def _board_swap(self, timeout=40):
    """Press w: the board swaps CNN <-> SNN with DFX, replays six stored windows on the new model and prints the result. Returns parse_swap(...)."""
    self.ser.reset_input_buffer()
    self.ser.write(b'w')
    lines, t0 = [], time.time()
    while time.time() - t0 < timeout:
        raw = self.ser.readline()
        if not raw:
            continue
        ln = raw.decode('ascii', errors='replace').strip()
        lines.append(ln)
        if ln.startswith('# SWAP done') or ln.startswith('# SWAP refused'):
            return parse_swap(lines)
    raise TimeoutError('no "# SWAP done" from the board (is dfx_live running with the DFX bitstream and the partials in DDR?)')


def _board_set_ml(self, on, timeout=2.0):
    """Switch the ML inference of the board on (True) or off (False). Off = recording mode: a gesture returns its raw samples (#R lines).
    Reads the state with key t first, so it never toggles by mistake. Returns True when the board is in the wanted state."""
    want = 'ON' if on else 'OFF'
    for _ in range(3):
        self.ser.reset_input_buffer(); self.ser.write(b't')
        m = _ML.search(' '.join(self._lines(timeout / 2)))
        if m and m.group(1) == want:
            return True
        self.ser.write(b'm')
        self._lines(0.5)
    return False


def _board_set_stream(self, on):
    """Sample stream of the board on (True) or off. On = the board prints every sample as  'time stamp,ax,ay,az,gx,gy,gz'.
    This selects the RAW stream first (key r), so the numbers are the sensor counts, then switches the printing (key q toggles)."""
    if not on:
        return self.ensure_quiet()
    self.ser.reset_input_buffer(); self.ser.write(b'r'); self._lines(0.5)
    for _ in range(3):
        self.ser.write(b'q')
        text = ' '.join(self._lines(0.8))
        if 'printing ON' in text:
            return True
        # the answer said OFF (or was lost in the stream): the next press toggles it again
    return False


def _board_record_stream(self, draw_s=4.0, timeout=None, hint=None):
    """Collect the sample lines the board prints during draw_s seconds. Returns the same kind of dict as stop(), with
    R = rows of [number, time stamp, ax, ay, az, gx, gy, gz] (raw counts, time stamp in PL ticks)."""
    self.ser.reset_input_buffer()            # what came in while you were reading the plot is old
    lines = self._lines(draw_s)
    rows = []
    for ln in lines:
        p = ln.split(',')
        if len(p) == 7:                      # a sample line. comments start with '#', the first line may be cut in half
            try:
                rows.append([int(v) for v in p])
            except ValueError:
                pass
    R = np.array(rows, dtype=np.int64).reshape(-1, 7)
    R = np.c_[np.arange(1, len(R) + 1), R]
    return dict(preds={}, G=np.zeros((0, 6), int), W=np.zeros((0, 6)), R=R, samples=len(R), kept=len(R), window_us=0,
                seq=int(len(R)), stream='raw', complete=True, model=None, configs=[])


Board.swap = _board_swap
Board.set_ml = _board_set_ml
Board.set_stream = _board_set_stream
Board.record_stream = _board_record_stream


class FakeBoard:
    """Dry run without hardware: made-up answers, so you can practise the session notebook. acc = probability that a prediction is right."""

    def __init__(self, acc=None, seed=0):
        self.rng = np.random.default_rng(seed)
        self.acc = acc or {('cnn', 'raw'): .85, ('cnn', 'fir'): .88, ('cnn', 'iir'): .92, ('snn', 'raw'): .75, ('snn', 'fir'): .72, ('snn', 'iir'): .74}

    model = 'cnn'
    ml = True

    def ensure_quiet(self):
        return True

    def set_ml(self, on, timeout=2.0):
        self.ml = bool(on)
        return True

    def set_stream(self, on):
        return True

    def record_stream(self, draw_s=4.0, timeout=None, hint=None):
        keep, self.ml = self.ml, False
        g = self.record(draw_s=draw_s, hint=hint)
        self.ml = keep
        return g

    def swap(self, timeout=40):
        time.sleep(0.3)
        self.model = 'snn' if self.model == 'cnn' else 'cnn'
        return dict(ok=True, model=self.model, bytes=2792480, shutdown_us=40, decouple_us=2, pcap_us=21000, release_us=30, first_inference_us=40,
                    total_downtime_us=21200, samples_arrived=3, ring_slots=256, lost=0, replay_ok=6, replay_n=6, error=None, lines=[])

    def start(self, hint=None):
        self._hint = hint

    def stop(self, timeout=40):
        return self.record(draw_s=3.0, hint=getattr(self, '_hint', None))

    def record(self, draw_s=3.5, timeout=40, hint=None):
        time.sleep(0.2)
        true = CLASSES.index(hint) if hint in CLASSES else 0
        if not self.ml:
            # a made-up recording: n samples at about 101 Hz, time stamps in PL ticks (0.528 us each), raw counts
            n = int(min(draw_s, 5.0) * 101)
            t = np.arange(n)
            ts = 1000 + np.round(t * 9890 / 0.528 + self.rng.normal(0, 20, n)).astype(np.int64)
            base = np.array([0, 0, -8200, 0, 0, 0])
            motion = np.stack([np.sin(2 * np.pi * (true + 1) * t / n + k) * (0 if true == 4 else 1500) for k in range(6)], 1)
            counts = np.round(base + motion + self.rng.normal(0, 10, (n, 6))).astype(np.int64)
            R = np.c_[t + 1, ts, counts]
            return dict(preds={}, G=np.zeros((0, 6), int), W=np.zeros((0, 6)), R=R, samples=n, kept=n, window_us=0, seq=int(R[-1, 0]), stream='raw',
                        complete=True, model=self.model, configs=[])
        preds = {}
        for cfg in [(self.model, s) for s in STREAMS]:
            c = true if self.rng.random() < self.acc[cfg] else int(self.rng.integers(0, 5))
            lg = list(self.rng.integers(-2000, 500, 5)); lg[c] = int(self.rng.integers(500, 2500))
            preds[cfg] = dict(cls=c, name=CLASSES[c], seq=0, ts=0, logits=[int(v) for v in lg],
                              us=int(self.rng.normal(34 if cfg[0] == 'cnn' else 215, 2)))
        t = np.linspace(0, 1, 64)[:, None]
        W = np.hstack([np.sin(2 * np.pi * (true + 1) * t + k) * (0.2 if k < 3 else 1) for k in range(6)]) + self.rng.normal(0, .05, (64, 6))
        return dict(preds=preds, G=np.zeros((0, 6), int), W=W, samples=int(draw_s * 100), kept=200, window_us=150, seq=0, stream='raw', complete=True,
                    model=self.model, configs=[(self.model, s) for s in STREAMS])


class Logger:
    """One CSV per (session, user). One row per gesture; the windows are also saved as .npz (data/board/windows)."""

    def __init__(self, folder, session, user):
        self.folder, self.session, self.user = folder, session, user
        os.makedirs(os.path.join(folder, 'windows'), exist_ok=True)
        self.path = os.path.join(folder, f'{session}_{user}_log.csv')
        self.cols = ['time', 'session', 'user', 'rep', 'true', 'true_idx', 'samples', 'kept', 'window_us', 'seq'] + \
                    [f'{m}_{s}{x}' for m, s in CONFIGS for x in ('', '_us', '_logits')]
        if not os.path.exists(self.path):
            with open(self.path, 'w', newline='') as f:
                csv.writer(f).writerow(self.cols)

    def add(self, rep, true_label, g):
        row = dict(time=datetime.datetime.now().isoformat(timespec='seconds'), session=self.session, user=self.user, rep=rep, true=true_label,
                   true_idx=CLASSES.index(true_label), samples=g['samples'], kept=g['kept'], window_us=g['window_us'], seq=g['seq'])
        for m, s in CONFIGS:
            p = g['preds'].get((m, s))
            row[f'{m}_{s}'] = p['cls'] if p else -1
            row[f'{m}_{s}_us'] = p['us'] if p else -1
            row[f'{m}_{s}_logits'] = ' '.join(str(v) for v in p['logits']) if p else ''
        with open(self.path, 'a', newline='') as f:
            csv.writer(f).writerow([row[c] for c in self.cols])
        n = sum(1 for _ in open(self.path)) - 1
        np.savez_compressed(os.path.join(self.folder, 'windows', f'{self.session}_{self.user}_{n:03d}_{true_label}.npz'), G=g['G'], W=g['W'])
        return n

    def count(self):
        return max(sum(1 for _ in open(self.path)) - 1, 0)

    def undo_last(self):
        """Delete the last logged gesture (CSV row and its window file). Returns True when something was removed."""
        import glob
        n = self.count()
        if n == 0:
            return False
        rows = open(self.path).read().splitlines()
        with open(self.path, 'w', newline='') as f:
            f.write('\n'.join(rows[:-1]) + '\n')
        for p in glob.glob(os.path.join(self.folder, 'windows', f'{self.session}_{self.user}_{n:03d}_*.npz')):
            os.remove(p)
        return True
