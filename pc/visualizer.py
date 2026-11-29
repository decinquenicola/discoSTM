#!/usr/bin/env python3
"""
STM32 Music Visualizer - lato PC (Windows)
==========================================
Cattura l'audio di sistema (WASAPI loopback: tutto ciò che senti, Spotify
compreso), calcola lo spettro e invia ~60 pacchetti/s alla NUCLEO-H755ZI-Q
tramite la porta seriale virtuale dell'ST-LINK.

Uso:
    python visualizer.py                 # auto: trova ST-LINK e uscita audio predefinita
    python visualizer.py --list          # elenca porte COM e dispositivi loopback
    python visualizer.py --port COM5     # porta esplicita
    python visualizer.py --demo          # segnale sintetico (test senza musica)
    python visualizer.py --no-serial --show   # solo anteprima nel terminale
    python visualizer.py --mode 2        # forza un effetto (0..4), default auto
    python visualizer.py --led-range 4   # LED ancora più sensibili (default 6)

Pacchetto (44 byte):
    0xA5 0x5A | bars[32] | leds[6] | flags | level | mode | checksum
    flags bit0 = beat ; mode 0xFF = automatico ; checksum = somma payload & 0xFF
"""
import argparse
import sys
import threading
import time

import numpy as np

SYNC = b"\xA5\x5A"
N_BARS = 32
N_LEDS = 6
ST_VID = 0x0483  # STMicroelectronics

# Bande delle 6 file di LED (Hz): sub-bass, bass, low-mid, mid, high-mid, treble
LED_BANDS = [(20, 60), (60, 250), (250, 500), (500, 2000), (2000, 4000), (4000, 16000)]
BEAT_BAND = (40, 150)


# --------------------------------------------------------------------------
# Analisi audio
# --------------------------------------------------------------------------
class AutoGain:
    """Riferimento che segue il picco in dB e scende lentamente."""

    def __init__(self, range_db, decay_db_s, shape=None, init=-30.0):
        self.range = range_db
        self.decay = decay_db_s
        self.ref = np.full(shape, init, dtype=np.float64) if shape else init

    def __call__(self, db, dt):
        self.ref = np.maximum(db, self.ref - self.decay * dt)
        self.ref = np.maximum(self.ref, -90.0 + self.range)  # non amplificare il rumore
        return np.clip((db - (self.ref - self.range)) / self.range, 0.0, 1.0)


class LedDynamics:
    """Ogni fila si accende quando la sua banda sale SOPRA la propria media recente.

    range_db : dB sopra la soglia per arrivare a piena luminosità (più basso = più sensibile)
    offset_db: quanto sotto la media sta la soglia di accensione (più basso = più buio a riposo)
    tau_s    : memoria della media in secondi (più corto = si adatta più in fretta)
    """

    def __init__(self, n, range_db=6.0, offset_db=1.0, tau_s=0.8):
        self.range, self.offset, self.tau = range_db, offset_db, tau_s
        self.avg = None
        self.n = n

    def __call__(self, db, dt):
        if self.avg is None:
            self.avg = db.copy()
        a = min(1.0, dt / self.tau)
        self.avg += (db - self.avg) * a
        return np.clip((db - (self.avg - self.offset)) / self.range, 0.0, 1.0)


class Analyzer:
    def __init__(self, rate, fft_size=2048, led_range=6.0, led_offset=1.0, led_tau=0.8):
        self.rate = rate
        self.n = fft_size
        self.window = np.hanning(fft_size).astype(np.float32)
        self.wnorm = (np.sum(self.window) / 2.0) ** 2
        freqs = np.fft.rfftfreq(fft_size, 1.0 / rate)
        fmax = min(16000.0, rate / 2 * 0.95)
        edges = np.geomspace(40.0, fmax, N_BARS + 1)
        self.bar_bins = self._bins(freqs, list(zip(edges[:-1], edges[1:])))
        self.led_bins = self._bins(freqs, [(lo, min(hi, fmax)) for lo, hi in LED_BANDS])
        self.beat_bins = self._bins(freqs, [BEAT_BAND])[0]

        self.led_gain = LedDynamics(N_LEDS, led_range, led_offset, led_tau)
        self.lvl_gain = AutoGain(40.0, 4.0)
        self.bars = np.zeros(N_BARS)
        self.leds = np.zeros(N_LEDS)
        self.level = 0.0
        self.beat_hist = []
        self.last_beat = 0.0

    @staticmethod
    def _bins(freqs, bands):
        out = []
        for lo, hi in bands:
            idx = np.where((freqs >= lo) & (freqs < hi))[0]
            if len(idx) == 0:  # banda più stretta della risoluzione FFT
                idx = np.array([np.argmin(np.abs(freqs - (lo + hi) / 2))])
            out.append((int(idx[0]), int(idx[-1]) + 1))
        return out

    @staticmethod
    def _smooth(old, new, up=0.7, down=0.25):
        return np.where(new > old, old + (new - old) * up, old + (new - old) * down)

    def process(self, samples, dt, now):
        x = samples[-self.n:] * self.window
        power = (np.abs(np.fft.rfft(x)) ** 2) / self.wnorm
        rms = float(np.sqrt(np.mean(samples[-self.n:] ** 2)))

        if rms < 1e-4:  # silenzio: spegni tutto dolcemente
            self.bars *= 0.8
            self.leds *= 0.8
            self.level *= 0.8
            return self._pack(False)

        # Potenza sommata per banda logaritmica -> spettro già bilanciato (rumore rosa = piatto)
        bar_db = np.array([10 * np.log10(power[a:b].sum() + 1e-12) for a, b in self.bar_bins])
        led_db = np.array([10 * np.log10(power[a:b].sum() + 1e-12) for a, b in self.led_bins])
        # Barre: un solo riferimento (il picco di tutte) così restano proporzionate tra loro
        ref = self._ref_update(float(bar_db.max()), dt)
        bars = np.clip((bar_db - (ref - 45.0)) / 45.0, 0.0, 1.0)
        leds = self.led_gain(led_db, dt)
        level = float(self.lvl_gain(20 * np.log10(rms + 1e-12), dt))

        self.bars = self._smooth(self.bars, bars)
        self.leds = self._smooth(self.leds, leds, up=0.9, down=0.35)
        self.level = float(self._smooth(np.array(self.level), np.array(level)))

        # Beat: energia dei bassi molto sopra la media degli ultimi ~0.7 s
        a, b = self.beat_bins
        e = float(power[a:b].sum())
        self.beat_hist.append(e)
        if len(self.beat_hist) > 43:
            self.beat_hist.pop(0)
        avg = float(np.mean(self.beat_hist))
        beat = (len(self.beat_hist) > 10 and e > 1.6 * avg and e > 1e-6
                and now - self.last_beat > 0.25)
        if beat:
            self.last_beat = now
        return self._pack(beat)

    _bar_ref = -30.0

    def _ref_update(self, peak_db, dt):
        self._bar_ref = max(peak_db, self._bar_ref - 4.0 * dt, -45.0)
        return self._bar_ref

    def _pack(self, beat):
        return ((self.bars * 255).astype(np.uint8),
                (self.leds * 255).astype(np.uint8),
                int(self.level * 255), beat)


def build_packet(bars, leds, level, beat, mode):
    payload = bytes(bars.tolist()) + bytes(leds.tolist()) + bytes(
        [1 if beat else 0, max(0, min(255, level)), mode & 0xFF])
    return SYNC + payload + bytes([sum(payload) & 0xFF])


# --------------------------------------------------------------------------
# Sorgenti audio
# --------------------------------------------------------------------------
class LoopbackCapture:
    """Cattura WASAPI loopback del dispositivo di uscita (PyAudioWPatch)."""

    def __init__(self, device_name=None, ring=16384):
        import pyaudiowpatch as pyaudio
        self.mod = pyaudio
        self.pa = pyaudio.PyAudio()
        dev = self._find(device_name)
        self.name = dev["name"]
        self.rate = int(dev["defaultSampleRate"])
        self.ch = int(dev["maxInputChannels"])
        self.ring = np.zeros(ring, dtype=np.float32)
        self.lock = threading.Lock()
        self.last_data = 0.0
        self.stream = self.pa.open(format=pyaudio.paFloat32, channels=self.ch,
                                   rate=self.rate, input=True,
                                   input_device_index=dev["index"],
                                   frames_per_buffer=512, stream_callback=self._cb)

    def _find(self, name):
        pa = self.pa
        try:
            wasapi = pa.get_host_api_info_by_type(self.mod.paWASAPI)
        except OSError:
            raise RuntimeError("WASAPI non disponibile su questo sistema")
        loopbacks = list(pa.get_loopback_device_info_generator())
        if name:
            for d in loopbacks:
                if name.lower() in d["name"].lower():
                    return d
            raise RuntimeError(f"Nessun loopback contiene '{name}'. Usa --list.")
        spk = pa.get_device_info_by_index(wasapi["defaultOutputDevice"])
        if spk.get("isLoopbackDevice"):
            return spk
        for d in loopbacks:
            if spk["name"] in d["name"]:
                return d
        if loopbacks:
            return loopbacks[0]
        raise RuntimeError("Nessun dispositivo loopback trovato")

    def _cb(self, in_data, frame_count, time_info, status):
        x = np.frombuffer(in_data, dtype=np.float32)
        if self.ch > 1:
            x = x.reshape(-1, self.ch).mean(axis=1)
        n = len(x)
        with self.lock:
            if n >= len(self.ring):
                self.ring[:] = x[-len(self.ring):]
            else:
                self.ring[:-n] = self.ring[n:]
                self.ring[-n:] = x
            self.last_data = time.monotonic()
        return (None, self.mod.paContinue)

    def latest(self, n):
        # WASAPI loopback non manda callback quando nulla suona -> silenzio
        if time.monotonic() - self.last_data > 0.2:
            return np.zeros(n, dtype=np.float32)
        with self.lock:
            return self.ring[-n:].copy()

    def close(self):
        self.stream.stop_stream()
        self.stream.close()
        self.pa.terminate()

    @staticmethod
    def list_devices():
        import pyaudiowpatch as pyaudio
        pa = pyaudio.PyAudio()
        print("Dispositivi loopback (uscite catturabili):")
        for d in pa.get_loopback_device_info_generator():
            print(f"  [{d['index']}] {d['name']}  {int(d['defaultSampleRate'])} Hz")
        pa.terminate()


class DemoSource:
    """Segnale sintetico: cassa a 120 BPM, hi-hat, accordo che respira."""

    def __init__(self, rate=48000):
        self.rate = rate
        self.name = "demo"
        self.t0 = time.monotonic()

    def latest(self, n):
        t = (time.monotonic() - self.t0) - np.arange(n)[::-1] / self.rate
        kick = np.sin(2 * np.pi * 55 * t) * np.exp(-(t % 0.5) * 9)
        hat = np.random.randn(n) * np.exp(-((t + 0.25) % 0.5) * 40) * 0.25
        pad = 0.08 * (np.sin(2 * np.pi * 220 * t) + np.sin(2 * np.pi * 277 * t)
                      + np.sin(2 * np.pi * 330 * t)) * (0.5 + 0.5 * np.sin(2 * np.pi * 0.2 * t))
        lead = 0.05 * np.sin(2 * np.pi * (1000 + 800 * np.sin(2 * np.pi * 0.1 * t)) * t)
        return (0.6 * kick + hat + pad + lead).astype(np.float32)

    def close(self):
        pass


# --------------------------------------------------------------------------
# Seriale
# --------------------------------------------------------------------------
def find_stlink_port():
    import serial.tools.list_ports
    for p in serial.tools.list_ports.comports():
        desc = f"{p.description} {p.manufacturer or ''}".lower()
        if p.vid == ST_VID or "stlink" in desc or "st-link" in desc:
            return p.device
    return None


class SerialLink:
    def __init__(self, port, baud):
        self.port_arg, self.baud = port, baud
        self.ser = None
        self.next_try = 0.0

    def send(self, data):
        import serial
        if self.ser is None:
            if time.monotonic() < self.next_try:
                return False
            port = self.port_arg or find_stlink_port()
            try:
                if not port:
                    raise serial.SerialException("ST-LINK non trovato")
                self.ser = serial.Serial(port, self.baud, timeout=0, write_timeout=0.05)
                print(f"[seriale] connesso a {port} @ {self.baud}")
            except serial.SerialException as e:
                print(f"[seriale] {e} - riprovo tra 2 s")
                self.next_try = time.monotonic() + 2
                return False
        try:
            self.ser.write(data)
            return True
        except (serial.SerialException, serial.SerialTimeoutException, OSError) as e:
            print(f"[seriale] errore: {e} - riconnessione")
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            self.next_try = time.monotonic() + 1
            return False

    def close(self):
        if self.ser:
            self.ser.close()


# --------------------------------------------------------------------------
def ascii_preview(bars, leds, beat):
    blocks = " ▁▂▃▄▅▆▇█"
    s = "".join(blocks[int(v) * 8 // 255] for v in bars)
    l = " ".join(f"{int(v):3d}" for v in leds)
    return f"\r|{s}| LED {l} {'●' if beat else ' '}"


def main():
    ap = argparse.ArgumentParser(description="Visualizzatore musicale per NUCLEO-H755ZI-Q")
    ap.add_argument("--port", help="porta COM (default: auto ST-LINK)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--device", help="parte del nome del dispositivo di uscita da catturare")
    ap.add_argument("--fps", type=int, default=60)
    ap.add_argument("--mode", type=int, default=255, help="effetto fisso 0..4, 255 = auto")
    ap.add_argument("--demo", action="store_true", help="usa un segnale sintetico")
    ap.add_argument("--no-serial", action="store_true")
    ap.add_argument("--show", action="store_true", help="anteprima ASCII nel terminale")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--led-range", type=float, default=6.0,
                    help="dB per passare da spento a pieno: più basso = LED più sensibili (default 6)")
    ap.add_argument("--led-offset", type=float, default=1.0,
                    help="dB sotto la media in cui i LED iniziano ad accendersi: più basso = più buio a riposo (default 1)")
    ap.add_argument("--led-tau", type=float, default=0.8,
                    help="secondi di memoria della media: più basso = reagisce più ai cambi rapidi (default 0.8)")
    ap.add_argument("--seconds", type=float, default=0, help="durata (0 = infinito)")
    args = ap.parse_args()

    if args.list:
        import serial.tools.list_ports
        print("Porte seriali:")
        for p in serial.tools.list_ports.comports():
            print(f"  {p.device}: {p.description}")
        LoopbackCapture.list_devices()
        return

    src = DemoSource() if args.demo else LoopbackCapture(args.device)
    print(f"[audio] sorgente: {src.name} @ {src.rate} Hz")
    an = Analyzer(src.rate, led_range=args.led_range, led_offset=args.led_offset, led_tau=args.led_tau)
    link = None if args.no_serial else SerialLink(args.port, args.baud)

    period = 1.0 / args.fps
    t_start = last = time.monotonic()
    next_t = last + period
    try:
        while True:
            now = time.monotonic()
            dt, last = now - last, now
            bars, leds, level, beat = an.process(src.latest(an.n), dt, now)
            pkt = build_packet(bars, leds, level, beat, args.mode)
            if link:
                link.send(pkt)
            if args.show:
                sys.stdout.write(ascii_preview(bars, leds, beat))
                sys.stdout.flush()
            if args.seconds and now - t_start > args.seconds:
                break
            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))
            if time.monotonic() - next_t > 0.5:  # siamo rimasti indietro: riallinea
                next_t = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        if link:
            z = np.zeros(N_BARS, np.uint8)
            link.send(build_packet(z, np.zeros(N_LEDS, np.uint8), 0, False, args.mode))
            link.close()
        src.close()
        print("\nCiao!")


if __name__ == "__main__":
    main()
