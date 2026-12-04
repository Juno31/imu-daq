"""Delsys Trigno EMG recorded by IMU Wireless itself, through the Trigno SDK (Trigno Control Utility TCP server).

Source for every protocol detail: Delsys "Trigno SDK User's Guide" MAN-025-3-5 (SDK 3.5.x), delsys.com/support/trigno-sdk
("A license-free server which delivers digital samples over a TCP/IP connection").

  command port 50040    ASCII commands, each ended by <CR><LF>, a packet by a second <CR><LF> (6.2); replies "OK",
                        "INVALID COMMAND", "CANNOT COMPLETE" (6.4); the server answers a new connection with its version
                        (6.3.1); "STOPPED" when a stop trigger arrives (6.3.26)
  EMG data port 50043   16 channels, IEEE float32, little-endian by default (6.1.1, 6.3.24), one value per channel
                        per sample, channels interleaved (every 16th value is the same channel)
  AUX data port 50044   144 channels = 16 sensor slots x 9 (6.1.1, 6.1.3)
  BACKWARDS COMPATIBILITY ON + UPSAMPLE ON: EMG 2000 Hz, AUX 148.148 Hz (6.1.2); the actual rates are read back as
                        MAX SAMPLES EMG? / FRAME INTERVAL? (and AUX), as the guide says, and saved

The EMGworks application is not used: the Trigno Control Utility (installed with EMGworks, or standalone for SDK
users) must be running on this PC or on another PC on the network (setting "host"). When the host is this PC and
nothing answers on the command port, Connect starts it (setting "tcu_auto", program "tcu_path", default the EMGworks
install's SensorBaseControl.exe) and waits up to TCU_WAIT_S for its server; on the lab PC it answered 7.6 s after launch
(2026-12-04). Close EMGworks first; the guide does not say whether both can use the base station at once.

Per trial (<trial>/), <base> = the file-name pattern of the settings (default "emg"; {trial}, {subject}, {task},
{date}, {trialno} are filled in, e.g. "{trial}_emg" -> sub01_walking_trial01_emg):
  <base>.csv        sample, t_s (= sample / fs), the EMG of each active sensor (<name>_emg); setting columns = "all":
                    all 16 slots (always all 16 when an active sensor has more than one EMG channel)
  <base>_aux.csv    sample, t_s, the 9 AUX channels of every sensor that was paired + active at Start (<name>_aux1..9);
                    all 16 slots if none was reported (setting save_aux)
  <base>_timing.csv port, pc_time_s, samples: PC time each block of data arrived and the sample count after it
                    (setting save_timing)
  emg.json          always this name: base, sensors, rates, sample counts, the start / stop times, the sync window
                    (below) and "files" = the names of the files above

Sync (PC clock, as events.csv; IMU frames are mapped through events.csv / imu.csv pc_time_s):
  EMG sample 0 was taken after the START command was sent (t_start_sent) and no later than
  t0_latest = min over data blocks of (arrival time - (samples so far - 1) / fs): a sample cannot arrive before it
  was taken. The window [t_start_sent, t0_latest] is saved; its width is the sync uncertainty from timestamps alone.
  A tap seen by an IMU and a Trigno sensor's accelerometer gives the true offset (tools/emg_sync.py).

Standard library only.
"""
import collections
import csv
import json
import os
import socket
import struct
import subprocess
import threading
import time

CMD_PORT, EMG_PORT, AUX_PORT = 50040, 50043, 50044
EMG_CH, AUX_CH, AUX_PER_SENSOR, SLOTS = 16, 144, 9, 16
LIVE_BIN = 10                     # live view: EMG samples per bin (5 ms at 2000 Hz): min, max, sum of squares
LIVE_BINS = 6400                  # 32 s of bins


def _f(s, default=None):
    try:
        return float(str(s).strip().split()[0])
    except (ValueError, IndexError):
        return default


class Port:
    """One data port: a socket read on its own thread; whole samples (channels x float32) go to on_samples."""

    def __init__(self, name, nch, on_samples):
        self.name, self.nch, self.on_samples = name, nch, on_samples
        self.width = 4 * nch
        self.rest = b""
        self.sock = None
        self.bytes = 0

    def realign(self):
        self.rest = b""

    def feed(self, data, t):
        self.bytes += len(data)
        buf = self.rest + data
        n = len(buf) // self.width
        self.rest = buf[n * self.width:]
        if n:
            self.on_samples(self, buf[:n * self.width], n, t)


FILE_FIELDS = ("trial", "subject", "task", "date", "trialno")
RESERVED = {"imu", "imu_filled", "imu_corrected", "events", "session", "summary", "emg", "spine_cal", "participant",
            "session_info", "session_record", "jig_alignment", "jig_calibration"}
SAFE = set("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-.")


def file_base(pattern, fields):
    """The trial's EMG file name (no extension) from the pattern, e.g. '{trial}_emg' -> sub01_walking_trial01_emg.
    Fields: {trial} (folder name), {subject}, {task}, {date}, {trialno} (two digits). ValueError if unusable."""
    p = str(pattern or "").strip() or "emg"
    try:
        base = p.format(**{k: str(fields.get(k, "")) for k in FILE_FIELDS})
    except (KeyError, IndexError, ValueError):
        raise ValueError("EMG file name: use only {trial}, {subject}, {task}, {date}, {trialno} in braces") from None
    if not base or len(base) > 100 or any(ch not in SAFE for ch in base) or base.startswith("."):
        raise ValueError("EMG file name: letters, digits, _ - . only (no spaces or folders), at most 100 characters")
    if base.lower() in RESERVED - {"emg"} or base.lower().endswith(".csv"):
        raise ValueError(f"EMG file name '{base}' would clash with the trial's other files")
    return base


class TrialWriter:
    """The open files of one trial: <base>.csv (EMG), <base>_aux.csv, <base>_timing.csv (the last two optional)."""

    def __init__(self, folder, sensors, names, endian="<", base="emg", save_aux=True, save_timing=True,
                 columns="active"):
        self.dir = folder
        self.endian = endian
        act = [s for s in sensors if s.get("active") and s.get("paired")]
        self.aux_slots = [s["slot"] for s in act] or list(range(1, SLOTS + 1))
        # EMG columns: the active sensors' slots, or all 16. A sensor with more than one EMG channel (Quattro, Duo)
        # is spread over other slots (guide 6.1.3), so then all 16 are kept.
        multi = any(_f(s.get("emg_channels"), 1) > 1 for s in act)
        self.emg_slots = ([s["slot"] for s in act] if columns == "active" and act and not multi
                          else list(range(1, EMG_CH + 1)))
        self.emg_idx = [k - 1 for k in self.emg_slots]
        lab = lambda slot: names.get(str(slot)) or f"S{slot}"   # noqa: E731
        self.files = {"emg": base + ".csv", "aux": base + "_aux.csv" if save_aux else None,
                      "timing": base + "_timing.csv" if save_timing else None}
        self.fe = open(os.path.join(folder, self.files["emg"]), "w", newline="", buffering=1 << 20)
        self.we = csv.writer(self.fe)
        self.we.writerow(["sample", "t_s"] + [f"{lab(k)}_emg" for k in self.emg_slots])
        self.fa = self.wa = self.ft = self.wt = None
        if save_aux:
            self.fa = open(os.path.join(folder, self.files["aux"]), "w", newline="", buffering=1 << 18)
            self.wa = csv.writer(self.fa)
            self.wa.writerow(["sample", "t_s"] + [f"{lab(s)}_aux{j}" for s in self.aux_slots for j in range(1, AUX_PER_SENSOR + 1)])
        if save_timing:
            self.ft = open(os.path.join(folder, self.files["timing"]), "w", newline="")
            self.wt = csv.writer(self.ft)
            self.wt.writerow(["port", "pc_time_s", "samples"])
        self.aux_idx = [(s - 1) * AUX_PER_SENSOR + j for s in self.aux_slots for j in range(AUX_PER_SENSOR)]
        self.n = {"emg": 0, "aux": 0}
        self.first = {"emg": None, "aux": None}
        self.t0_latest = {"emg": None, "aux": None}
        self.fs = {"emg": None, "aux": None}
        self.arrivals = {"emg": [], "aux": []}           # (PC time, samples so far) per data block
        self.k0 = {"emg": 0, "aux": 0}                   # stream sample index of the file's sample 0
        self.closed = False
        self.lock = threading.Lock()

    def write(self, port, raw, n, t):
        vals = struct.unpack(f"{self.endian}{n * port.nch}f", raw)
        with self.lock:
            if self.closed:
                return
            k0 = self.n[port.name]
            fs = self.fs[port.name]
            if port.name == "emg":
                w, idx = self.we, self.emg_idx
            else:
                w, idx = self.wa, self.aux_idx
            if w is not None:                            # AUX not saved: still counted (sync window, rates)
                for i in range(n):
                    row = vals[i * port.nch:(i + 1) * port.nch]
                    k = k0 + i
                    ts = f"{k / fs:.6f}" if fs else ""
                    w.writerow([k, ts] + [repr(row[j]) for j in idx])
            self.n[port.name] = k0 + n
            if self.wt is not None:
                self.wt.writerow([port.name, f"{t:.6f}", k0 + n])
            self.arrivals[port.name].append((t, k0 + n))
            if self.first[port.name] is None:
                self.first[port.name] = t
            if fs:
                late = t - (k0 + n - 1) / fs
                cur = self.t0_latest[port.name]
                self.t0_latest[port.name] = late if cur is None else min(cur, late)

    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            for f in (self.fe, self.fa, self.ft):
                if f is None:
                    continue
                try:
                    f.close()
                except OSError:
                    pass


DEFAULT_TCU = r"C:\Program Files (x86)\Delsys, Inc\EMGworks\SensorBaseControl.exe"
# Avanti (sensor type O) modes offered in the Settings drawer: MAN-025-3-5 table 7.1 (its descriptions; the rates
# shown in the GUI are not taken from here: after a change it shows what the utility reports, SENSOR n CHANNEL k
# RATE?). Modes that take two sensor slots (84, 86-95) are left out. Other modes / sensor types: type the number.
AVANTI_MODES = [
    (0, "EMG + accelerometer ±2 g"), (1, "EMG + accelerometer ±4 g"), (2, "EMG + accelerometer ±8 g"),
    (3, "EMG + accelerometer ±16 g"), (4, "EMG + gyroscope ±250 dps"), (5, "EMG + gyroscope ±500 dps"),
    (6, "EMG + gyroscope ±1000 dps"), (7, "EMG + gyroscope ±2000 dps"), (39, "EMG + orientation"),
    (40, "EMG only (2148 Hz)"), (42, "EMG (1926 Hz) + accelerometer 74 Hz ±2 g"),
    (66, "EMG (1778 Hz) + orientation 74 Hz, 16 bit"), (67, "EMG (1482 Hz) + orientation 74 Hz, 32 bit"),
]
EMG_ONLY_MODE = 40   # Avanti "EMG (2148Hz)" (table 7.1): 1 channel, no AUX (lab sensor: AUXCHANNELCOUNT 0) = "IMU off"
RESYNC_CMD, RESYNC_S = "RESYNC?", 6.0                # see Trigno._resync
RATE_MODES = ("fixed", "native")   # BACKWARDS COMPATIBILITY ON + UPSAMPLE ON (2000 / 148.148 Hz) / OFF (sensors' rate)
WATCH_S = 3.0                                            # between trials: re-read which sensors are paired / active
GREET_S = 4.0                                            # connect -> the version line (TCU 3.5.9: 0.03 s)
TCU_WAIT_S = 45.0                                        # launch -> command port answering (lab PC: 7.6 s)
LOCAL_HOSTS = ("127.0.0.1", "localhost", "::1")


def emgworks_running():
    """True when EMGworks (EW4App.exe) runs on this PC (Windows only; None when unknown)."""
    if os.name != "nt":
        return None
    try:
        out = subprocess.run(["tasklist", "/FI", "IMAGENAME eq EW4App.exe", "/NH"], capture_output=True, text=True,
                             timeout=5, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    return "ew4app.exe" in out.lower()


class Trigno:
    """The Trigno SDK server: connect, read the sensors, START / STOP with each trial, write the trial's EMG files."""

    def __init__(self, log, cfg=None, ports=(CMD_PORT, EMG_PORT, AUX_PORT)):
        self.log = log                                   # log(level, text, source)
        self.cfg = {"enabled": False, "host": "127.0.0.1", "require": False, "names": {},
                    "file_name": "emg", "save_aux": True, "save_timing": True, "columns": "active",
                    "tcu_auto": True, "tcu_path": DEFAULT_TCU, "rate_mode": "fixed", "modes": {},
                    "exclude": []}                       # slots paired on the base that this lab does not use
        self.cfg.update(cfg or {})
        self.ports = tuple(ports)
        self.lock = threading.RLock()
        self.cmd = None
        self.cmd_buf = b""
        self.cmd_late = 0                                # commands that timed out: their answers may still arrive
        self.connected = False
        self.error = ""
        self.version = ""
        self.base = {}
        self.sensors = []
        self.rates = {}
        self.streaming = False                           # a trial's files are being written
        self.running = False                             # the base is streaming (a trial, or the live view)
        self.monitor = False                             # live view: keep streaming between trials
        self.stream = None                               # {t_start_sent, t_start_ack, total, t0_latest}
        self.slock = threading.Lock()                    # samples vs. attaching / detaching a trial's writer
        self.take = None
        self.stop_trigger = False
        self.writer = None
        self.lv = collections.deque(maxlen=LIVE_BINS)    # live view: (seq, [[min, max, sum of squares] per slot])
        self.lv_seq = 0
        self.lv_slots = []
        self.lv_acc = None
        self.data = {"emg": Port("emg", EMG_CH, self._on_samples), "aux": Port("aux", AUX_CH, self._on_samples)}
        self.live = {"emg": 0, "aux": 0, "t": 0.0}       # samples seen since connect (live rate in the GUI)
        self.rate_hist = []
        self.busy = False
        self.tcu_proc = None                             # the TCU this program started (left running on exit)
        self.conn_lock = threading.Lock()
        self.busy_text = ""
        self.sensors_t = None                            # PC time the sensor states were last read
        self.watch_gen = 0
        self.tcu_hung = False                            # the utility accepted the connection but sent nothing

    # ---------------- command port ----------------
    def _send(self, text, timeout=5.0):
        """One command; returns the reply text (stripped). A STOPPED line from a stop trigger is noted and skipped."""
        with self.lock:
            if not self.cmd:
                raise RuntimeError("not connected to the Trigno SDK")
            if self.cmd_late:
                self._resync()
            self.cmd.sendall(text.encode("ascii") + b"\r\n\r\n")
            try:
                return self._read_reply(time.time() + timeout)
            except TimeoutError:
                self.cmd_late += 1                       # its answer may still come: skipped before the next command
                raise RuntimeError(f"Trigno SDK did not answer '{text}'") from None

    def _read_reply(self, end):
        """The next reply line on the command connection (TimeoutError after `end`); a STOPPED line from a stop
        trigger is noted and skipped."""
        while True:
            while b"\r\n\r\n" in self.cmd_buf:
                msg, self.cmd_buf = self.cmd_buf.split(b"\r\n\r\n", 1)
                s = msg.decode("ascii", "replace").strip()
                if s == "STOPPED":
                    self.stop_trigger = True
                    continue
                if s:
                    return s
            left = end - time.time()
            if left <= 0:
                raise TimeoutError
            self.cmd.settimeout(left)
            try:
                chunk = self.cmd.recv(4096)
            except socket.timeout:
                raise TimeoutError from None
            if not chunk:
                raise RuntimeError("Trigno SDK closed the connection")
            self.cmd_buf += chunk

    def _resync(self):
        """After a command that was not answered in time: the protocol has no ids, replies are matched by order, so a
        late answer would be read as the next command's (seen as "START answered 'NO'": the NO of an earlier
        SENSOR n PAIRED? / ACTIVE?). Send a marker the server answers with INVALID COMMAND (guide 6.4) and drop
        every reply before that answer. No marker answer: the connection is closed (Connect opens a clean one)."""
        self.cmd.sendall(RESYNC_CMD.encode("ascii") + b"\r\n\r\n")
        end, skipped = time.time() + RESYNC_S, []
        try:
            while True:
                r = self._read_reply(end)
                if r.upper() == "INVALID COMMAND":
                    break
                skipped.append(r)
        except TimeoutError:
            self.error = "the Trigno SDK stopped answering commands in step: connect again (Settings → Delsys EMG)"
            self.log("error", self.error, "emg")
            self.disconnect(keep_error=True)
            raise RuntimeError(self.error) from None
        self.cmd_late = 0
        self.log("warn", "Trigno SDK: an earlier command was answered late"
                 + (f"; dropped {len(skipped)} late answer(s): {', '.join(repr(x) for x in skipped[:4])}" if skipped
                    else " or not at all") + ". Commands and answers are in step again.", "emg")

    def query(self, text, timeout=5.0):
        try:
            return self._send(text, timeout)
        except RuntimeError:
            raise
        except OSError as e:
            raise RuntimeError(f"Trigno SDK: {e}") from None

    def connect(self, if_needed=False, restart=False):
        """Open the command and both data ports, set the documented fixed rates, read the base and the sensors.
        One connect at a time (Connect button, the start-up connect, a trial's Start); if_needed: keep a connection.
        restart: close the Trigno Control Utility on this PC and start it again first (it stopped answering)."""
        with self.conn_lock:
            if if_needed and self.connected:
                return self.snapshot()
            self.busy = True
            try:
                self._connect(restart)
            finally:
                self.busy = False
                self.busy_text = ""
            return self.snapshot()

    def _connect(self, restart=False):
        if self.running and self.cmd:                    # live view on: stop the stream before reconnecting
            self.monitor = False
            self._end_stream()
        self.disconnect()
        host = self.cfg.get("host") or "127.0.0.1"
        local = host.lower() in LOCAL_HOSTS
        self.tcu_hung = False
        if restart:
            if not local:
                self.error = f"the Trigno Control Utility runs on {host}: restart it there"
                raise RuntimeError(self.error)
            self._kill_tcu()
            c = self._start_tcu(host)
        else:
            try:
                c = socket.create_connection((host, self.ports[0]), timeout=3.0)
            except OSError as e:
                if not (self.cfg.get("tcu_auto") and local):
                    self.error = (f"no Trigno SDK at {host}:{self.ports[0]} ({e.strerror or e}): start the Trigno "
                                  f"Control Utility" + ("" if local else f" on {host}"))
                    raise RuntimeError(self.error) from None
                c = self._start_tcu(host)
        greet = self._greeting(c)
        if not greet and not restart and local and self.cfg.get("tcu_auto"):
            # seen on the lab PC (2026-12-04): the utility's window is open and port 50040 accepts the connection,
            # but no version line comes and no command is answered until the utility is started again
            self.log("warn", "the Trigno Control Utility is open but does not answer: starting it again", "emg")
            self._close(c)
            self._kill_tcu()
            c = self._start_tcu(host)
            greet = self._greeting(c)
        if not greet:
            self._close(c)
            self.tcu_hung = True
            self.error = (f"the Trigno Control Utility at {host} is open but does not answer (no version line on port "
                          f"{self.ports[0]} within {GREET_S:.0f} s): "
                          + ("restart it (Settings → Delsys EMG → Restart utility)" if local else "restart it there"))
            raise RuntimeError(self.error)
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        head, _, rest = greet.partition(b"\r\n")
        with self.lock:
            self.cmd, self.cmd_buf, self.cmd_late = c, rest.lstrip(b"\r\n"), 0
        self.version = head.decode("ascii", "replace").strip()
        try:
            t_ports = time.time()
            for name in ("emg", "aux"):
                p = self.data[name]
                p.sock = socket.create_connection((host, self.ports[1 if name == "emg" else 2]), timeout=3.0)
                p.sock.settimeout(0.5)
                threading.Thread(target=self._reader, args=(p, p.sock), daemon=True, name=f"trigno-{name}").start()
            self.connected = True
            self.error = ""
            time.sleep(0.3)
            if self.live["t"] >= t_ports:
                # data before any START of this connection: an earlier session left the base streaming (a START
                # whose answer was lost, a closed program). Settings are refused and START is not answered while it
                # streams, so stop it first.
                self.log("warn", "the base was still streaming from an earlier session: stopping it", "emg")
                self.query("MASTER")
                self.query("STOP", timeout=10.0)
            self.read_setup()
        except Exception as e:  # noqa: BLE001
            self.error = str(e)
            self.disconnect(keep_error=True)
            raise RuntimeError(self.error) from None
        self.watch_gen += 1
        threading.Thread(target=self._watch, args=(self.watch_gen,), daemon=True, name="trigno-watch").start()
        n = sum(1 for s in self.sensors if s["paired"] and s["active"])
        self.log("ok", f"Trigno SDK {self.version or '?'} at {host}: {n} sensor(s) active, EMG {self.rates.get('emg_hz')} Hz, "
                       f"AUX {self.rates.get('aux_hz')} Hz", "emg")

    def _greeting(self, c):
        """The version line the server sends on connect (guide 6.3.1); b"" when none comes within GREET_S."""
        greet, end = b"", time.time() + GREET_S
        try:
            while b"\r\n" not in greet and time.time() < end:
                c.settimeout(max(0.05, end - time.time()))
                chunk = c.recv(1024)
                if not chunk:
                    break
                greet += chunk
        except OSError:
            pass
        return greet if greet.strip() else b""

    @staticmethod
    def _close(c):
        try:
            c.close()
        except OSError:
            pass

    def _kill_tcu(self):
        """Close the Trigno Control Utility of this PC (by the file name of tcu_path) and wait for its port to close."""
        exe = os.path.basename(self.cfg.get("tcu_path") or DEFAULT_TCU)
        self.log("warn", f"closing the Trigno Control Utility ({exe})", "emg")
        self.busy_text = "Restarting the Trigno Control Utility…"
        if os.name == "nt":
            try:
                subprocess.run(["taskkill", "/F", "/IM", exe], capture_output=True, timeout=15,
                               creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            except (OSError, subprocess.SubprocessError) as e:
                self.log("warn", f"could not close {exe}: {e}", "emg")
        end = time.time() + 10.0
        while time.time() < end:                         # until nothing listens on the command port any more
            try:
                socket.create_connection(("127.0.0.1", self.ports[0]), timeout=0.5).close()
            except OSError:
                return
            time.sleep(0.25)
        self.error = f"could not close the Trigno Control Utility ({exe}): close its window and press Connect"
        raise RuntimeError(self.error)

    def _spawn_tcu(self, path):
        """Start the Trigno Control Utility, detached so that it outlives this program."""
        flags = getattr(subprocess, "DETACHED_PROCESS", 0) | getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
        return subprocess.Popen([path], cwd=os.path.dirname(path) or None, creationflags=flags,
                                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                close_fds=True)

    def _start_tcu(self, host):
        """Nothing answers on this PC: start the TCU (setting tcu_path) and wait for its command port."""
        path = self.cfg.get("tcu_path") or DEFAULT_TCU
        if not os.path.isfile(path):
            self.error = (f"no Trigno SDK at {host}:{self.ports[0]} and the Trigno Control Utility is not at {path}: "
                          f"set its path in Settings → Delsys EMG")
            raise RuntimeError(self.error)
        if emgworks_running():
            self.log("warn", "EMGworks is running: close it if the base does not answer (both use the base station)",
                     "emg")
        self.log("info", f"starting the Trigno Control Utility ({os.path.basename(path)}) …", "emg")
        self.busy_text = "Starting the Trigno Control Utility…"
        try:
            self.tcu_proc = self._spawn_tcu(path)
        except OSError as e:
            self.error = f"could not start the Trigno Control Utility ({e.strerror or e})"
            raise RuntimeError(self.error) from None
        t0 = time.time()
        while time.time() - t0 < TCU_WAIT_S:
            try:
                c = socket.create_connection((host, self.ports[0]), timeout=1.0)
            except OSError:
                time.sleep(0.25)
                continue
            self.log("ok", f"Trigno Control Utility answered {time.time() - t0:.1f} s after start", "emg")
            return c
        self.error = (f"started the Trigno Control Utility but nothing answered on {host}:{self.ports[0]} within "
                      f"{TCU_WAIT_S:.0f} s: check its window (base connected?)")
        raise RuntimeError(self.error)

    def read_setup(self):
        """Master, little-endian, the port rates of the settings (rate_mode), each sensor's mode of the settings
        (modes), then the base and each sensor slot (Appendix I queries) with its channels' native rates."""
        # MASTER (6.3.29): only the master connection may START (TCU 3.5.9 answers others "CONNECTION NOT MASTER")
        bc = "OFF" if self.cfg.get("rate_mode") == "native" else "ON"
        for c in ("MASTER", "ENDIAN LITTLE", f"BACKWARDS COMPATIBILITY {bc}", "UPSAMPLE ON"):
            r = self.query(c)
            if r != "OK" and not (c == "MASTER" and r.upper() == "NEW MASTER"):   # TCU 3.5.9 answers MASTER so
                self.log("warn", f"Trigno SDK: '{c}' answered '{r}'", "emg")
        for k, m in sorted((self.cfg.get("modes") or {}).items(), key=lambda x: int(x[0])):
            if int(k) in self._excluded() or not self.query(f"SENSOR {k} PAIRED?").upper().startswith("YES"):
                continue
            if self.query(f"SENSOR {k} MODE?").strip() != str(m):
                r = self.query(f"SENSOR {k} SETMODE {m}", timeout=10.0)
                self.log("info" if r.upper().startswith("SENSOR") else "warn", f"EMG sensor {k}: mode {m} ({r})", "emg")
        fi = _f(self.query("FRAME INTERVAL?"))
        me, ma = _f(self.query("MAX SAMPLES EMG?")), _f(self.query("MAX SAMPLES AUX?"))
        bc, up = self.query("BACKWARDS COMPATIBILITY?"), self.query("UPSAMPLING?")
        native = {"emg_hz": round(me / fi, 3) if fi and me else None, "aux_hz": round(ma / fi, 3) if fi and ma else None}
        if bc.upper().startswith("YES") and up.upper().endswith(" ON"):
            # Guide 6.1.2: with backwards compatibility and upsampling on, port 50043 carries 2000 Hz and port 50044
            # 148.148 Hz whatever the sensors' native rates. MAX SAMPLES / FRAME INTERVAL gives the native rate
            # (26 / 0.0135 = 1925.9 Hz for the lab's sensor, 0 with no sensor paired), not the port's: measured on
            # TCU 3.5.9 the port delivered 2000.0 Hz on the PC clock (tools/emg_hwcheck.py, 2026-12-04).
            emg_hz, aux_hz, src = 2000.0, 148.148, "guide table 6.1.2 (backwards compatibility on, upsampling on)"
        else:                                            # guide 6.1.2: resampled to the fastest native rate on the port
            emg_hz, aux_hz, src = native["emg_hz"], native["aux_hz"], "MAX SAMPLES / FRAME INTERVAL"
        self.rates = {"frame_interval_s": fi, "max_samples_emg": me, "max_samples_aux": ma, "native": native,
                      "emg_hz": emg_hz, "aux_hz": aux_hz, "rate_source": src,
                      "backwards_compatibility": bc, "upsampling": up, "endianness": self.query("ENDIANNESS?")}
        self.base = {"serial": self.query("BASE SERIAL?"), "firmware": self.query("BASE FIRMWARE?"),
                     "trigger": self.query("TRIGGER?")}
        out = []
        for n in range(1, SLOTS + 1):
            s = self._slot_state(n)
            if s["paired"]:
                s.update(self._sensor_details(n))
            out.append(s)
        self.sensors = out
        self.sensors_t = time.time()

    def _excluded(self):
        return {int(x) for x in self.cfg.get("exclude") or []}

    def _slot_state(self, n):
        """Paired / active of one slot as the app uses it. An excluded slot (settings "exclude": a pairing left on
        the base for a sensor the lab does not have or use) counts as not paired everywhere: it is not expected, not
        shown as a problem, not counted, not written. What the base says about it is kept in "base_active"."""
        paired = self.query(f"SENSOR {n} PAIRED?").upper().startswith("YES")
        active = paired and self.query(f"SENSOR {n} ACTIVE?").upper().startswith("YES")
        if paired and n in self._excluded():
            return {"slot": n, "paired": False, "active": False, "excluded": True, "base_active": active}
        return {"slot": n, "paired": paired, "active": active}

    def set_exclude(self, slot, on):
        """Exclude a paired slot from the app (or include it again). Between trials; the list of sensors is read
        again so that a trial or the live view started next uses it."""
        slot = int(slot)
        if not 1 <= slot <= SLOTS:
            raise ValueError("sensor slot 1-16")
        if self.streaming or self.take:
            raise RuntimeError("stop the recording first")
        ex = self._excluded()
        (ex.add if on else ex.discard)(slot)
        self.cfg["exclude"] = sorted(ex)
        if self.connected and not self.running:
            self.read_setup()                            # the port rates follow the sensors in use
        else:                                            # not connected: only the saved list changes
            self.sensors = [({"slot": x["slot"], "paired": False, "active": False, "excluded": True,
                              "base_active": bool(x.get("active"))} if x["slot"] == slot and on and x.get("paired")
                             else x) for x in self.sensors]
        self.log("info", f"EMG sensor {slot}: " + ("excluded (not expected, not recorded)" if on else "included again"),
                 "emg")
        return self.snapshot()

    def _sensor_details(self, n):
        """Type, mode, channel counts and each channel's native rate / units (SENSOR n CHANNEL k RATE? / UNITS?)."""
        d = {"type": self.query(f"SENSOR {n} TYPE?"), "mode": self.query(f"SENSOR {n} MODE?"),
             "start_index": self.query(f"SENSOR {n} STARTINDEX?"),
             "emg_channels": self.query(f"SENSOR {n} EMGCHANNELCOUNT?"),
             "aux_channels": self.query(f"SENSOR {n} AUXCHANNELCOUNT?")}
        nch = _f(self.query(f"SENSOR {n} CHANNELCOUNT?"))
        ch = []
        for k in range(1, min(int(nch or 0), 16) + 1):
            r = _f(self.query(f"SENSOR {n} CHANNEL {k} RATE?"))
            ch.append({"rate_hz": round(r, 3) if r else None, "units": self.query(f"SENSOR {n} CHANNEL {k} UNITS?")})
        d["channels"] = ch
        return d

    def set_imu(self, slot, on):
        """IMU on / off for an Avanti sensor: off = EMG-only mode 40 (its last mode is kept); on = that mode again
        (mode 0, EMG + accelerometer ±2 g, if none was kept)."""
        slot = int(slot)
        s = next((x for x in self.sensors if x["slot"] == slot), None)
        if not s or not s.get("paired"):
            raise RuntimeError(f"sensor {slot} is not paired")
        cur = int(_f(s.get("mode"), 0) or 0)
        prev = self.cfg.setdefault("imu_prev", {})
        if on:
            return self.set_mode(slot, prev.get(str(slot), 0) if cur == EMG_ONLY_MODE else cur)
        if cur != EMG_ONLY_MODE:
            prev[str(slot)] = cur
        return self.set_mode(slot, EMG_ONLY_MODE)

    def set_mode(self, slot, mode):
        """SENSOR n SETMODE m (between trials), kept in the settings so that Connect sets it again."""
        slot, mode = int(slot), int(mode)
        if not 1 <= slot <= SLOTS or not 0 <= mode <= 255:
            raise ValueError("sensor slot 1-16, mode 0-255")
        if self.running or self.streaming:
            raise RuntimeError("stop the live view / recording first")
        r = self.query(f"SENSOR {slot} SETMODE {mode}", timeout=10.0)   # TCU 3.5.9: "SENSOR 1 SET TO MODE 40", 0.6 s
        if not r.upper().startswith(f"SENSOR {slot} SET TO MODE"):
            raise RuntimeError(f"Trigno SDK: SETMODE answered '{r}'")
        self.cfg.setdefault("modes", {})[str(slot)] = mode
        self.read_setup()                                # rates on the port change with the fastest sensor
        s = next((x for x in self.sensors if x["slot"] == slot), {})
        rates = ", ".join(f"{c['rate_hz']:g} Hz {c['units']}" for c in s.get("channels") or [] if c.get("rate_hz"))
        self.log("ok", f"EMG sensor {slot}: mode {mode}" + (f" ({rates})" if rates else ""), "emg")
        return self.snapshot()

    def _watch(self, gen):
        """While connected and the base is not streaming: every WATCH_S, ask which sensors are paired and active
        (sensor switched on / off, out of range, paired in the utility) and notice a closed utility."""
        while self.watch_gen == gen:
            time.sleep(WATCH_S)
            if self.watch_gen != gen or not self.connected:
                return
            if self.running or self.streaming or self.busy:
                continue
            try:
                self.refresh_sensors()
            except RuntimeError as e:
                if self.watch_gen != gen or self.running or self.busy:
                    continue
                self.error = f"lost the Trigno SDK ({e}): is the Trigno Control Utility still open?"
                self.log("warn", self.error, "emg")
                self.disconnect(keep_error=True)
                return

    def refresh_sensors(self):
        """Paired / active of every slot (the rest of each sensor's details only when it is new or changed)."""
        old = {x["slot"]: x for x in self.sensors}
        out = []
        for n in range(1, SLOTS + 1):
            if self.running or self.busy:
                return                                   # a trial or a connect took over: leave the list as it was
            s = self._slot_state(n)
            if s["paired"]:
                o = old.get(n) or {}
                if o.get("paired") and o.get("type") is not None:
                    s.update({k: o.get(k) for k in ("type", "mode", "start_index", "emg_channels", "aux_channels",
                                                     "channels")})
                else:
                    s.update(self._sensor_details(n))
            out.append(s)
        for s in out:
            o = old.get(s["slot"]) or {}
            if s["paired"] and (bool(o.get("active")) != s["active"] or not o.get("paired")):
                self.log("info" if s["active"] else "warn",
                         f"EMG sensor {s['slot']}: " + ("active" if s["active"] else "paired, not active"), "emg")
        self.sensors = out
        self.sensors_t = time.time()

    def disconnect(self, keep_error=False):
        with self.lock:
            socks = [self.cmd] + [p.sock for p in self.data.values()]
            self.cmd = None
            for p in self.data.values():
                p.sock = None
            self.connected = self.streaming = self.running = self.monitor = False
            self.watch_gen += 1
            if not keep_error:
                self.error = ""
        for s in socks:
            if s:
                try:
                    s.close()
                except OSError:
                    pass

    # ---------------- data ports ----------------
    def _reader(self, port, sock):
        while port.sock is sock:
            try:
                data = sock.recv(1 << 16)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            port.feed(data, time.time())
        if port.sock is sock and self.connected:
            self.error = f"Trigno SDK closed the {port.name.upper()} data port: is the Trigno Control Utility still open?"
            self.log("warn", self.error, "emg")
            self.connected = False

    def _on_samples(self, port, raw, n, t):
        self.live[port.name] += n
        self.live["t"] = t
        with self.slock:
            st = self.stream
            if st is not None:                           # stream sample count and the latest possible sample-0 time
                st["total"][port.name] += n
                fs = self.rates.get(port.name + "_hz")
                if fs:
                    late = t - (st["total"][port.name] - 1) / fs
                    cur = st["t0_latest"][port.name]
                    st["t0_latest"][port.name] = late if cur is None else min(cur, late)
            if port.name == "emg" and self.lv_slots:
                self._bin(raw, n)
            w = self.writer
            if w is not None and self.streaming:
                w.write(port, raw, n, t)

    def _bin(self, raw, n):
        """Live view: min / max / sum of squares of every LIVE_BIN samples of each live slot."""
        vals = struct.unpack(f"<{n * EMG_CH}f", raw)
        idx = [k - 1 for k in self.lv_slots]
        acc = self.lv_acc
        for i in range(n):
            base = i * EMG_CH
            for a, j in zip(acc[1], idx):
                v = vals[base + j]
                if v < a[0]:
                    a[0] = v
                if v > a[1]:
                    a[1] = v
                a[2] += v * v
            acc[0] += 1
            if acc[0] == LIVE_BIN:
                self.lv_seq += 1
                self.lv.append((self.lv_seq, [[round(a[0], 9), round(a[1], 9), round(a[2], 15)] for a in acc[1]]))
                acc[0] = 0
                acc[1] = [[float("inf"), float("-inf"), 0.0] for _ in idx]

    def live_since(self, cur, limit=1200):
        """New live-view bins after seq cur: (new cur, bins [[seq, [[min, max, ss], ...]], ...]). A cursor from an
        earlier stream (larger than the newest seq) starts again at the newest ~30 s."""
        with self.slock:
            if not self.lv:
                return min(cur, self.lv_seq), []
            first, last = self.lv[0][0], self.lv[-1][0]
            if cur > last or cur < first - 1:
                cur = max(first - 1, last - limit)
            out = [list(b) for b in self.lv if b[0] > cur][:limit]
        return (out[-1][0] if out else cur), out

    def live_meta(self):
        names = self.cfg.get("names") or {}
        return {"slots": list(self.lv_slots), "labels": [names.get(str(k)) or f"S{k}" for k in self.lv_slots],
                "bin_s": LIVE_BIN / (self.rates.get("emg_hz") or 2000.0), "seq": self.lv_seq,
                "running": self.running, "monitor": self.monitor}

    # ---------------- stream ----------------
    def _begin_stream(self):
        """START the base. Returns {t_start_sent, t_start_ack, reply}; RuntimeError when it is refused."""
        act = [x["slot"] for x in self.sensors if x.get("paired") and x.get("active")]
        with self.slock:
            for p in self.data.values():
                p.realign()                              # a new stream starts on a whole sample
            self.stream = {"t_start_sent": time.time(), "t_start_ack": None, "total": {"emg": 0, "aux": 0},
                           "t0_latest": {"emg": None, "aux": None}}
            self.lv.clear()
            self.lv_slots = act[:8]                      # the live view shows up to 8 sensors
            self.lv_acc = [0, [[float("inf"), float("-inf"), 0.0] for _ in self.lv_slots]]
        self.stop_trigger = False
        self.running = True
        st = self.stream
        try:
            r = self.query("START", timeout=10.0)        # TCU 3.5.9: answered 1.5-2.7 s later, data follows
            if r.upper() == "CONNECTION NOT MASTER":     # another client took master (6.3.29): take it back once
                self.log("warn", "Trigno SDK: another program was master; taking it back", "emg")
                self.query("MASTER")
                st["t_start_sent"] = time.time()
                r = self.query("START", timeout=10.0)
        except RuntimeError as e:
            self._start_failed()
            if "did not answer" in str(e):
                raise RuntimeError(f"{e} within 10 s (the Trigno Control Utility is busy or stopped answering: "
                                   "if Connect fails too, use Restart utility in Settings → Delsys EMG)") from None
            raise
        st["t_start_ack"], st["reply"] = time.time(), r
        if r != "OK":
            self._start_failed()
            raise RuntimeError(f"Trigno SDK answered '{r}' to START (the Trigno Control Utility refused to stream: "
                               "check the base and the sensors there)")
        return st

    def _start_failed(self):
        """A START that failed here may still have started the base (answer late or lost): never leave it streaming
        unseen, where it refuses settings and does not answer the next START."""
        self.running = False
        try:
            if self.cmd:
                self.query("STOP", timeout=10.0)
        except (RuntimeError, OSError):
            pass

    def _end_stream(self):
        res = {"t_stop_sent": time.time(), "t_stop_ack": None, "reply": None}
        try:
            res["reply"] = self.query("STOP", timeout=10.0)
            res["t_stop_ack"] = time.time()
        except RuntimeError as e:
            res["error"] = str(e)
        self.running = False
        return res

    def preview(self, on):
        """Live view between trials: keep the base streaming (nothing is written until a trial starts; a trial then
        starts without the 1.5-2.7 s START answer)."""
        if on:
            if self.take:
                self.monitor = True
                return self.live_meta()
            if not self.connected:
                self.connect()
            if not self.running:
                self.read_setup()
                try:
                    self._begin_stream()
                except RuntimeError as e:
                    raise RuntimeError(f"live view did not start: {e}") from None
            self.monitor = True
        else:
            self.monitor = False
            if self.running and not self.take:
                self._end_stream()
        return self.live_meta()

    def pausing_live(self, fn):
        """Run a setup change (sensor mode, EMG rate) between trials: the live view's stream is stopped for it and
        started again after it (configuration commands are refused while data streams, guide 6.4)."""
        if self.streaming or self.take:
            raise RuntimeError("stop the recording first")
        was = self.monitor and self.running
        if was:
            self.preview(False)
        try:
            return fn()
        finally:
            if was:
                try:
                    self.preview(True)
                except RuntimeError as e:
                    self.log("warn", str(e), "emg")

    def live_rates(self):
        """Samples per second over the last ~2 s of snapshots (the GUI polls about every 0.5 s)."""
        now = time.time()
        self.rate_hist.append((now, self.live["emg"], self.live["aux"]))
        self.rate_hist = [x for x in self.rate_hist if now - x[0] <= 2.5]
        a, b = self.rate_hist[0], self.rate_hist[-1]
        dt = b[0] - a[0]
        if dt < 0.8 or now - self.live["t"] > 1.0:
            return {"emg_hz": 0.0 if now - self.live["t"] > 1.0 else None, "aux_hz": None}
        return {"emg_hz": round((b[1] - a[1]) / dt, 1), "aux_hz": round((b[2] - a[2]) / dt, 1)}

    # ---------------- trials ----------------
    def start(self, folder, fields=None):
        """Open the files and START (or join the live view's stream); returns once the first EMG data was written.
        fields: trial / subject / task / date / trialno for the file-name pattern. RuntimeError on failure."""
        try:
            base = file_base(self.cfg.get("file_name"), fields or {"trial": os.path.basename(folder)})
        except ValueError as e:
            raise RuntimeError(f"EMG did not start: {e}") from None
        self.connect(if_needed=True)                     # waits for a connect already under way
        joined = self.running                            # live view on: the stream goes on, the trial joins it
        if not joined:
            self.read_setup()                            # sensors may have been paired / switched since Connect
        w = TrialWriter(folder, self.sensors, self.cfg.get("names") or {}, base=base,
                        save_aux=self.cfg.get("save_aux", True), save_timing=self.cfg.get("save_timing", True),
                        columns=self.cfg.get("columns", "active"))
        w.fs = {"emg": self.rates.get("emg_hz"), "aux": self.rates.get("aux_hz")}
        if not joined:
            try:
                self._begin_stream()
            except RuntimeError as e:
                self._abort(w)
                raise RuntimeError(f"EMG did not start: {e}") from None
        with self.slock:                                 # between two data blocks: the file starts on whole samples
            w.k0 = dict(self.stream["total"])            # stream sample index of the file's sample 0, per port
            self.writer, self.streaming = w, True
        st = self.stream
        res = {"t_start_sent": st["t_start_sent"], "t_start_ack": st["t_start_ack"], "t_first_emg": None,
               "reply": st.get("reply"), "joined_live_stream": joined, "t_attach": time.time(), "k0": dict(w.k0)}
        end = time.time() + 3.0
        while w.first["emg"] is None and time.time() < end:  # 3 s after the answer
            time.sleep(0.002)
        if w.first["emg"] is None:
            if not self.monitor:
                self._end_stream()
            self._abort(w)
            raise RuntimeError("EMG did not start: no data from the Trigno SDK within 3 s of START (sensors on?)")
        res["t_first_emg"] = w.first["emg"]
        self.take = {"writer": w, "start": res, "folder": folder}
        return res

    def _abort(self, w):
        """START failed: close and remove this trial's EMG files (the trial goes on without EMG)."""
        with self.slock:
            self.streaming, self.writer = False, None
        w.close()
        for fn in (x for x in w.files.values() if x):
            try:
                os.remove(os.path.join(w.dir, fn))
            except OSError:
                pass

    def stop(self):
        """STOP (or, with the live view on, keep streaming), take the data still on the way, close the files, write
        emg.json."""
        tk = self.take
        if not tk:
            return None
        w = tk["writer"]
        if self.monitor:
            res = {"t_stop_sent": None, "t_stop_ack": None, "reply": None, "t_detach": time.time(),
                   "note": "live view on: the stream goes on, the file ends here"}
        else:
            res = self._end_stream()
            last, quiet = (self.data["emg"].bytes, self.data["aux"].bytes), time.time()
            while time.time() - quiet < 0.3 and time.time() - res["t_stop_sent"] < 3.0:
                time.sleep(0.02)
                now = (self.data["emg"].bytes, self.data["aux"].bytes)
                if now != last:
                    last, quiet = now, time.time()
        with self.slock:
            self.streaming, self.writer = False, None
            stream = self.stream
        self.take = None
        w.close()
        st = tk["start"]
        measured = {}
        for k in ("emg", "aux"):                         # sample rate on the PC clock, after the first second
            a = w.arrivals[k]
            if len(a) > 10:
                t1 = a[0][0] + 1.0
                b = [x for x in a if x[0] >= t1] or a
                if b[-1][0] > b[0][0]:
                    measured[k + "_hz"] = round((b[-1][1] - b[0][1]) / (b[-1][0] - b[0][0]), 3)
        win = {}
        for k in ("emg", "aux"):                         # file sample 0 = stream sample k0
            fs = w.fs[k]
            hi = [x for x in (w.t0_latest[k], (stream["t0_latest"][k] + w.k0[k] / fs)
                              if fs and stream["t0_latest"][k] is not None else None) if x is not None]
            lo = stream["t_start_sent"] + (w.k0[k] / fs if fs else 0.0)
            win[k] = [lo, min(hi) if hi else None]
        we = win["emg"]
        meta = {"source": "Trigno SDK (Trigno Control Utility), MAN-025-3-5", "host": self.cfg.get("host"),
                "sdk_version": self.version, "base": self.base, "rates": self.rates, "sensors": self.sensors,
                "names": self.cfg.get("names") or {}, "files": w.files, "emg_slots": w.emg_slots,
                "aux_slots": w.aux_slots if w.files["aux"] else [],
                "samples": dict(w.n), "measured_on_pc_clock": measured, "start": st, "stop": res,
                "stop_trigger": self.stop_trigger,
                "sync": {"clock": "PC time (s), as events.csv pc_time_s",
                         "emg_t0_window": we,
                         "emg_t0_window_ms": round(1000 * (we[1] - we[0]), 2) if we[1] is not None else None,
                         "emg_t0_latest_after_ack_ms": (round(1000 * (we[1] - st["t_start_ack"] - w.k0["emg"] / w.fs["emg"]), 2)
                                                        if we[1] is not None and st.get("t_start_ack") and w.fs["emg"] else None),
                         "aux_t0_window": win["aux"],
                         "file_start_in_stream": dict(w.k0),
                         "note": "EMG sample 0 of the file was taken inside emg_t0_window; t_s columns count from it. "
                                 "The SDK answers START only after the hardware started (guide 6.3), so the window "
                                 "is as wide as that answer took (1.5-2.7 s on TCU 3.5.9), also when the trial "
                                 "joined the live view's stream; use tools/emg_sync.py (tap) for the offset"}}
        with open(os.path.join(tk["folder"], "emg.json"), "w", encoding="utf-8") as f:
            json.dump(meta, f, indent=1)
        return {"res": res, "samples": dict(w.n), "sync": meta["sync"], "files": w.files}

    def abort(self):
        if self.take:
            try:
                self.stop()
            except Exception:  # noqa: BLE001
                pass

    # ---------------- settings / GUI ----------------
    def set_cfg(self, cfg):
        for k in ("enabled", "require"):
            if k in cfg:
                self.cfg[k] = bool(cfg[k])
        if "host" in cfg:
            h = str(cfg["host"]).strip()
            if not h or any(ch.isspace() for ch in h):
                raise ValueError("Trigno SDK host: an address like 127.0.0.1")
            self.cfg["host"] = h
        if "file_name" in cfg:
            fn = str(cfg["file_name"]).strip() or "emg"
            file_base(fn, {"trial": "sub01_task_trial01", "subject": "sub01", "task": "task", "date": "261204",
                           "trialno": "01"})         # ValueError when unusable
            self.cfg["file_name"] = fn
        if "tcu_path" in cfg:
            tp = str(cfg["tcu_path"]).strip().strip('"') or DEFAULT_TCU
            if not tp.lower().endswith(".exe") and os.name == "nt":
                raise ValueError("Trigno Control Utility: the path of SensorBaseControl.exe")
            self.cfg["tcu_path"] = tp
        for k in ("save_aux", "save_timing", "tcu_auto"):
            if k in cfg:
                self.cfg[k] = bool(cfg[k])
        if "rate_mode" in cfg:
            if cfg["rate_mode"] not in RATE_MODES:
                raise ValueError("EMG rate: 'fixed' or 'native'")
            self.cfg["rate_mode"] = cfg["rate_mode"]
        if isinstance(cfg.get("modes"), dict):
            self.cfg["modes"] = {str(int(k)): int(v) for k, v in cfg["modes"].items()
                                 if str(k).isdigit() and 1 <= int(k) <= SLOTS and str(v).isdigit() and 0 <= int(v) <= 255}
        if isinstance(cfg.get("imu_prev"), dict):
            self.cfg["imu_prev"] = {str(int(k)): int(v) for k, v in cfg["imu_prev"].items()
                                    if str(k).isdigit() and 1 <= int(k) <= SLOTS and str(v).isdigit()}
        if isinstance(cfg.get("exclude"), (list, tuple)):
            self.cfg["exclude"] = sorted({int(x) for x in cfg["exclude"] if str(x).isdigit() and 1 <= int(x) <= SLOTS})
        if "columns" in cfg:
            if cfg["columns"] not in ("active", "all"):
                raise ValueError("EMG columns: 'active' or 'all'")
            self.cfg["columns"] = cfg["columns"]
        if isinstance(cfg.get("names"), dict):
            self.cfg["names"] = {str(int(k)): str(v).strip()[:16] for k, v in cfg["names"].items()
                                 if str(k).isdigit() and 1 <= int(k) <= SLOTS and str(v).strip()}
        return self.cfg

    def snapshot(self):
        return {"cfg": self.cfg, "connected": self.connected, "error": self.error, "version": self.version,
                "base": self.base, "rates": self.rates, "sensors": self.sensors, "streaming": self.streaming,
                "running": self.running, "monitor": self.monitor, "live_meta": self.live_meta(),
                "busy": self.busy, "busy_text": self.busy_text,
                "sensors_age_s": round(time.time() - self.sensors_t, 1) if self.sensors_t else None, "live": self.live_rates() if self.connected else None,
                "tcu_hung": self.tcu_hung, "tcu_found": os.path.isfile(self.cfg.get("tcu_path") or DEFAULT_TCU),
                "avanti_modes": AVANTI_MODES}

    def shutdown(self):
        self.monitor = False
        self.abort()
        if self.running:
            self._end_stream()
        self.disconnect()
