"""EET311 Digital Oscilloscope — standalone Tkinter application.
Install: python -m pip install numpy matplotlib pyserial
Run: python oscilloscope.py
PYNQ protocol: newline-terminated timestamp_us,voltage_mV (ASCII CSV)
OR decimal volts, e.g. 0.25, 0.25 V, The Voltage is: 0.250 V.
Voltage-only readings use a reconstructed sample clock estimated from UART
throughput. Frequency and period are estimates, not hardware-timed measurements.
Triggered display: rising/falling edge, automatic or manual level, fixed sweep.
"""
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import time
import csv
import re
from collections import deque
import numpy as np
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = list_ports = None  # Simulation can still run.

def estimate_sample_rate(anchors):
    """Estimate average samples/sec from complete UART batches over time."""
    if len(anchors) < 2:
        return None
    t = np.asarray([a[0] for a in anchors], dtype=float)
    n = np.asarray([a[1] for a in anchors], dtype=float)
    if t[-1] - t[0] < 2.0 or n[-1] - n[0] < 5:
        return None
    t -= t[0]
    n -= n[0]
    dt = t - t.mean()
    denom = np.dot(dt, dt)
    if denom <= 0:
        return None
    rate = float(np.dot(dt, n - n.mean()) / denom)
    return rate if np.isfinite(rate) and rate > 0 else None


def measurements(t, v):
    """Return voltage metrics and rising-crossing frequency for clean signals."""
    t, v = np.asarray(t), np.asarray(v, dtype=float)
    if len(v) == 0:
        return None
    center = (v.max() + v.min()) / 2
    y = v - center
    frequency = np.nan
    if len(v) >= 2 and np.ptp(v) > 0.002:
        hysteresis = max(0.001, 0.05 * np.ptp(v))
        armed = False
        crossing_times = []
        for i in range(len(y) - 1):
            if y[i] <= -hysteresis:
                armed = True
            if armed and y[i] <= 0 < y[i + 1]:
                crossing_times.append(t[i] - y[i] *
                    (t[i + 1] - t[i]) / (y[i + 1] - y[i]))
                armed = False
        if len(crossing_times) >= 2:
            period = np.median(np.diff(crossing_times[-4:]))
            if period > 0:
                frequency = 1 / period
    return dict(maximum=v.max(), minimum=v.min(), pp=np.ptp(v), average=v.mean(),
                rms=np.sqrt(np.mean(v**2)), frequency=frequency,
                period=1/frequency if np.isfinite(frequency) else np.nan)


# Accept only complete voltage records, not arbitrary numbers in debug messages.
VOLTAGE_PATTERN = re.compile(
    r"(?:(?:the\s+)?(?:measured\s+|xadc\s+|adc\s+|input\s+|analog\s+|dc\s+)?voltage"
    r"(?:\s+reading)?(?:\s+is)?\s*[:=]\s*)?"
    r"([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)"
    r"\s*(?:v|volts?)?", re.IGNORECASE
)


def parse_sample(raw):
    """Return (seconds, volts, timing_source), or None for invalid input."""
    try:
        text = raw.decode('ascii').strip()
        if ',' in text:
            # Original protocol: board acquisition timestamp in us, integer mV.
            fields = text.split(',')
            if len(fields) != 2:
                return None
            us, mv = map(int, fields)
            if us < 0:
                return None
            stamp, voltage = us / 1e6, mv / 1000
            source = 'PYNQ timestamp'
        else:
            # Voltage-only output: volts, not millivolts.
            match = VOLTAGE_PATTERN.fullmatch(text)
            if match is None:
                return None
            voltage = float(match.group(1))
            stamp = time.monotonic()
            source = 'Estimated sample time'
        if not np.isfinite(stamp) or not np.isfinite(voltage):
            return None
        return stamp, voltage, source
    except (UnicodeError, ValueError, OverflowError):
        return None


def simulated_voltage(t, shape, frequency, amplitude, offset):
    phase = 2 * np.pi * frequency * np.asarray(t)
    if shape == 'Square':
        wave = np.where(np.sin(phase) >= 0, 1., -1.)
    elif shape == 'Triangle':
        wave = 2 / np.pi * np.arcsin(np.sin(phase))
    else:
        wave = np.sin(phase)
    return offset + amplitude * wave


def triggered_capture(t, v, window, level=None, edge='Rising'):
    """Find the newest complete sweep beginning at a qualified edge.

    Returns (crossing index, relative sample times, measured voltages, level).
    The origin is linearly interpolated; voltage samples are not smoothed.
    """
    t, v = np.asarray(t, dtype=float), np.asarray(v, dtype=float)
    if len(t) < 3 or t[-1] - t[0] < window:
        return None
    recent = v[t >= t[-1] - max(2 * window, 2.0)]
    low, high = np.percentile(recent, [5, 95])
    span = high - low
    if span <= 0.002:
        return None
    if level is None:
        level = float((high + low) / 2)
    hysteresis = max(0.001, 0.05 * span)
    y = (v - level) * (-1 if edge == 'Falling' else 1)
    armed = False
    latest = None
    for i in range(len(y) - 1):
        if y[i] <= -hysteresis:
            armed = True
        if armed and y[i] <= 0 < y[i+1]:
            crossing = t[i] - y[i] * (t[i+1] - t[i]) / (y[i+1] - y[i])
            armed = False
            if crossing + window <= t[-1]:
                latest = (i, crossing)
    if latest is None:
        return None
    i, crossing = latest
    stop = np.searchsorted(t, crossing + window, side='right')
    x = t[i+1:stop] - crossing
    data = v[i+1:stop]
    if len(x) < 2:
        return None
    return i, x, data, level


class Oscilloscope:
    """Tkinter interface and nonblocking serial acquisition."""
    def __init__(self, root):
        self.root = root
        root.title('EET311 Digital Oscilloscope')
        root.geometry('1000x700')
        root.minsize(760, 560)
        root.configure(bg='#202020')
        self.mode = tk.StringVar(value='Simulation')
        self.port = tk.StringVar(value='COM4')
        self.baud = tk.StringVar(value='115200')
        self.shape = tk.StringVar(value='Sine')
        self.freq = tk.DoubleVar(value=5)
        self.amp = tk.DoubleVar(value=.4)
        self.offset = tk.DoubleVar(value=.5)
        self.window = tk.DoubleVar(value=3)
        self.vmin = tk.StringVar(value='0')
        self.vmax = tk.StringVar(value='10')
        self.status = tk.StringVar(value='Stopped — select a mode and press Start.')
        self.stats = tk.StringVar(value='No samples yet.')
        self.times = deque(maxlen=20000)
        self.volts = deque(maxlen=20000)
        self.running = False
        self.ser = None
        self.after_id = None
        self.buffer = bytearray()
        self.controls = []
        self.timing_source = None
        self.rate_anchors = deque()
        self.text_count = 0
        self.estimated_rate = None
        self.display_mode = tk.StringVar(value='Triggered')
        self.trigger_edge = tk.StringVar(value='Rising')
        self.trigger_level = tk.StringVar(value='Auto')
        self.trigger_settings = ('Triggered', 'Rising', None)
        self.last_trigger = None
        self.trigger_status = 'Waiting for trigger'
        self.frame = None
        tk.Label(root, text='EET311 Digital Oscilloscope', font=('Arial', 24),
                 bg='#202020', fg='white').pack(pady=8)
        panel = ttk.Frame(root, padding=6)
        panel.pack(fill='x', padx=12)
        self.combo(panel, 'Mode', self.mode, ['Simulation', 'PYNQ-Z1'], 0, 0)
        self.port_box = self.combo(panel, 'COM port', self.port, [], 0, 2, editable=True)
        self.entry(panel, 'Baud', self.baud, 0, 4)
        ttk.Button(panel, text='Scan ports', command=self.scan_ports).grid(row=0, column=6, padx=4)
        self.combo(panel, 'Waveform', self.shape, ['Sine', 'Square', 'Triangle'], 1, 0)
        self.entry(panel, 'Frequency (Hz)', self.freq, 1, 2)
        self.entry(panel, 'Amplitude (V)', self.amp, 1, 4)
        self.entry(panel, 'Offset (V)', self.offset, 1, 6)
        self.entry(panel, 'Window (s)', self.window, 2, 0, lock=False)
        self.entry(panel, 'Y min (V)', self.vmin, 2, 2, lock=False)
        self.entry(panel, 'Y max (V)', self.vmax, 2, 4, lock=False)
        ttk.Button(panel, text='Apply scales', command=self.apply_scales).grid(row=2, column=6, padx=4)
        ttk.Label(panel, text='Display').grid(row=3, column=0, padx=4, sticky='w')
        ttk.Combobox(panel, textvariable=self.display_mode,
                     values=['Triggered', 'Roll'], state='readonly', width=12).grid(row=3, column=1, padx=4)
        ttk.Label(panel, text='Trigger edge').grid(row=3, column=2, padx=4, sticky='w')
        ttk.Combobox(panel, textvariable=self.trigger_edge,
                     values=['Rising', 'Falling'], state='readonly', width=12).grid(row=3, column=3, padx=4)
        self.entry(panel, 'Trigger (V)', self.trigger_level, 3, 4, lock=False)
        ttk.Button(panel, text='Apply trigger', command=self.apply_scales).grid(row=3, column=6, padx=4)
        actions = ttk.Frame(root)
        actions.pack(fill='x', padx=12, pady=5)
        self.start_btn = ttk.Button(actions, text='Start', command=self.start)
        self.start_btn.pack(side='left', padx=4)
        self.stop_btn = ttk.Button(actions, text='Stop', command=self.stop, state='disabled')
        self.stop_btn.pack(side='left', padx=4)
        ttk.Button(actions, text='Save CSV', command=self.save_csv).pack(side='left', padx=4)
        self.fig = Figure(figsize=(9, 4), dpi=100, facecolor='#202020')
        self.ax = self.fig.add_subplot(111, facecolor='#101810')
        self.line, = self.ax.plot([], [], color='#62ef93', lw=1.5)
        self.trigger_line = self.ax.axhline(0, color='#dca85b', linestyle='--', linewidth=.8, alpha=.65, visible=False)
        self.ax.set(xlabel='Elapsed time (s)', ylabel='Voltage (V)', xlim=(0,3), ylim=(0,10))
        self.ax.xaxis.label.set_color('white')
        self.ax.yaxis.label.set_color('white')
        self.ax.tick_params(colors='white')
        self.ax.ticklabel_format(axis='x', style='plain', useOffset=False)
        self.ax.grid(True, color='gray', alpha=.3)
        self.fig.tight_layout()
        self.canvas = FigureCanvasTkAgg(self.fig, master=root)
        self.canvas.get_tk_widget().pack(fill='both', expand=True, padx=12, pady=5)
        self.canvas.draw()
        tk.Label(root, textvariable=self.stats, bg='#202020', fg='#62ef93',
                 font=('Arial', 12), justify='left', anchor='w').pack(fill='x', padx=16, pady=5)
        tk.Label(root, textvariable=self.status, bg='#202020', fg='white',
                 anchor='w', wraplength=920, justify='left').pack(fill='x', padx=16, pady=5)
        self.scales = (3., 0., 10.)
        root.protocol('WM_DELETE_WINDOW', self.close)

    def combo(self, parent, label, var, values, row, col, editable=False):
        ttk.Label(parent, text=label).grid(row=row, column=col, sticky='w', padx=4, pady=4)
        state = 'normal' if editable else 'readonly'
        box = ttk.Combobox(parent, textvariable=var, values=values, width=12, state=state)
        box.grid(row=row, column=col+1, sticky='ew', padx=4)
        self.controls.append((box, state))
        return box

    def entry(self, parent, label, var, row, col, lock=True):
        ttk.Label(parent, text=label).grid(row=row, column=col, sticky='w', padx=4, pady=4)
        box = ttk.Entry(parent, textvariable=var, width=9)
        box.grid(row=row, column=col+1, sticky='ew', padx=4)
        if lock:
            self.controls.append((box, 'normal'))

    def scan_ports(self):
        if list_ports is None:
            self.status.set('Install pyserial to scan ports.')
            return
        ports = list(list_ports.comports())
        self.port_box['values'] = [p.device for p in ports]
        self.status.set('; '.join(f'{p.device}: {p.description}' for p in ports) or 'No serial ports found.')

    def apply_scales(self):
        try:
            window, lo, hi = self.window.get(), float(self.vmin.get()), float(self.vmax.get())
            level_text = self.trigger_level.get().strip()
            level = None if level_text.lower() == 'auto' else float(level_text)
            if level is not None and not np.isfinite(level):
                raise ValueError('Trigger level must be Auto or a finite voltage.')
            if not all(np.isfinite([window, lo, hi])) or not 0 < window <= 60 or hi <= lo:
                raise ValueError('Window must be 0–60 s (exclusive of zero); Y max must exceed Y min.')
        except (ValueError, tk.TclError) as exc:
            messagebox.showerror('Invalid scales', str(exc))
            return False
        settings = (self.display_mode.get(), self.trigger_edge.get(), level)
        if window != self.scales[0] or settings != self.trigger_settings:
            self.frame = None
            self.last_trigger = None
        self.trigger_settings = settings
        self.scales = window, lo, hi
        self.refresh()
        return True

    def start(self):
        if self.running or not self.apply_scales():
            return
        try:
            self.active_mode = self.mode.get()
            if self.active_mode == 'Simulation':
                self.sim = self.shape.get(), self.freq.get(), self.amp.get(), self.offset.get()
                _, f, a, off = self.sim
                if not all(np.isfinite([f, a, off])) or not 0 < f <= 10 or a < 0:
                    raise ValueError('Simulation requires 0 < frequency <= 10 Hz and nonnegative amplitude.')
            else:
                if serial is None:
                    raise RuntimeError('Install pyserial first.')
                self.ser = serial.Serial(self.port.get().strip(), int(self.baud.get()),
                                         bytesize=8, parity='N', stopbits=1, timeout=0)
                self.ser.reset_input_buffer()
        except Exception as exc:
            self.stop(f'Connection/setup error: {exc}')
            return
        self.frame = None
        self.last_trigger = None
        self.trigger_status = 'Waiting for trigger'
        self.times.clear(); self.volts.clear(); self.buffer.clear()
        self.origin = self.previous = None
        self.bad = 0
        self.debug_lines = 0
        self.timing_source = None
        self.rate_anchors.clear()
        self.text_count = 0
        self.estimated_rate = None
        self.next_index = 0
        self.started = time.monotonic()
        self.last_draw = self.started
        self.last_sample = None
        self.running = True
        self.start_btn.configure(state='disabled')
        self.stop_btn.configure(state='normal')
        for control, _ in self.controls:
            control.configure(state='disabled')
        self.stats.set('Waiting for samples...')
        self.refresh()
        self.status.set(f'{self.active_mode}: acquiring...')
        self.tick()

    def append(self, t, v):
        if not self.times or t > self.times[-1]:
            self.times.append(t); self.volts.append(v)
            self.last_sample = time.monotonic()

    def consume(self, chunk):
        # Serial reads can contain partial lines or several complete lines.
        self.buffer.extend(chunk)
        lines = self.buffer.split(b'\n')
        self.buffer = bytearray(lines.pop())
        text_samples = 0
        for raw in lines:
            # Show the first 10 UART records in PyCharm's Run console.
            if self.debug_lines < 10:
                print("Received:", repr(raw[:200]), flush=True)
                self.debug_lines += 1
            sample = parse_sample(raw)
            if sample is None:
                self.bad += 1
                continue
            stamp, v, source = sample
            # Never combine board-clock and PC-clock timestamps in one trace.
            if (self.origin is None or self.timing_source != source
                    or (self.previous is not None and stamp < self.previous)
                    or (source == 'Estimated sample time' and self.last_sample is not None
                        and stamp - self.last_sample > 2.0)):
                self.timing_source = source
                self.origin = stamp
                self.times.clear(); self.volts.clear()
                self.frame = None
                self.last_trigger = None
                self.rate_anchors.clear()
                self.text_count = 0
                self.estimated_rate = None
                text_samples = 0
            self.previous = stamp
            if source == 'Estimated sample time':
                # Store sample order instead of individual PC arrival times.
                self.append(self.text_count, v)
                self.text_count += 1
                text_samples += 1
            else:
                self.append(stamp - self.origin, v)
        if text_samples and self.timing_source == 'Estimated sample time':
            now = time.monotonic()
            self.rate_anchors.append((now, self.text_count))
            while self.rate_anchors and now - self.rate_anchors[0][0] > 8:
                self.rate_anchors.popleft()
            rate = estimate_sample_rate(self.rate_anchors)
            if rate is not None:
                self.estimated_rate = rate
        if len(self.buffer) > 4096:
            self.buffer.clear(); self.bad += 1

    def tick(self):
        # Tkinter schedules short callbacks; timeout=0 keeps UART reads nonblocking.
        self.after_id = None
        if not self.running:
            return
        try:
            now = time.monotonic()
            if self.active_mode == 'Simulation':
                end = int((now - self.started)*100) + 1
                indices = np.arange(max(self.next_index, end-20000), end)
                t = indices / 100
                for x, y in zip(t, simulated_voltage(t, *self.sim)):
                    self.append(float(x), float(y))
                self.next_index = end
            else:
                self.consume(self.ser.read(min(self.ser.in_waiting, 16384)))
            if now - self.last_draw >= .1:
                self.refresh()
                self.last_draw = now
                waiting = self.last_sample is None or now-self.last_sample > 2
                state = 'Waiting for valid data' if waiting else 'Acquiring'
                timing = self.timing_source or 'Detecting format'
                detail = f' | {timing}' if self.active_mode == 'PYNQ-Z1' else ''
                if self.timing_source == 'Estimated sample time':
                    detail += (f' | ~{self.estimated_rate:.1f} S/s' if self.estimated_rate
                               else ' | Estimating sample rate...')
                self.status.set(f'{self.active_mode}: {state} | {len(self.times)} buffered samples | {self.bad} invalid lines{detail} | {self.trigger_status}')
        except Exception as exc:
            self.stop(f'Acquisition error: {exc}')
            return
        self.after_id = self.root.after(10, self.tick)

    def sample_times(self):
        t = np.asarray(self.times, dtype=float)
        if self.timing_source == 'Estimated sample time':
            # 100 S/s is a provisional display scale until measured.
            t = t / (self.estimated_rate or 100.0)
        return t

    def refresh(self):
        window, lo, hi = self.scales
        mode, edge, level = self.trigger_settings
        self.ax.set_ylim(lo, hi)
        self.ax.set_xlim(0, window)
        estimated = self.timing_source == 'Estimated sample time'
        xlabel = ('Estimated time from trigger (s)' if estimated else 'Time from trigger (s)')
        if mode == 'Roll':
            xlabel = 'Estimated time in window (s)' if estimated else 'Time in window (s)'
        self.ax.set_xlabel(xlabel, color='white')
        self.trigger_line.set_visible(False)
        if not self.times:
            self.line.set_data([], [])
            self.stats.set('No samples yet.')
            self.trigger_status = 'Waiting for samples'
            self.canvas.draw_idle()
            return

        t, v = self.sample_times(), np.asarray(self.volts)
        if mode == 'Triggered':
            capture = (triggered_capture(t, v, window, level, edge)
                       if not estimated or self.estimated_rate is not None else None)
            if capture is not None:
                i, x, values, actual_level = capture
                # Stable sample identity, even if the estimated sample rate changes.
                key = self.times[i]
                if self.last_trigger is None or key > self.last_trigger:
                    end = t[i+1] - x[0] + window
                    history = (t >= end - max(10., window)) & (t <= end)
                    self.frame = (x.copy(), values.copy(), t[history].copy(),
                                  v[history].copy(), actual_level,
                                  not estimated or self.estimated_rate is not None)
                    self.last_trigger = key
            if self.frame is None:
                self.line.set_data([], [])
                self.stats.set('Waiting for a complete triggered sweep. Use Roll for DC or no trigger.')
                self.trigger_status = 'Waiting for trigger / full window'
                self.canvas.draw_idle()
                return
            x, values, ft, fv, actual_level, timing_ready = self.frame
            self.trigger_line.set_ydata([actual_level, actual_level])
            self.trigger_line.set_visible(True)
            self.trigger_status = f'{edge} trigger {actual_level:.3f} V | Holding latest complete sweep'
        else:
            right = max(window, t[-1]); left = right - window
            mask = t >= left
            x, values = t[mask] - left, v[mask]
            history = t >= t[-1] - max(10., window)
            ft, fv = t[history], v[history]
            timing_ready = not estimated or self.estimated_rate is not None
            self.trigger_status = 'Roll mode'

        self.line.set_data(x, values)
        self.line.set_marker('o' if len(x) < 20 else 'None')
        self.line.set_markersize(3)
        m = measurements(x, values)
        if m:
            fm = measurements(ft, fv)
            m['frequency'], m['period'] = fm['frequency'], fm['period']
            if not timing_ready:
                m['frequency'] = m['period'] = np.nan
            frequency_label = 'Frequency (est.)' if estimated else 'Frequency'
            period_label = 'Period (est.)' if estimated else 'Period'
            fmt = lambda x, unit: f'{x:.3f} {unit}' if np.isfinite(x) else 'N/A'
            self.stats.set('   |   '.join(f'{label}: {fmt(m[key], unit)}' for label,key,unit in [
                ('Max','maximum','V'), ('Min','minimum','V'), ('Vpp','pp','V'), ('Avg','average','V')]) + '\n' +
                '   |   '.join(f'{label}: {fmt(m[key], unit)}' for label,key,unit in [
                ('RMS','rms','V'), (frequency_label,'frequency','Hz'), (period_label,'period','s')]))
        else:
            self.stats.set('Collecting samples...')
        self.canvas.draw_idle()

    def stop(self, message='Stopped — serial port released.'):
        self.running = False
        if self.after_id is not None:
            self.root.after_cancel(self.after_id)
            self.after_id = None
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception as exc:
                message += f' | Close error: {exc}'
            self.ser = None
        self.start_btn.configure(state='normal')
        self.stop_btn.configure(state='disabled')
        for control, state in self.controls:
            control.configure(state=state)
        self.status.set(message)

    def save_csv(self):
        if not self.times:
            self.status.set('No samples to save.')
            return
        samples = list(zip(self.sample_times(), self.volts))
        path = filedialog.asksaveasfilename(defaultextension='.csv', filetypes=[('CSV files','*.csv')])
        if path:
            try:
                with open(path, 'w', newline='') as file:
                    writer = csv.writer(file)
                    writer.writerow(['estimated_sample_time_s' if self.timing_source == 'Estimated sample time' else 'time_s', 'voltage_V'])
                    writer.writerows(samples)
                self.status.set(f'Saved {len(samples)} buffered samples.')
            except OSError as exc:
                messagebox.showerror('Save failed', str(exc))

    def close(self):
        self.stop()
        self.root.destroy()


if __name__ == '__main__':
    root = tk.Tk()
    app = Oscilloscope(root)
    root.mainloop()
