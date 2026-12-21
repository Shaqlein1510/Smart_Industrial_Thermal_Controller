import csv
import json
import math
import statistics as stats
import time
from collections import deque
from datetime import datetime
from pathlib import Path

BASELINE_N = 150
KEYS = ('time', 'sp', 'pv', 'model', 'raw', 'heater', 'cooler', 'residual')


def nelson(values, mu, sigma):
    if not values or sigma <= 0:
        return set()
    rules = set()
    if abs(values[-1] - mu) > 3 * sigma:
        rules.add(1)
    if len(values) >= 9:
        a = list(values)[-9:]
        if all(x > mu for x in a) or all(x < mu for x in a):
            rules.add(2)
    if len(values) >= 6:
        a = list(values)[-6:]
        if all(x < y for x, y in zip(a, a[1:])) or all(x > y for x, y in zip(a, a[1:])):
            rules.add(3)
    return rules


class SPC:
    def __init__(self):
        self.baseline = []
        self.mu = self.sigma = None
        self.history = deque(maxlen=9)
        self.active = set()
        self.fault_start = self.latency = None

    def update(self, d):
        r, t = d['residual'], d['time']
        events = []
        if self.mu is None:
            # The known injection setting is used only for calibration/test scoring.
            if abs(d['bias']) < 0.15 and d['alarm'] == 0 and d['ntc_ok'] == 1:
                self.baseline.append(r)
                if len(self.baseline) == BASELINE_N:
                    sigma = stats.stdev(self.baseline)
                    if sigma > 0:
                        self.mu, self.sigma = stats.mean(self.baseline), sigma
                        events.append(('BASELINE_READY', '', ''))
                    else:
                        self.baseline.clear()
            else:
                self.baseline.clear()
            return events
        self.history.append(r)
        rules = nelson(self.history, self.mu, self.sigma)
        for n in sorted(rules - self.active):
            events.append(('RULE_ON', n, ''))
        for n in sorted(self.active - rules):
            events.append(('RULE_OFF', n, ''))
        # Known injected bias provides simulation-only ground truth, not SPC input.
        if abs(d['bias']) >= 0.5:
            if self.fault_start is None:
                self.fault_start, self.latency = t, None
                events.append(('INJECTION_START', '', ''))
            if rules and self.latency is None:
                self.latency = round(t - self.fault_start, 3)
                events.append(('FIRST_SIGNAL', '+'.join(map(str, sorted(rules))), self.latency))
        elif self.fault_start is not None:
            events.append(('INJECTION_END', '', ''))
            self.fault_start = None
        self.active = rules
        return events


def main():
    import serial
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    folder = Path(__file__).resolve().parent
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    ser = serial.serial_for_url('rfc2217://127.0.0.1:4000', baudrate=115200, timeout=0.1)
    log = (folder / f'spc_process_{stamp}.csv').open('w', newline='', encoding='utf-8')
    eventfile = (folder / f'spc_events_{stamp}.csv').open('w', newline='', encoding='utf-8')
    eventlog = csv.writer(eventfile)
    eventlog.writerow(['simulation_time_s', 'event', 'rule', 'residual_C', 'latency_s'])
    eventfile.flush()
    writer = None
    spc = SPC()
    data = {k: deque(maxlen=600) for k in KEYS}
    flagged_t, flagged_r = deque(), deque()
    buffer = bytearray()
    latest = None
    last_rx = time.monotonic()
    plt.style.use('dark_background')
    fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    fig.canvas.manager.set_window_title('Industrial Thermal Controller - SPC')
    fig.suptitle('SMART INDUSTRIAL THERMAL CONTROLLER | SPC', fontsize=15, fontweight='bold')
    fig.subplots_adjust(top=0.80, hspace=0.30, bottom=0.10)
    status = fig.text(0.5, 0.91, 'Waiting for telemetry...', ha='center', va='top', fontsize=10)
    groups = [[('sp','Setpoint','lime'), ('pv','Filtered PV','cyan'),
               ('model','True Temp','orange'), ('raw','Raw Temp','gray')],
              [('heater','Heater','orange'), ('cooler','Cooler','cyan')],
              [('residual','Residual','magenta')]]
    lines = {}
    for axis, group in zip(ax, groups):
        for k, label, color in group:
            lines[k], = axis.plot([], [], label=label, color=color)
        axis.grid(alpha=0.2)
    limits = [ax[2].axhline(0, ls='--', color=c, label=label, visible=False)
              for c,label in [('red','UCL'), ('white','Mean'), ('red','LCL')]]
    markers, = ax[2].plot([], [], 'ro', ms=4, label='Rule signal')
    for axis in ax:
        axis.legend(loc='upper right', fontsize=8)
    ax[0].set_ylabel('Temperature (C)')
    ax[1].set_ylabel('Output (%)')
    ax[1].set_ylim(-5, 105)
    ax[2].set_ylabel('Residual (C)')
    ax[2].set_xlabel('Simulation time (s)')
    alarm_names = {0:'NORMAL', 1:'SENSOR WARNING', 2:'HIGH TEMP WARNING', 3:'HIGH TEMP TRIP', 4:'NTC ERROR'}

    def event(t, name, rule='', r='', delay=''):
        eventlog.writerow([t, name, rule, r, delay])
        eventfile.flush()

    def update(_):
        nonlocal writer, latest, spc, last_rx
        try:
            n = min(ser.in_waiting, 65536)
            if n:
                buffer.extend(ser.read(n))
        except (OSError, serial.SerialException) as exc:
            status.set_text(f'Serial disconnected: {exc}')
            status.set_color('red')
            return
        while b'\n' in buffer:
            line, _, rest = buffer.partition(b'\n')
            buffer[:] = rest
            try:
                d = json.loads(line.decode(errors='ignore'))
                required = (*KEYS, 'alarm', 'bias', 'ntc_ok', 'interval_us', 'overruns')
                if not isinstance(d, dict) or not all(k in d and isinstance(d[k], (int,float)) and math.isfinite(d[k]) for k in required):
                    continue
            except (ValueError, TypeError):
                continue
            t = d['time']
            if latest and t < latest['time']:
                event(t, 'SIMULATOR_RESTART')
                spc = SPC()
                for v in data.values(): v.clear()
                flagged_t.clear(); flagged_r.clear()
            elif latest and t == latest['time']:
                continue
            elif latest and t - latest['time'] > 0.31:
                # Missing samples break consecutive-point rules.
                spc.history.clear()
                for n in sorted(spc.active): event(t, 'RULE_WINDOW_GAP', n)
                spc.active.clear()
                if spc.mu is None: spc.baseline.clear()
            latest = d
            last_rx = time.monotonic()
            for k in KEYS: data[k].append(d[k])
            for name, rule, delay in spc.update(d):
                event(t, name, rule, d['residual'], delay)
            if spc.active:
                flagged_t.append(t); flagged_r.append(d['residual'])
            while flagged_t and flagged_t[0] < data['time'][0]:
                flagged_t.popleft(); flagged_r.popleft()
            row = dict(d, spc_mean=spc.mu, spc_sigma=spc.sigma,
                       spc_rules='+'.join(map(str, sorted(spc.active))),
                       detection_latency_s=spc.latency)
            if writer is None:
                writer = csv.DictWriter(log, fieldnames=list(row), extrasaction='ignore')
                writer.writeheader()
            writer.writerow(row)
            log.flush()
        if not latest or time.monotonic() - last_rx > 5:
            status.set_text('Waiting for live telemetry - check Wokwi is running')
            status.set_color('yellow')
            return
        for k, line in lines.items(): line.set_data(data['time'], data[k])
        markers.set_data(flagged_t, flagged_r)
        for line in limits: line.set_visible(spc.mu is not None)
        if spc.mu is None:
            message = f'CALIBRATING {len(spc.baseline)}/{BASELINE_N} | Set fault POT to midpoint'
        else:
            mu, s = spc.mu, spc.sigma
            for line, v in zip(limits, (mu+3*s, mu, mu-3*s)):
                line.set_ydata([v, v])
            message = f'SPC: {"Rules " + "+".join(map(str, sorted(spc.active))) if spc.active else "IN CONTROL"} | Mean {mu:.3f} | SD {s:.3f} | LCL {mu-3*s:.3f} | UCL {mu+3*s:.3f}'
        for axis in ax:
            axis.relim(visible_only=True)
            axis.autoscale_view()
        d = latest
        latency = '--' if spc.latency is None else f'{spc.latency:.2f}s'
        status.set_text(f'SP {d["sp"]:.2f} C | PV {d["pv"]:.2f} C | Heater {d["heater"]:.1f}% | Cooler {d["cooler"]:.1f}%\n'
                        f'ESP32: {alarm_names.get(d["alarm"], "UNKNOWN")} | Control {1e6/max(d["interval_us"],1):.1f} Hz | Overruns {d["overruns"]} | Last detection {latency}\n{message}')
        status.set_color('red' if spc.active or d['alarm'] else 'yellow' if spc.mu is None else 'lime')

    ani = FuncAnimation(fig, update, interval=200, cache_frame_data=False)
    try:
        plt.show()
    finally:
        ser.close(); log.close(); eventfile.close()


if __name__ == '__main__':
    main()
