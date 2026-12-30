#!/usr/bin/env python3
"""
Logs the robot's health every 2 seconds to logs/health.log, to track down Wi-Fi drop-outs and slow-downs.

Each line: free memory, swap, the app's memory and thread count, CPU load, under-voltage flags, battery,
Wi-Fi signal and retries, ping to the router and to the internet, and how long the app takes to answer
/sensor_data (the dashboard's polling route). 'LOST' / 'NOAPP' mean no answer, 'LOGIN' that the app sent the login
page instead (so there is no time for /sensor_data).

Each start is a new session with a new health.log. The last one is moved to logs/previous/health_<date>_<time>.log, and
the newest KEEP_SESSIONS (in interfaces/loggerinterface.py) are kept.

Run it in the background so it outlives the terminal:
    setsid nohup python3 healthlog.py 6 > /dev/null 2>&1 &      (6 = hours to run, default 6)
"""
import array
import fcntl
import os
import socket
import struct
import subprocess
import sys
import time
import urllib.request

from interfaces.loggerinterface import keep_last_health_log

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_FILE = os.path.join(HERE, 'logs', 'health.log')
BATTERY_FILE = '/home/ubuntu/shared/battery.txt'
APP_URL = 'http://127.0.0.1:5000/sensor_data'
INTERNET_HOST = '1.1.1.1'
PERIOD = 2.0


def throttled():
    """The Pi firmware's under-voltage/throttling flags (same as 'vcgencmd get_throttled')."""
    try:
        fd = os.open('/dev/vcio', os.O_RDONLY)  # os.open: no isatty() call, so no 'unknown ioctl' kernel spam
        try:
            buf = array.array('I', [48, 0, 0x00030046, 8, 0, 0, 0, 0, 0, 0, 0, 0])
            fcntl.ioctl(fd, 0xc0086400, buf, True)
            return buf[5]
        finally:
            os.close(fd)
    except OSError:
        return None


def gateway():
    for line in open('/proc/net/route').read().splitlines()[1:]:
        f = line.split()
        if f[1] == '00000000':
            return socket.inet_ntoa(struct.pack('<L', int(f[2], 16)))
    return None


def ping(host):
    if not host:
        return 'NONET'
    p = subprocess.run(['ping', '-c1', '-W1', host], capture_output=True, text=True)
    return p.stdout.split('time=')[1].split()[0] if p.returncode == 0 else 'LOST'


def meminfo():
    m = {l.split(':')[0]: int(l.split()[1]) // 1024 for l in open('/proc/meminfo')}
    return m['MemAvailable'], m['SwapTotal'] - m['SwapFree']


def app_process():
    """(memory MB, threads) of app.py, or (None, None) if it isn't running."""
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            args = open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0')
            # The app itself: python whose script is app.py (not the VS Code debugger's launcher, which also
            # has app.py further along its command line)
            script = args[1] if len(args) > 1 else b''
            if script != b'app.py' and not script.endswith(b'/app.py'):
                continue
            status = dict(l.split(':', 1) for l in open(f'/proc/{pid}/status').read().splitlines() if ':' in l)
            return int(status['VmRSS'].split()[0]) // 1024, int(status['Threads'])
        except (OSError, KeyError, ValueError):
            continue
    return None, None


def app_latency():
    started = time.monotonic()
    try:
        # The header lets this in without logging in (is_health_log() in app.py)
        request = urllib.request.Request(APP_URL, headers={'X-Health-Log': '1'})
        with urllib.request.urlopen(request, timeout=3) as reply:
            reply.read()
            if reply.url != APP_URL:
                return 'LOGIN'
        return f"{(time.monotonic() - started) * 1000:.0f}"
    except Exception:
        return 'NOAPP'


def wifi():
    try:
        f = open('/proc/net/wireless').read().splitlines()[-1].split()
        return f[3].rstrip('.'), f[8]
    except (OSError, IndexError):
        return '?', '?'


def main():
    hours = float(sys.argv[1]) if len(sys.argv) > 1 else 6.0
    end = time.time() + hours * 3600
    os.makedirs(os.path.dirname(LOG_FILE), exist_ok=True)
    keep_last_health_log()
    with open(LOG_FILE, 'a', buffering=1) as log:
        log.write(f"--- health log started {time.strftime('%Y-%m-%d %H:%M:%S')} for {hours:g} h ---\n")
        while time.time() < end:
            t = throttled()
            avail, swap = meminfo()
            rss, threads = app_process()
            sig, retry = wifi()
            try:
                batt = open(BATTERY_FILE).read().strip()
            except OSError:
                batt = '?'
            flags = 'none' if t is None else f"{t:#x} uv_now={t & 1} uv_ever={t >> 16 & 1}"
            log.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} mem_avail_MB={avail} swap_MB={swap} "
                      f"app_MB={rss} app_threads={threads} load={os.getloadavg()[0]:.2f} throttled={flags} "
                      f"batt_mV={batt} sig_dBm={sig} retry={retry} router_ms={ping(gateway())} "
                      f"internet_ms={ping(INTERNET_HOST)} app_ms={app_latency()}\n")
            log.flush()
            os.fsync(log.fileno())  # so the last lines survive if the robot is switched off
            time.sleep(PERIOD)
        log.write(f"--- health log finished {time.strftime('%Y-%m-%d %H:%M:%S')} ---\n")


if __name__ == '__main__':
    main()
