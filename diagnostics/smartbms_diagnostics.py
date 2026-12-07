#!/usr/bin/env python3
# 123\SmartBMS diagnostics service, see docs/diagnostics.md
#
# setup installs this service only when the package has the flag file diagnostics/enabled, which only
# the 'diagnostics' branch carries. It runs on its own, so a problem here never reaches the workers,
# the manager or DVCC. It does two things:
# - It copies USB related kernel lines from /dev/kmsg into its own log, so they survive a reboot.
# - It uploads new lines of our logs, with a short snapshot of the system, to the 123electric server:
#   a few minutes after something happened in our logs, otherwise once a day. Uploading stops by itself
#   30 days after diagnostics was switched on, or earlier when the server answers 410 Gone.
#
# Manual test without uploading anything or changing the state:
#   python3 smartbms_diagnostics.py --once --dry-run /tmp/diagnostics.txt --state-dir /tmp/diagnostics-state

import argparse
import errno
import glob
import gzip
import json
import logging
import os
import re
import select
import signal
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request

UPLOAD_URL = 'https://123electric.eu/123smartbms-venus/diagnostics/upload.php'
# The repo is public, so this token is public too. It only keeps casual noise away from the server.
UPLOAD_TOKEN = '123SmartBMS-Venus-diagnostics'

PACKAGE_DIR = '/data/123SmartBMS-Venus'
FLAG_FILE = os.path.join(PACKAGE_DIR, 'diagnostics', 'enabled')
STATE_DIR = '/data/var/lib/smartbms-diagnostics'
LOG_ROOT = '/var/log'

ACTIVE_DAYS = 30
SCAN_INTERVAL = 30              # seconds between checks of the logs
EVENT_DELAY = 180               # wait this long after a new event line, so the upload also shows what followed
MIN_EVENT_INTERVAL = 600        # at least this long between two event uploads
DAILY_INTERVAL = 24 * 3600      # sign of life when nothing happened
MAX_UPLOADS_PER_DAY = 30        # some systems are on a metered 4G connection
RETRY_DELAYS = [300, 900, 1800, 3600]
HTTP_TIMEOUT = 30
MAX_LINES_PER_LOG = 2000        # per upload; older new lines are left out with a note
MAX_LINE_LENGTH = 1000
MAX_SECTION_LENGTH = 20000

# multilog folders under LOG_ROOT. New lines in the event logs start an upload, the context logs are only sent along.
OWN_LOG = 'smartbms-diagnostics'
MANAGER_LOG = '123SmartBMS-Venus'
EVENT_LOGS = [MANAGER_LOG, 'smartbms-dbus.ttyUSB*', OWN_LOG]
CONTEXT_LOGS = ['serial-starter', 'dbus-systemcalc-py']
KERNEL_PREFIX = 'INFO:KERNEL '

KERNEL_PATTERN = re.compile(r'usb|ftdi|[eo]hci', re.IGNORECASE)
# Venus OS writes a line like '*** Venus OS v3.90 booted (0) ***' into every log folder at boot
BOOT_PATTERN = re.compile(r'^\*\*\* .* booted \(\d+\) \*\*\*$')
LABEL_PATTERN = re.compile(r'^@([0-9a-f]{24}) ?(.*)$')
TAI64_OFFSET = 4611686018427387914  # 2**62 + 10, as daemontools' tai64nlocal uses it
SANE_TIME = 1704067200              # 2024-01-01: an earlier clock is not set yet


def read_file(path, default=''):
    try:
        with open(path, 'r', encoding='utf-8', errors='replace') as f:
            return f.read()
    except OSError:
        return default


def load_json(path):
    try:
        with open(path, 'r') as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def save_json(path, data):
    # Write to a temporary file first, so a power cut never leaves half a state file
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(data, f)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def run_command(cmd, timeout=10):
    try:
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout)
        return p.stdout.decode('utf-8', 'replace')[:MAX_SECTION_LENGTH]
    except Exception as e:
        return '({})\n'.format(e)


def label_to_text(label):
    # TAI64N label (24 hex digits) to UTC time text
    seconds = int(label[:16], 16) - TAI64_OFFSET
    micros = int(label[16:], 16) // 1000
    return time.strftime('%Y-%m-%d %H:%M:%S', time.gmtime(seconds)) + '.{:06d}'.format(micros)


def utc_text(t):
    return time.strftime('%Y-%m-%d %H:%M:%S', time.gmtime(t))


def device_id():
    # The VRM Portal ID; the customer can read it in the GUI, so support can find the logs with it
    out = run_command(['get-unique-id'], 5).strip().lower()
    if re.fullmatch(r'[0-9a-f]{12}', out):
        return out
    mac = read_file('/sys/class/net/eth0/address').strip().replace(':', '').lower()
    if re.fullmatch(r'[0-9a-f]{12}', mac):
        return mac
    return None


def package_version():
    return read_file(os.path.join(PACKAGE_DIR, 'version'), '?').strip()


def venus_version():
    lines = read_file('/opt/victronenergy/version', '?').splitlines()
    return lines[0].strip() if lines else '?'


def log_dirs(log_root):
    # (folder, trigger) per log. trigger tells whether a line of that log starts an upload; None for context logs.
    result = []
    for pattern in EVENT_LOGS:
        for d in sorted(glob.glob(os.path.join(log_root, pattern))):
            if os.path.basename(d) == OWN_LOG:
                # Our own log: only the kernel lines count, not our own messages about uploads
                result.append((d, lambda text: text.startswith(KERNEL_PREFIX)))
            else:
                result.append((d, lambda text: True))
    for pattern in CONTEXT_LOGS:
        for d in sorted(glob.glob(os.path.join(log_root, pattern))):
            result.append((d, None))
    return result


def dir_signature(logdir):
    try:
        d = os.stat(logdir)
        c = os.stat(os.path.join(logdir, 'current'))
        return (d.st_mtime, c.st_mtime, c.st_size)
    except OSError:
        return None


def read_new_lines(logdir, after):
    # Lines of a multilog folder with a TAI64N label later than 'after', oldest first, as (label, text)
    files = []
    for path in sorted(glob.glob(os.path.join(logdir, '@*'))):
        # A rotated file is named after the time it was closed, so all its lines are older than its name
        if os.path.basename(path)[1:25] > after:
            files.append(path)
    files.append(os.path.join(logdir, 'current'))
    lines = []
    for path in files:
        try:
            with open(path, 'r', encoding='utf-8', errors='replace') as f:
                for line in f:
                    m = LABEL_PATTERN.match(line)
                    if m and m.group(1) > after:
                        lines.append((m.group(1), m.group(2).rstrip('\r\n')[:MAX_LINE_LENGTH]))
        except OSError:
            pass
    return lines


def snapshot():
    out = []

    def section(title, text):
        out.append('-- {} --\n{}\n'.format(title, text.rstrip('\n')[:MAX_SECTION_LENGTH]))

    uptime = read_file('/proc/uptime').split()
    section('system', '\n'.join([
        'Venus OS: ' + venus_version(),
        'Machine: ' + read_file('/etc/venus/machine', '?').strip(),
        'Package version: ' + package_version(),
        'Installed version: ' + read_file('/etc/venus/installedVersion-123SmartBMS-Venus', '?').strip(),
        'SetupHelper: ' + read_file('/data/SetupHelper/version', '?').strip(),
        'Uptime: {} s'.format(uptime[0] if uptime else '?'),
        'Boot id: ' + read_file('/proc/sys/kernel/random/boot_id', '?').strip(),
        'Load: ' + read_file('/proc/loadavg', '?').strip(),
        ''.join(l for l in read_file('/proc/meminfo').splitlines(True) if l.startswith('MemAvailable')).strip(),
    ]))
    section('df /data', run_command(['df', '-h', '/data']))

    services = ['/service/123SmartBMS-Venus'] + sorted(glob.glob('/service/smartbms-dbus.*')) + \
               ['/service/serial-starter', '/service/smartbms-diagnostics']
    section('svstat', run_command(['svstat'] + services))

    ttys = sorted(glob.glob('/dev/ttyUSB*'))
    usb = []
    for tty in ttys:
        props = run_command(['udevadm', 'info', '--query=property', '--name=' + tty])
        keep = [l for l in props.splitlines()
                if l.split('=')[0] in ('DEVPATH', 'ID_MODEL', 'ID_SERIAL_SHORT', 'ID_VENDOR_ID', 'ID_MODEL_ID', 'VE_SERVICE')]
        usb.append(tty + '\n  ' + '\n  '.join(keep))
    section('ttyUSB devices', '\n'.join(usb) if usb else '(none)')

    names = run_command(['dbus', '-y']).split()
    for name in sorted(n for n in names if n.startswith('com.victronenergy.battery.')):
        section('dbus ' + name, run_command(['dbus', '-y', name, '/', 'GetValue']))
    for path in ('/Control', '/Dc/Battery', '/ActiveBmsService', '/ActiveBatteryService'):
        section('dbus com.victronenergy.system ' + path, run_command(['dbus', '-y', 'com.victronenergy.system', path, 'GetValue']))
    for name in sorted(n for n in names if n.startswith('com.victronenergy.vebus.')):
        section('dbus {} /Alarms'.format(name), run_command(['dbus', '-y', name, '/Alarms', 'GetValue']))
    section('dbus com.victronenergy.platform /Notifications',
            run_command(['dbus', '-y', 'com.victronenergy.platform', '/Notifications', 'GetValue']))
    return '\n'.join(out)


def follow_kernel_log(state_dir):
    # Copy USB related kernel lines to our own log. The kernel keeps them only until the next reboot,
    # and a reboot is often what the customer did after the problem.
    state_path = os.path.join(state_dir, 'kmsg.json')
    boot_id = read_file('/proc/sys/kernel/random/boot_id').strip()
    saved = load_json(state_path)
    # After a restart of this service, skip what was already copied during this boot
    last_seq = saved.get('seq', -1) if saved.get('boot_id') == boot_id else -1
    fd = os.open('/dev/kmsg', os.O_RDONLY | os.O_NONBLOCK)
    changed = False
    while True:
        try:
            record = os.read(fd, 8192)
        except OSError as e:
            if e.errno == errno.EAGAIN:
                if changed:
                    save_json(state_path, {'boot_id': boot_id, 'seq': last_seq})
                    changed = False
                select.select([fd], [], [], 600)
                continue
            if e.errno == errno.EPIPE:
                # The kernel overwrote records before we read them; the next read continues after the gap
                logging.warning('Kernel log: some lines were overwritten before they could be read')
                continue
            raise
        header, sep, text = record.decode('utf-8', 'replace').partition(';')
        fields = header.split(',')
        if not sep or len(fields) < 3:
            continue
        try:
            seq = int(fields[1])
            usec = int(fields[2])
        except ValueError:
            continue
        if seq <= last_seq:
            continue
        last_seq = seq
        message = text.split('\n', 1)[0]
        if KERNEL_PATTERN.search(message):
            logging.info('KERNEL [%5d.%06d] %s', usec // 1000000, usec % 1000000, message)
            changed = True


def kernel_thread(state_dir):
    try:
        follow_kernel_log(state_dir)
    except Exception:
        logging.exception('Kernel log follower stopped')


class Diagnostics:
    def __init__(self, args):
        self.args = args
        self.state_path = os.path.join(args.state_dir, 'state.json')
        self.state = load_json(self.state_path)
        now = time.time()
        if 'sent' not in self.state:
            # First run since diagnostics was switched on. The 30 days start once the clock is set
            # (see due()); setup removes the state folder when diagnostics is switched off.
            self.state = {'sent': {}, 'uploads': []}
        self.signatures = {}
        self.seen = {}
        # Upload soon after the first start, so support sees the system and its history right away
        self.pending_since = now if 'last_upload' not in self.state else None
        self.failures = 0
        self.next_attempt = 0
        self.flag_missing_logged = False
        self.device = device_id()

    def save(self):
        save_json(self.state_path, self.state)

    def end_time(self):
        started = self.state.get('started')
        return started + ACTIVE_DAYS * 24 * 3600 if started else None

    def scan(self, now):
        # Notice new lines in the event logs. Only reads a log when its files changed.
        for logdir, trigger in log_dirs(self.args.log_root):
            signature = dir_signature(logdir)
            if signature is None or signature == self.signatures.get(logdir):
                continue
            self.signatures[logdir] = signature
            if trigger is None:
                continue
            after = max(self.state['sent'].get(logdir, ''), self.seen.get(logdir, ''))
            lines = read_new_lines(logdir, after)
            if lines:
                self.seen[logdir] = lines[-1][0]
                if self.pending_since is None and any(trigger(text) for _, text in lines):
                    self.pending_since = now

    def due(self, now):
        # Returns the reason for an upload now, or None
        if self.state.get('stopped'):
            return None
        if not os.path.exists(FLAG_FILE):
            # The package was replaced by one without diagnostics, but setup has not removed this service yet
            if not self.flag_missing_logged:
                logging.warning('Diagnostics flag %s is gone, not uploading', FLAG_FILE)
                self.flag_missing_logged = True
            return None
        self.flag_missing_logged = False
        if now < SANE_TIME:
            # Right after a boot the clock may not be set yet
            return None
        if not self.state.get('started'):
            self.state['started'] = now
            self.save()
            logging.info('Diagnostics switched on, uploads end %s UTC', utc_text(self.end_time()))
        if now >= self.end_time():
            self.state['stopped'] = 'ended'
            self.save()
            logging.warning('Diagnostics period of %d days has ended, no more uploads', ACTIVE_DAYS)
            return None
        if now < self.next_attempt:
            return None
        self.state['uploads'] = [t for t in self.state['uploads'] if now - t < 24 * 3600]
        if len(self.state['uploads']) >= MAX_UPLOADS_PER_DAY:
            return None
        last = self.state.get('last_upload')
        if last is not None and last > now:
            # The clock was wrong at the last upload
            last = self.state['last_upload'] = now
        if self.pending_since is not None and now - self.pending_since >= EVENT_DELAY and \
                (last is None or now - last >= MIN_EVENT_INTERVAL):
            return 'first' if last is None else 'event'
        if last is not None and now - last >= DAILY_INTERVAL:
            return 'daily'
        return None

    def build(self, reason, now):
        newest = {}
        parts = []
        total = 0
        for logdir, trigger in log_dirs(self.args.log_root):
            lines = read_new_lines(logdir, self.state['sent'].get(logdir, ''))
            if not lines:
                continue
            newest[logdir] = lines[-1][0]
            if os.path.basename(logdir) != MANAGER_LOG:
                # The manager log has the boot lines; elsewhere they are noise. Logs of ttys that are
                # no longer used hold little else.
                lines = [l for l in lines if not BOOT_PATTERN.match(l[1])]
                if not lines:
                    continue
            total += len(lines)
            header = '== Log {}: {} new lines'.format(logdir, len(lines))
            if len(lines) > MAX_LINES_PER_LOG:
                header += ', the oldest {} left out'.format(len(lines) - MAX_LINES_PER_LOG)
                lines = lines[-MAX_LINES_PER_LOG:]
            parts.append(header + ' ==\n' + '\n'.join(label_to_text(l) + ' ' + t for l, t in lines) + '\n')
        text = '\n'.join([
            '123\\SmartBMS diagnostics upload',
            'Device: {}'.format(self.device),
            'Reason: {}'.format(reason),
            'Time: {} UTC (log times are UTC too)'.format(utc_text(now)),
            'Package: {}   Venus OS: {}'.format(package_version(), venus_version()),
            'Uploads end: {}'.format(utc_text(self.end_time()) + ' UTC' if self.end_time() else 'not started yet'),
            '',
            '== Snapshot ==',
            snapshot(),
        ] + parts)
        return text, newest, total

    def upload(self, reason, now):
        if self.device is None:
            self.device = device_id()
        if self.device is None:
            logging.error('No device id found, cannot upload')
            self.next_attempt = now + RETRY_DELAYS[-1]
            return
        text, newest, total = self.build(reason, now)
        body = gzip.compress(text.encode('utf-8'))
        if self.args.dry_run:
            with open(self.args.dry_run, 'w', encoding='utf-8') as f:
                f.write(text)
            logging.info('Dry run: %d log lines, %d bytes gzipped, written to %s', total, len(body), self.args.dry_run)
            return
        request = urllib.request.Request(self.args.url, data=body, method='POST', headers={
            'Content-Type': 'application/gzip',
            'User-Agent': '123SmartBMS-Venus-diagnostics/' + package_version(),
            'X-Diag-Token': UPLOAD_TOKEN,
            'X-Device-Id': self.device,
        })
        try:
            with urllib.request.urlopen(request, timeout=HTTP_TIMEOUT) as response:
                status = response.status
        except urllib.error.HTTPError as e:
            status = e.code
        except Exception as e:
            status = None
            error = e
        if status is not None and 200 <= status < 300:
            self.state['sent'].update(newest)
            self.state['last_upload'] = now
            self.state['uploads'].append(now)
            self.save()
            self.failures = 0
            self.next_attempt = 0
            self.pending_since = None
            logging.info('Uploaded (%s): %d log lines, %d bytes', reason, total, len(body))
        elif status == 410:
            self.state['stopped'] = 'server'
            self.save()
            logging.warning('Server answered 410: diagnostics stopped for this device, no more uploads')
        else:
            delay = 3600 if status == 429 else RETRY_DELAYS[min(self.failures, len(RETRY_DELAYS) - 1)]
            self.failures += 1
            self.next_attempt = now + delay
            logging.warning('Upload failed (%s), next try in %d minutes',
                            'HTTP {}'.format(status) if status is not None else error, delay // 60)

    def run(self):
        logging.info('123\\SmartBMS diagnostics started, device %s, uploads to %s', self.device, self.args.url)
        if self.end_time():
            logging.info('Uploads end %s UTC', utc_text(self.end_time()))
        if self.state.get('stopped'):
            logging.info('Uploads stopped earlier (%s)', self.state['stopped'])
        error_delay = SCAN_INTERVAL
        while True:
            try:
                now = time.time()
                self.scan(now)
                reason = self.due(now)
                if reason:
                    self.upload(reason, now)
                error_delay = SCAN_INTERVAL
            except Exception:
                # Never crash-loop: log it and wait longer each time the same thing keeps failing
                logging.exception('Diagnostics cycle failed')
                error_delay = min(error_delay * 2, 3600)
            time.sleep(error_delay)


def main():
    parser = argparse.ArgumentParser(description='123\\SmartBMS diagnostics service')
    parser.add_argument('--url', default=UPLOAD_URL, help='upload URL')
    parser.add_argument('--state-dir', default=STATE_DIR)
    parser.add_argument('--log-root', default=LOG_ROOT)
    parser.add_argument('--once', action='store_true', help='upload once now and exit, without following the kernel log')
    parser.add_argument('--dry-run', metavar='FILE', help='write the upload text to FILE instead of sending it; the state is not changed')
    args = parser.parse_args()

    logging.basicConfig(format='%(levelname)s:%(message)s', level=logging.INFO, stream=sys.stdout)

    def on_sigterm(signum, frame):
        logging.warning('Stopped by SIGTERM (service stopped or system shutdown)')
        sys.exit(0)
    signal.signal(signal.SIGTERM, on_sigterm)

    os.makedirs(args.state_dir, exist_ok=True)
    diagnostics = Diagnostics(args)
    if args.once:
        diagnostics.upload('manual', time.time())
        return

    t = threading.Thread(target=kernel_thread, args=(args.state_dir,), daemon=True)
    t.start()
    diagnostics.run()


if __name__ == '__main__':
    main()
