# Diagnostics without SSH access (proposal)

Status: proposal from December 2026. Nothing of the upload route is built yet; the open decisions are at the end.

## What we want to learn

Above all: why a worker or the manager restarted. Two kinds of cause matter:

- A Python exception in our code. Then we want the traceback, so we can fix it.
- A serial or USB problem. Either the cable was unplugged, or the USB link dropped because of electromagnetic interference while the cable stayed in (see [When the USB link drops](architecture.md#when-the-usb-link-drops)). Then we want to know whether the link came back by itself, and how long it took.

The logs have to make the difference visible without SSH access to the customer's GX.

## Telling restart causes apart

| Cause | Worker log (after the switch to Python logging) | Other evidence |
|---|---|---|
| Bug in the timer code | velib's `exit_on_error` line and a traceback | none needed |
| Bug in the serial thread | `Fatal exception in serial thread` and a traceback | none needed |
| USB gone (unplugged or interference) | `Stopped by SIGTERM: /dev/ttyUSB<n> is gone (USB disconnected)` or `Serial port /dev/ttyUSB<n> lost (...)`, then the next start line once the device is back | kernel: `USB disconnect`; manager and systemcalc: `ttyUSB<n> disappeared from the dbus`; serial-starter: `Start service` when it comes back |
| Stopped by `svc` or a reboot | `Stopped by SIGTERM (service stopped or system shutdown)`, then the next start line | boot line, or nothing |
| BMS sends no data, USB fine | `Serial comm error` after 20 seconds, later `Serial comm restored`; no restart | none |

The two SIGTERM rows were seen on a GX on 2026-12-04, with an unplugged cable and with `svc -t`. serial-starter's udev rule stops the worker with a SIGTERM as soon as the tty disappears, before the worker notices anything itself, and the handler tells the two causes apart by checking whether the device node still exists (details in [When the USB link drops](architecture.md#when-the-usb-link-drops)). The other rows come from the code. Up to v1.15 neither SIGTERM line exists, so a USB drop and an `svc -d` look the same there: only the next start line.

The manager logs `Stopped by SIGTERM (service stopped or system shutdown)` too when it is stopped from outside, and a traceback when it crashes.

The kernel does not tell a physical unplug apart from an interference drop: both give `USB disconnect`. The timeline does. After an interference drop the device often attaches again within seconds without anyone touching it, sometimes after kernel errors such as `error -71`. And the kernel lines are only kept in the ring buffer until the next reboot (see [When the USB link drops](architecture.md#when-the-usb-link-drops)), so they are lost exactly when the customer had to restart the GX. A diagnostics build therefore has to copy USB and FTDI kernel lines into a log of its own as they happen.

## What is known

- Up to v1.15 the worker log shows almost nothing of the worker's own events. The switch to Python logging fixes that and must be part of any diagnostics build (see [Reading the logs](install-and-update.md#reading-the-logs)).
- PackageManager keeps a typed branch (see [install-and-update.md](install-and-update.md#packagemanager-updates-from-github)). A customer on a diagnostics branch stays there, and gets no updates from `latest`, until they type `latest` again and press Download.
- Our logs are small. multilog keeps at most about 100 kB per service (`s25000 n4`), so they cover a long period only when the services log little.
- serial-starter logs `Create daemontools service smartbms-dbus.ttyUSB<n>` and `Start service ...` when a cable appears. It logs nothing when one disappears.
- Tools on Venus OS v3.90-beta5: `curl`, `wget`, `zip`, `tar`, `openssl`, util-linux `dmesg`, a readable `/dev/kmsg`, and Python 3.12 with `ssl`, `urllib.request` and `http.client`. There is a CA bundle, so HTTPS with certificate checks should work. There is no `mail` or `sendmail`. Older Venus OS versions (we support from v2.8) have not been checked; Python's `urllib` is the safer choice than `curl`.
- `get-unique-id` (also `/Device/UniqueId` on `com.victronenergy.platform`) gives the 12 character id that VRM shows as the VRM Portal ID. The customer can read it in the GUI, so support can find their logs with it.
- Since 2022 the manager has a commented-out line for a `BufferingSMTPHandler` that mails the log to Albertronic. It was never built. Mail is not an option anyway: SMTP credentials cannot be kept secret in a public repo.

## Route 1: no code, limited use

PackageManager's settings backup to USB or SD zips all of `/data/log` (which includes our logs) into `logs.zip` next to the backup, unless "settings only" is chosen. Seen in the source of SetupHelper v9.4; the GUI flow has not been tried yet. Customers usually have no USB stick or SD card in their GX, so this only helps when someone is on site. It also misses the kernel lines from before the last reboot.

VRM needs no code either. VRM records the values of battery services, including the 123\SmartBMS Manager. If the customer adds us as a user of their installation, we can see when a battery service dropped out and the history of voltages, currents and SoC. It does not show log lines.

## Route 2: a diagnostics build that uploads logs

### Switching it on and off

The customer types the branch `diagnostics` in PackageManager, presses Download and Install, and later types `latest` again. Choosing the branch is the customer's explicit consent.

To keep that branch easy to maintain, the upload code lives in `main` (and so in every release), switched off. The `diagnostics` branch is `latest` plus one small commit that switches it on, for example a flag file. On every release that commit is put on top of the new `latest`, with a version number that lets diagnostics systems update as well. How PackageManager compares such a version with `latest`, and whether Install works when the versions are equal, still has to be tried.

Because customers forget to switch back, uploading stops by itself 30 days after the diagnostics build was installed (long enough to catch a rare drop), and the server can stop it earlier with a reply such as HTTP 410.

### On the GX: a separate diagnostics service

A small daemontools service of its own, installed by `setup` only when the flag is on. It does not run inside the worker or the manager. Reasons:

- The manager calculates the charge and discharge limits that DVCC applies. A hanging HTTP request, a full disk or a bug in the diagnostics code must never touch that path. The prototype in `archive/main-2024-08`, which added features to these scripts, made systems crash at random.
- One service covers all logs at once, also those of other services, instead of one copy per worker.

What it does:

- It follows the kernel log (`/dev/kmsg`) and writes every USB and FTDI line to its own multilog log, so those lines survive a reboot.
- It watches our logs for new lines. When a start line, a boot line, an `ERROR`, `CRITICAL` or traceback appears, it uploads within a few minutes: the new lines of our logs, of its kernel log and of `serial-starter`. Otherwise it only sends a short sign of life once a day. multilog lines start with a TAI64N timestamp that sorts as text, so remembering the last timestamp per log in a small state file under `/data` is enough to send only new lines.
- Each upload carries a short state snapshot: Venus OS and package version, uptime, `svstat` of our services, which `ttyUSB<n>` exist, and the values of the manager and the workers.
- The data goes gzipped in one HTTPS POST to our server, with the device id, package version and Venus OS version in the request. Timeouts are short, and when the GX is offline it tries again later.
- The volume per day must stay small, because some systems are on a metered 4G connection. With event-driven uploads a quiet system sends almost nothing.

### On the server

A PHP script on 123electric.eu, which runs PHP, for example `/diag/upload.php`. Whether that host can store the uploads outside the web root still has to be checked. Requirements:

- Store uploads outside the web root, per device id, under file names the script makes up itself. Never use names or paths from the request.
- Accept only a device id of 12 hex characters, a gzip body, and a size limit per request and per device. Rate-limit per IP address.
- Any token in the uploader is public, because the repo is public. It keeps casual noise out, nothing more. The checks above are the real protection.
- Delete logs after 90 days.
- Support reads the logs over SFTP, or through a page behind a login that serves them as `text/plain` download, so log content can never run as HTML or script in a browser.
- Optional: a mail to support when an upload contains a traceback, so a crash is noticed without anyone looking.

### Privacy

The upload contains the VRM Portal ID, the serial number of the cable, battery data, and the IP address the server sees. It is opt-in, but the README and the release notes of the diagnostics branch must say what is sent, where to, and how long it is kept.

### Possible extension: fixed read-only commands on request

Remote shell access would be handy for support, but sending logs is less invasive (see below). A middle ground: the server's reply to an upload may name actions from a fixed list in our code, such as "send the full `dmesg`", "send `svstat` of all services" or "send all values of `com.victronenergy.system`". The GX runs only those, read-only, and sends the result with the next upload. The server can never make it run anything else, so a compromised server can at most ask for more read-only data.

### Not chosen

- An outbound SSH tunnel to our server, so that we can log in and run commands. It would be the most convenient for support, but it gives us a root shell on systems that control batteries and inverters, and it would be a standing attack path if the server or key were ever compromised. Venus OS has such a tunnel for Victron's own remote support; we should not build our own.
- Upload code inside each worker and the manager. See the reasons above.

## Still to find out

- How PackageManager handles the version of a diagnostics build compared with `latest`.
- What the manager does when a BMS is gone for more than 60 seconds: whether it drops the BMS and picks it up again cleanly.
- Whether a converter can come back under a different `ttyUSB<n>` after a drop, and whether a replug cures the stuck port described in [Two kinds of interference drop](architecture.md#two-kinds-of-interference-drop).

## Open decisions

Decided on 2026-12-07: the endpoint runs on 123electric.eu, a GX stops uploading after 30 days, and the server keeps logs for 90 days.

- Who builds and maintains the server script.
- Whether the server mails support on a traceback.
