# Diagnostics without SSH access

Status: route 2 below is built and has run on GX devices since 2026-12-08, installed through PackageManager from the `diagnostics` branch. What is still open is at the end.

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
| Serial thread hangs (from v1.16.1) | `Serial thread has not run for 10 seconds, exiting for a restart`, then the next start line | none needed |
| USB gone (unplugged or interference) | `Stopped by SIGTERM: /dev/ttyUSB<n> is gone (USB disconnected)` or `Serial port /dev/ttyUSB<n> lost (...)`, then the next start line once the device is back | kernel: `USB disconnect`; manager and systemcalc: `ttyUSB<n> disappeared from the dbus`; serial-starter: `Start service` when it comes back |
| Stopped by `svc` or a reboot | `Stopped by SIGTERM (service stopped or system shutdown)`, then the next start line | boot line, or nothing |
| No valid packet for 5 seconds (from v1.16.1) | `No valid data from the BMS for 5 seconds, reopening /dev/ttyUSB<n>`, later `Valid data from the BMS again, <t> seconds after reopening the port (<n> reopens in this gap)`; no restart | none |
| BMS sends no data, USB fine | `Serial comm error` after 20 seconds (from v1.16.1: `... since the start` at the first update when no valid data came in yet), later `Serial comm restored`; no restart | manager: `excluded BMSes: 1`, later `excluded BMSes: 0` |
| BMS has sent no valid data since the worker started, USB fine (up to v1.16) | a traceback that ends in `TypeError: unsupported operand type(s) for *: 'NoneType' and 'int'`, about 8 seconds after each start line, and a new start every 10 to 12 seconds | serial-starter: nothing |

The two SIGTERM rows were seen on a GX on 2026-12-04, with an unplugged cable and with `svc -t`. serial-starter's udev rule stops the worker with a SIGTERM as soon as the tty disappears, before the worker notices anything itself, and the handler tells the two causes apart by checking whether the device node still exists (details in [When the USB link drops](architecture.md#when-the-usb-link-drops)). The other rows come from the code. Up to v1.15 neither SIGTERM line exists, so a USB drop and an `svc -d` look the same there: only the next start line.

The manager logs `Stopped by SIGTERM (service stopped or system shutdown)` too when it is stopped from outside, and a traceback when it crashes.

The `TypeError` row is a bug, seen in a diagnostics upload on 2026-12-08. See [Worker crash loop when the BMS sends no valid data](open-points.md#worker-crash-loop-when-the-bms-sends-no-valid-data).

The kernel does not tell a physical unplug apart from an interference drop: both give `USB disconnect`. The timeline does. After an interference drop the device often attaches again within seconds without anyone touching it, sometimes after kernel errors such as `error -71`. And the kernel lines are only kept in the ring buffer until the next reboot (see [When the USB link drops](architecture.md#when-the-usb-link-drops)), so they are lost exactly when the customer had to restart the GX. A diagnostics build therefore has to copy USB and FTDI kernel lines into a log of its own as they happen.

## What is known

- Up to v1.15 the worker log shows almost nothing of the worker's own events. The switch to Python logging fixes that and must be part of any diagnostics build (see [Reading the logs](install-and-update.md#reading-the-logs)).
- PackageManager keeps a typed branch (see [install-and-update.md](install-and-update.md#packagemanager-updates-from-github)). A customer on a diagnostics branch stays there, and gets no updates from `latest`, until they type `latest` again and press Download.
- Our logs are small. multilog keeps at most about 100 kB per service (`s25000 n4`), so they cover a long period only when the services log little.
- serial-starter logs `Start service smartbms-dbus.ttyUSB<n>` each time it starts a worker: when a tty appears, and after its own start line `*** starting serial-starter ***`. At boot that start line is followed by `Create daemontools service ...` for every tty. When only serial-starter restarts (for example when `setup` restarts it), it creates no service, or only one that is new. So in the serial-starter log alone, a start line with `Create` lines for every tty is a boot, and a `Start service` line without a start line shortly before it is a tty that disappeared and came back. serial-starter logs nothing when a tty disappears, and nothing when daemontools restarts a worker that crashed: a crash loop only shows in the worker log. Seen in `serial-starter.sh` and its log on Venus OS v3.90-beta5, and in an upload from v3.86 (December 2026).
- The manager logs `Managed BMS count changed. Total connected BMSes: 1 excluded BMSes: 1 Total managed BMSes: 0` when a BMS stays on D-Bus but drops out of its calculation, and the same line with `excluded BMSes: 0` when it is back. It counts a BMS as excluded when its custom name starts with `*` or when it publishes no cell count. A bank with fewer cells in series than the others is not managed either, but it is not counted in this line. A worker clears its values, the cell count included, while it has a serial communication alarm (no valid data from the BMS for 20 seconds) or a cell communication alarm. Up to v1.15 the worker logs neither, so this manager line is the only trace; from v1.16 the worker logs `Serial comm error` for the first.
- Tools on Venus OS v3.90-beta5: `curl`, `wget`, `zip`, `tar`, `openssl`, util-linux `dmesg`, a readable `/dev/kmsg`, and Python 3.12 with `ssl`, `urllib.request` and `http.client`. There is a CA bundle, so HTTPS with certificate checks should work. There is no `mail` or `sendmail`. Older Venus OS versions (we support from v2.8) have not been checked; Python's `urllib` is the safer choice than `curl`.
- `get-unique-id` (also `/Device/UniqueId` on `com.victronenergy.platform`) gives the 12 character id that VRM shows as the VRM Portal ID. The customer can read it in the GUI, so support can find their logs with it.
- Since 2022 the manager has a commented-out line for a `BufferingSMTPHandler` that mails the log to Albertronic. It was never built. Mail is not an option anyway: SMTP credentials cannot be kept secret in a public repo.

## Route 1: no code, limited use

PackageManager's settings backup to USB or SD zips all of `/data/log` (which includes our logs) into `logs.zip` next to the backup, unless "settings only" is chosen. Seen in the source of SetupHelper v9.4; the GUI flow has not been tried yet. Customers usually have no USB stick or SD card in their GX, so this only helps when someone is on site. It also misses the kernel lines from before the last reboot.

VRM needs no code either. VRM records the values of battery services, including the 123\SmartBMS Manager. If the customer adds us as a user of their installation, we can see when a battery service dropped out and the history of voltages, currents and SoC. It does not show log lines.

## Route 2: a diagnostics build that uploads logs

Built in December 2026: the service on the GX (`diagnostics/`) and the receiving script for the server (`server/upload.php`). Tested with fake logs and a mock server on a PC. On a GX with Venus OS v3.90-beta5 on 2026-12-07 it ran as a dry run and for a short time without the flag file: it copied the kernel lines, did not copy them twice after a restart, and did not upload.

On 2026-12-08 PackageManager downloaded the `diagnostics` branch and `setup` installed it (Download, then Install) on that GX and on an Ekrano GX with Venus OS v3.86 and SetupHelper v9.7. On both the service started and its first upload arrived on the server.

`upload.php` is on 123electric.eu since 2026-12-07. Tested from a PC that day: it refused a GET, a missing token, a bad device id, a body that is not gzip, broken gzip and an empty body with the expected status codes, and stored a test upload (HTTP 200). The default storage folder was created next to `public_html`, the web root of that host, and does not answer over the web. The script's folders give 403 without a file listing. The same day the GX above sent one real upload, started by hand with `--once`: over HTTPS through Cloudflare, with the certificate checked against the GX's own CA bundle, 24 kB gzipped, stored unchanged.

### Switching it on and off

The customer types the branch `diagnostics` in PackageManager, presses Download and Install, and later types `latest` again and presses Download and Install. Choosing the branch is the customer's explicit consent.

This is the existing 123SmartBMS-Venus package with another branch, not a separate package to add. It only needs the GUI (Settings > Package Manager > Active packages > 123SmartBMS-Venus), no SSH. That matters: support can often only see and change a customer's system through the GUI, for example through VRM's Remote Console. Anything a customer has to do for diagnostics must stay possible from the GUI.

The code lives in `main` and so in every release, switched off. The `diagnostics` branch is `latest` plus one commit that adds the empty flag file `diagnostics/enabled` and sets `version` to the release with `-diagnostic` added, for example `v1.16-diagnostic`. On `setup install`:

- With the flag file, `setup` installs the daemontools service `smartbms-diagnostics`. It needs SetupHelper v5.0 or later, because older versions ignore the service folder argument of `installService` and would install the manager's service folder under this name, so a second manager would run. `installService` has taken that argument since SetupHelper v4.39; it was checked in the v5.0, v6.0 and v9.4 sources.
- Without it, `setup` removes the service and its state folder `/data/var/lib/smartbms-diagnostics`. Switching diagnostics on again later starts a new period of 30 days. It only calls `removeService` when the service exists, because SetupHelper's `removeService` also rewrites its installed services list with `grep -v ... | tee` on the same file.

PackageManager ignores text after a hyphen (see [PackageManager updates from GitHub](install-and-update.md#packagemanager-updates-from-github)), so `v1.16-diagnostic` counts as exactly `v1.16`. As both numbers are equal, PackageManager neither downloads nor installs by itself in either direction, and the customer has to press Download and Install both times. The GUI allows both when the versions are equal (`downloadOk` and `installOk` in `PageSettingsPackageEdit.qml`). The next diagnostics build, `v1.17-diagnostic`, is newer, so systems still on the `diagnostics` branch get it through automatic download. A second diagnostics build on the same release, `v1.16-diagnostic2`, counts as v1.16.2: newer than `v1.16`, older than `v1.17`. A patch release `v1.16.1` gets the diagnostics build `v1.16.1-diagnostic`, which is newer than `v1.16-diagnostic`.

If the customer types `latest` and presses Download but not Install, the old service keeps running from the new package folder. The service checks the flag file before every upload, so it stops uploading as soon as the package without the flag is in place.

Because customers forget to switch back, uploading stops by itself 30 days after the service first ran with a set clock (long enough to catch a rare drop), and the server can stop it earlier with HTTP 410.

### On the GX: a separate diagnostics service

A small daemontools service of its own, not part of the worker or the manager:

- The manager calculates the charge and discharge limits that DVCC applies. A hanging HTTP request, a full disk or a bug in the diagnostics code must never touch that path. The prototype in `archive/main-2024-08`, which added features to these scripts, made systems crash at random.
- One service covers all logs at once, also those of other services, instead of one copy per worker.

What `smartbms_diagnostics.py` does:

- A thread follows `/dev/kmsg` and writes every kernel line that mentions `usb`, `ftdi`, `ehci` or `ohci` to its own log `/var/log/smartbms-diagnostics`, as `INFO:KERNEL [<seconds since boot>] <message>`. After a reboot it starts at the beginning of the kernel buffer, so the USB lines of the boot are copied too. It remembers the boot id and the last record number in `kmsg.json` in its state folder, so a restart of the service does not copy lines twice.
- Every 30 seconds it checks the multilog folders `123SmartBMS-Venus`, `smartbms-dbus.ttyUSB*` and its own folder under `/var/log` for new lines. A folder is only read when its files changed. multilog lines start with a TAI64N label that sorts as text, so the label of the last line sent per folder, kept in `state.json`, is enough to find new lines. A rotated file is named after the time it was closed, so rotated files older than that label are skipped.
- Any new line of the manager or a worker starts an upload, and so does a new kernel line in its own log. Its own messages, such as "Uploaded", do not. Our services log almost nothing while all is well: on a GX between 2026-10-09 and 2026-12-04 the manager logged nothing on most days, so a quiet system sends nearly nothing.
- The upload goes 3 minutes after the first new line, so it also shows what followed, such as the converter coming back. Two event uploads are at least 10 minutes apart. Without events it sends a sign of life once a day. At most 30 uploads in 24 hours, because some systems are on a metered 4G connection. A crash loop (the manager failing every second) gives an upload every 10 minutes of about 1200 lines, which gzip compresses well.
- An upload sends all new lines of the folders above, plus those of `serial-starter` and `dbus-systemcalc-py` as context, and a snapshot of the system (see [Privacy](#privacy)). At most the newest 2000 lines per folder; the header of a section says how many were left out. Log times are converted to UTC text on the GX. The first upload, 3 minutes after the service first starts, sends what the logs still hold from before, so support sees the history that led to the request.
- Venus OS writes a line like `*** Venus OS v3.90-beta5 booted (0) ***` into every multilog folder at boot. Folders of ttys that are no longer in use hold little else: on a GX in December 2026, five old worker folders held 1046 such lines each. So boot lines are only sent in the manager's section. With that, the first upload on that GX, with logs going back to 2022, was 227 kB of text and 24 kB gzipped. Building it took 14 seconds, mostly for the `dbus` calls.
- The upload is one gzipped text file in an HTTPS POST to `UPLOAD_URL` at the top of the script, with the headers `X-Device-Id` (the VRM Portal ID from `get-unique-id`, or the MAC address of `eth0`) and `X-Diag-Token`. It only uses Python's standard library. Timeouts are 30 seconds. After a failure it tries again after 5, 15 and 30 minutes, then every hour; after HTTP 429 after an hour. The "last sent" labels only move after a successful upload, so nothing is lost while the GX is offline.
- Uploads only start once the clock is past 2024-01-01, since the clock may not be set right after a boot. The 30 days count from that moment.
- It logs `Stopped by SIGTERM (service stopped or system shutdown)` like the other services. An error in a cycle is logged and the next try waits twice as long, up to an hour, so the service does not fill its own log.

To see what an upload would contain without sending anything or changing any state (also on a GX without the flag file):

```sh
python3 /data/123SmartBMS-Venus/diagnostics/smartbms_diagnostics.py --once --dry-run /tmp/diagnostics.txt --state-dir /tmp/diagnostics-state
```

`--url` sends to another address, for example a test receiver.

### On the server

`server/upload.php` (PHP 7.0 or later) stays out of the GitHub archive. To put it on 123electric.eu:

1. Upload it to `<web root>/123smartbms-venus/diagnostics/`, so that it answers at the URL in `UPLOAD_URL`: `https://123electric.eu/123smartbms-venus/diagnostics/upload.php`. The folder is named after the package because it serves only this package.
2. The uploads go to a folder outside the web root. By default that is `123smartbms-venus-diagnostics` three levels above the script, so next to the web root when the script is in the folder above. The script creates it. Another folder goes in a `config.php` next to the script: `<?php return ['storage_dir' => '/path/to/folder'];`. The same file can change the other settings at the top of `upload.php`.
3. 123electric.eu runs behind Cloudflare (seen in the response headers on 2026-12-07), without bot detection at that time. If bot detection is switched on later, it may answer a POST from a GX with a challenge page (HTTP 403 or 503) instead of passing it on. Then add a Cloudflare rule that skips it for the upload URL, or move the script to a subdomain without bot detection.
4. Test it from a PC with a made-up device id, then delete that folder again:

```sh
echo test | gzip | curl -s -X POST -H "X-Diag-Token: 123SmartBMS-Venus-diagnostics" -H "X-Device-Id: 000000000000" -H "Content-Type: application/gzip" --data-binary @- https://123electric.eu/123smartbms-venus/diagnostics/upload.php
```

What the script does:

- It accepts only POST requests with the token header, a device id of 12 hex characters and a gzip body that unpacks. A body is at most 1 MiB gzipped and 16 MiB unpacked.
- It stores the body unchanged as `<storage>/<device id>/<UTC date>-<UTC time>-<random>.txt.gz`, with a name it makes up itself. Nothing from the request ends up in a path except the checked device id.
- Limits: 60 requests per hour per IP address and 5 MiB per device per UTC day, both answered with 429. Behind Cloudflare the client address comes from `CF-Connecting-IP`. That header can be forged when the server is reached directly, which only gets around the limit per IP address. The rate limit files hold a hash of the address, not the address.
- A device id in `stopped-devices.txt` in the storage folder (one per line) gets 410 Gone, and that GX stops uploading for good.
- On about one in 20 uploads it deletes uploads older than 90 days, so no cron job is needed.
- There is no limit on the total size of all uploads. Real GXes stay small (see the limits above and on the GX), but the token is public, so someone could send uploads with made-up device ids: up to about 1.4 GB a day per IP address. Decided on 2026-12-07 not to add a total limit for now. Add one if that ever happens.
- If `mail_to` is set, it sends a short mail when an upload contains a Python traceback. Off by default.
- If the storage folder ends up inside the web root after all, the script writes a `.htaccess` that denies all access (Apache only).

Support reads the uploads over FTP or SFTP. They are gzipped text: 7-Zip opens them on Windows, `zcat` elsewhere. There is no web page to view them, so log content can never run as HTML or script in a browser.

Each GX has its own folder, named after its VRM Portal ID, and the first lines of every upload repeat it (`Device: <id>`). The server knows no names. To find a customer's uploads, support needs that customer's VRM Portal ID: the GX shows it in its VRM settings, and VRM shows it for each installation, so support can also read it through Remote Console or VRM. The instructions for customers should ask them to send it when they switch diagnostics on.

### Privacy

An upload contains:

- New lines of our logs (manager, workers, the diagnostics log with the USB kernel lines) and of the Venus OS logs `serial-starter` and `dbus-systemcalc-py`.
- Versions of Venus OS, the package and SetupHelper, the GX model, uptime, boot id, load, free memory and free space on `/data`.
- `svstat` of our services and serial-starter, and per `ttyUSB` the udev properties `DEVPATH`, `ID_MODEL`, `ID_SERIAL_SHORT` (the serial number of the cable), `ID_VENDOR_ID`, `ID_MODEL_ID` and `VE_SERVICE`.
- All D-Bus values of every battery service (also batteries that are not ours), the DVCC values of `com.victronenergy.system` (`/Control`, `/Dc/Battery`, `/ActiveBmsService`, `/ActiveBatteryService`), the `/Alarms` of each Multi and the notifications of `com.victronenergy.platform`.
- The VRM Portal ID. The server also sees the IP address of the GX; the upload script only keeps a hash of it, but the web server's own access log may keep the address.

It is opt-in. Before the `diagnostics` branch goes public, the README and the release notes of that branch must say what is sent, where to, and how long it is kept (90 days on the server, uploads stop after 30 days).

### Releasing a diagnostics build

After each release that moves `latest` (see [Releasing a new version](install-and-update.md#releasing-a-new-version)):

```bash
git switch -C diagnostics latest
touch diagnostics/enabled
echo -n "v1.17-diagnostic" > version   # the new release with -diagnostic added
git add diagnostics/enabled version
git commit -m "Diagnostics build v1.17-diagnostic"
git push -f origin diagnostics
```

`diagnostics` is a branch, not a tag. It is rebuilt on every release, so pushing it needs `-f`. The worker and manager keep the release's own version number in `/Mgmt/ProcessVersion`.

The first diagnostics build, `v1.16-diagnostic`, was made on 2026-12-07 on top of `main`, before `latest` was moved to v1.16. GitHub names the folder in the branch archive `123SmartBMS-Venus-diagnostics`. That does not matter: a GitHub download in PackageManager takes the first folder with a `version` file and moves it to `/data/123SmartBMS-Venus`. The lists of accepted and rejected name endings in `PackageManager.py` (SetupHelper v9.4) only apply to package names and to archives on USB or SD.

### Possible extension: fixed read-only commands on request

Remote shell access would be handy for support, but sending logs is less invasive (see below). A middle ground: the server's reply to an upload may name actions from a fixed list in our code, such as "send the full `dmesg`", "send `svstat` of all services" or "send all values of `com.victronenergy.system`". The GX runs only those, read-only, and sends the result with the next upload. The server can never make it run anything else, so a compromised server can at most ask for more read-only data.

### Not chosen

- An outbound SSH tunnel to our server, so that we can log in and run commands. It would be the most convenient for support, but it gives us a root shell on systems that control batteries and inverters, and it would be a standing attack path if the server or key were ever compromised. Venus OS has such a tunnel for Victron's own remote support; we should not build our own.
- Upload code inside each worker and the manager. See the reasons above.

## Still to find out

- Whether Download and Install in the GUI work as the source says when the versions are equal (`v1.16` installed, `v1.16-diagnostic` downloaded, and back).
- Whether the service works on older Venus OS versions. It needs Python 3.5 or later and a CA bundle that still trusts the server's certificate. Not checked below Venus OS v3.90-beta5.
- What the manager does when a BMS is gone for more than 60 seconds: whether it drops the BMS and picks it up again cleanly.
- Whether a converter can come back under a different `ttyUSB<n>` after a drop, and whether a replug cures the stuck port described in [Two kinds of interference drop](architecture.md#two-kinds-of-interference-drop).

## Open decisions

Decided on 2026-12-07: the endpoint is `https://123electric.eu/123smartbms-venus/diagnostics/upload.php`, a GX stops uploading after 30 days, and the server keeps logs for 90 days. Versions of a diagnostics build are named like `v1.16-diagnostic`.

- Whether the server mails support on a traceback (`mail_to` in `upload.php`, off by default).
