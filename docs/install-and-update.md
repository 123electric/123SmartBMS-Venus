# Install and update

How the package gets onto a GX device and stays installed. Unless noted otherwise, everything here was checked against the actual scripts: Venus OS `update-data.sh` and SetupHelper v9.4.

## What setup does

`setup` is a SetupHelper install/uninstall script. It sources `/data/SetupHelper/HelperResources/IncludeHelpers`.

On install:

- Adds the udev rule (`ENV{VE_SERVICE}="smartbms"`) to `/etc/udev/rules.d/serial-starter.rules` and `service smartbms smartbms-dbus` to `/etc/venus/serial-starter.conf`. Both go through `updateActiveFile`, so uninstall can restore the originals with `restoreActiveFile`.
- Copies `workerService/` to `/opt/victronenergy/service-templates/smartbms-dbus`.
- Installs the manager service (`installService`).
- Installs the diagnostics service `smartbms-diagnostics` when the flag file `diagnostics/enabled` exists, and otherwise removes it with its state. See [diagnostics.md](diagnostics.md#switching-it-on-and-off).
- Removes legacy paths: `/data/smartbms`, `/data/smartbms-venus`, and the old lines in `/data/rc.local` and `/data/rcS.local`.
- From Venus OS v2.90~3 no reboot is needed: it stops the SmartBMS ttys, clears the serial-starter cache `/data/var/lib/serial-starter`, runs `udevadm trigger --action=add` and `svc -t /service/serial-starter`, and starts the ttys again. On older versions it asks for a reboot.
- An install or update therefore restarts the manager and the workers, and the system has no limits for a short time. On a GX with Venus OS v3.90-beta5 (2026-12-08, v1.16.1-diagnostic through PackageManager) that took about 15 seconds, from the start of `setup` until the manager managed the BMS again. That is well within the 4 minutes before the Multi raises alarms (see [Time budget when BMS data stops](architecture.md#time-budget-when-bms-data-stops)).

Uninstall restores both files, removes the service template, the manager service and the diagnostics service, and restarts serial-starter.

## Venus OS updates

Venus OS has two rootfs partitions and image-based updates. The rootfs is mounted read-only in normal operation, and a firmware update or reinstall overwrites it completely. Only `/data` is kept, which is why the package itself lives in `/data/123SmartBMS-Venus`. Everything `setup` changes in `/etc` and `/opt` has to be applied again after a Venus OS update. SetupHelper does that with a reinstall.

To reinstall the same Venus OS image (handy to test the reinstall-after-update path):

```bash
/opt/victronenergy/swupdate-scripts/check-updates.sh -update -force
```

## Blind install from USB stick or SD card

Source: `meta-venus/recipes-core/initscripts/files/update-data.sh` in `victronenergy/meta-victronenergy`.

At boot the script looks on `/media/*` for `venus-data.{tar.gz,tgz,zip}` and `venus-data-*.{tar.gz,tgz,zip}`. A dot as separator (`venus-data.something.tgz`) does not match. A hyphen does.

For each archive:

```sh
tar xzf "$archive" -C "$tmp" rc            # 1. only rc/ to a temp folder
sh "$tmp/rc/pre-hook.sh" || return         # 2. non-zero exit: the archive is NOT extracted
tar xzf "$archive" -C /data --exclude rc   # 3. everything else to /data
sh "$tmp/rc/post-hook.sh" success          # 4. or "extraction-failed"
```

**Pitfall:** step 1 asks for the member `rc` literally. If the paths in the archive start with `./` (`./rc/pre-hook.sh`), tar finds nothing and the pre- and post-hook are skipped, but step 3 still extracts the rest to `/data` (the exclude matches on every path component). Symptom: the files are in `/data`, but SetupHelper is never installed. The `./` prefix comes from `tar -czf archive.tgz .`.

### SetupHelper blind install

Archive layout: `SetupHelper-blind/` (a full SetupHelper), `rc/` (`pre-hook.sh`, `post-hook.sh`, `blindInstall.sh`, `SetupHelperVersion`, `rcS.localForUninstall`) and our `123SmartBMS-Venus/`. The `rc/` files are identical to `SetupHelper-blind/blindInstall/`.

- `pre-hook.sh` compares `rc/SetupHelperVersion` with `/etc/venus/installedVersion-SetupHelper`. If the same SetupHelper version is already installed, it exits non-zero and the whole archive is skipped (see [open-points.md](open-points.md)).
- `post-hook.sh` starts `blindInstall.sh` in the background. That waits until `com.victronenergy.settings` is on D-Bus, moves `/data/SetupHelper-blind` to `/data/SetupHelper` and runs `setup install auto`.
- After that, PackageManager adds packages in `/data` automatically (`AddStoredPackages`) when the folder has a `setup` and a `version` starting with `v`, the name is not in `rejectNames`, and the name contains none of the `rejectStrings` (among others `-blind`, `-test`, `-beta`, `-temp`, `-debug`, `-latest`, `-main`, `-current`, `-0` to `-9`, and spaces). `123SmartBMS-Venus` passes. Never rename the package folder with such a suffix.
- `ONE_TIME_INSTALL` in the package folder makes PackageManager install the package once, even when auto-install is off. The file is removed afterwards. It is not in the repo; it is added to `123SmartBMS-Venus/` when the blind-install archive is built.

### Building the blind-install archive

From the staging folder:

```bash
tar -czf ../venus-data-123SmartBMS.tgz --owner=root --group=root SetupHelper-blind 123SmartBMS-Venus rc
tar -tzf ../venus-data-123SmartBMS.tgz | head   # paths must start with rc/ or SetupHelper-blind/, not ./
```

Fill the package folder in the staging folder from git, so it gets the same files as a GitHub download (`export-ignore` applies):

```bash
git archive --prefix=123SmartBMS-Venus/ latest | tar -x -C staging
```

## PackageManager updates from GitHub

PackageManager downloads `https://github.com/<gitHubUser>/<package>/archive/<branch>.tar.gz`. Here that is `123electric/123SmartBMS-Venus` with ref `latest` from `gitHubInfo`. It extracts the archive to `/data/PmDownloadTemp`, takes the first folder that contains a `version` file, renames the existing `/data/123SmartBMS-Venus` out of the way and moves the new folder in its place. So the package folder is replaced as a whole.

- **Automatic downloads:** if the branch starts with `v` (a version tag), PackageManager downloads when the GitHub version differs from the stored version. For any other branch, such as `latest`, it only downloads when the GitHub version is newer.
- **Manual download:** in the GUI (Settings > Package Manager > Active packages > the package) the branch can be changed and the Download button works whenever GitHub returns a valid version, also when it is not newer. This is the way to try out a test branch on a device. Set the branch back to `latest` afterwards. A system that stays on a test branch gets no updates from `latest`, and none at all once that branch is deleted on GitHub.

From `PackageManager.py` (SetupHelper v9.4) and tests on a GX:

- The user and branch per package are D-Bus settings, `/Settings/PackageManager/<n>/GitHubUser` and `/GitHubBranch`, so a typed branch survives a reboot. They are only reset when PackageManager is reinitialized. To read them on a device: `dbus -y com.victronenergy.settings /Settings/PackageManager/1/GitHubBranch GetValue` (the number differs per system; `/PackageName` tells which package it is).
- `gitHubInfo` is only read when a package is added to the list. For a package that is already in the list it is ignored. So a test branch can keep `gitHubInfo` at `123electric:latest`, and installing it does not switch the branch setting back. Confirmed on a GX: the branch `docs-test` typed on 2026-10-09 was still set on 2026-12-04, after several reboots.
- PackageManager reads the GitHub version from `https://raw.githubusercontent.com/<user>/<package>/<branch>/version`. It refreshes about every 10 minutes, and sooner after the user or branch is changed.
- With auto-install on, PackageManager installs the downloaded version whenever it differs from the installed one. It runs `setup` with the action and `runFromPm`. Exit code 123 asks for a reboot, 124 for a GUI restart.
- Consequence for a test branch: a system stays on that branch until someone types `latest` again and presses Download, because `latest` is usually not newer than the test version.
- "Newer" comes from `VersionToNumber`, which reads up to three numbers: `v1.16.1` is newer than `v1.16` and older than `v1.17`, so a patch release such as `v1.16.1` reaches `latest` systems automatically. Text after a hyphen is ignored (`v1.16.1-diagnostic` counts as `v1.16.1`). A `~`, `b`, `a` or `d` between digits marks a pre-release, which counts as older than the release (`v1.17~1` is older than `v1.17`). Each number must stay below 10000.

### Releasing a new version

Customers stay on `latest`, the ref from `gitHubInfo`, unless they type another branch themselves. `latest` is a lightweight tag, not a branch. For each stable release it is force-moved to the release commit, next to an annotated version tag (`v1.15` and `latest` both point to the v1.15 commit).

1. Raise the version number. It is in three places: `version`, and the `'version'` entry of `_info` in both `smartbms.py` and `smartbms_manager.py`. SetupHelper requires `version` to start with `v`. Add an entry to `changelog.txt`.
2. Check what customers will get: `git archive --prefix=123SmartBMS-Venus/ <commit> | tar -t` (see below).
3. Tag and push:

```bash
git tag -a v1.16 -m "v1.16" <commit>
git tag -f latest <commit>
git push origin v1.16
git push -f origin refs/tags/latest
```

4. Rebuild the `diagnostics` branch on the new release, see [Releasing a diagnostics build](diagnostics.md#releasing-a-diagnostics-build).

Things to keep in mind:

- PackageManager only downloads `latest` automatically when its `version` is newer than the installed one. Moving the tag without raising the version reaches nobody automatically. The same goes for moving `latest` back to an older release: systems keep the newer version until someone presses Download.
- With automatic downloads on, a system picks up the new version within about 10 minutes, the PackageManager refresh interval.
- Do not create a branch named `latest`. The GitHub URLs PackageManager uses do not say whether they mean a branch or a tag.
- Other clones do not follow a moved tag with a plain `git fetch`; git refuses to overwrite an existing tag. Use `git fetch --tags --force`.

### Keeping files off the GX

SetupHelper has no exclude mechanism of its own: everything in the GitHub archive ends up on the GX. GitHub builds these archives with `git archive`, which leaves out paths that have the `export-ignore` attribute in `.gitattributes`. `AGENTS.md`, `docs/` and `.gitattributes` itself are excluded that way. Confirmed on a GX device on 2026-10-09: a manual PackageManager download of a test branch delivered a marker file but none of the excluded paths. Keep `LICENSE` in the archive, since the MIT license asks for the license text to be included with copies.

`export-ignore` only takes effect for the commit the ref points to, so for customers it applies once the `latest` tag is moved to a commit that has it. To check what a ref will deliver:

```bash
git archive --prefix=123SmartBMS-Venus/ latest | tar -t
```

## On the device

- SSH: enable "SSH on LAN" in Settings > General and log in as `root`. The home folder of root is `/data/home/root`, so keys in `~/.ssh/authorized_keys` survive Venus OS updates.
- Logs: `/var/log/PackageManager/current`, `/var/log/123SmartBMS-Venus/current`, `/var/log/smartbms-dbus.ttyUSB*/current`. `/var/log` is a link to `/data/log`, so logs survive a reboot. See [Reading the logs](#reading-the-logs).
- The shell tools are BusyBox: `head -n 20` works, `head -20` and `head -c` do not. There is no `timeout`.
- Restart the manager with `svc -t /service/123SmartBMS-Venus`: daemontools sends TERM and starts the service again right away. `svc -d` followed by `svc -u` has the same result, with the service down in between. While the manager is gone the GX has no BMS for DVCC; in a test that lasted about 2 seconds.
- Restart a worker with `svc -t /service/smartbms-dbus.ttyUSB<n>`. The TERM goes to `start-smartbms.sh`, whose trap (from serial-starter's `run-service.sh`) kills the Python process.
- Replacing a script by hand: the manager's `service/run` executes `smartbms_manager.py` directly, so that file needs its execute bit (the worker is started with `/usr/bin/python` and does not). Git stores both scripts as 755, so an install through PackageManager keeps the bit. BusyBox `cp` does not keep it: it replaces an existing target and gives it the mode of the source, so a file copied over with `scp` (644) ends up as 644. Seen on 2026-12-07: after such a copy the manager failed every second with `smartbms_manager.py: Permission denied` and the GX had no BMS for DVCC until `chmod 755`. Run `chmod 755 smartbms.py smartbms_manager.py` after copying, before restarting.
- To stop a worker and keep serial-starter from starting it again, use `/opt/victronenergy/serial-starter/stop-tty.sh ttyUSB<n>`, and `start-tty.sh ttyUSB<n>` to hand the tty back, as `setup` does. `stop-tty.sh` hides the tty from serial-starter and runs `svc -d` on every service of that tty.
- Installed SetupHelper: `/data/SetupHelper` and `/etc/venus/installedVersion-SetupHelper` exist. That is a more reliable check than the PackageManager log on a fresh install (see [open-points.md](open-points.md)).

### Reading the logs

Our log folders are written by daemontools `multilog` (see the `log/run` files of both services). Each folder holds:

- `current`: the log that is being written now.
- `@<timestamp>.s`: an older log, closed normally when `current` reached its size limit.
- `@<timestamp>.u`: an older log that was cut off, because the logger was stopped before it could close the file (for example a reboot or power loss).
- `lock` and `state`: internal files of multilog.

The settings `s25000 n4` mean: rotate at 25000 bytes and keep `current` plus at most three older files.

Every line starts with a TAI64N timestamp (multilog option `t`). `tai64nlocal` turns that into local time:

```sh
tail -f /var/log/smartbms-dbus.ttyUSB0/current | tai64nlocal
cat /var/log/123SmartBMS-Venus/@* /var/log/123SmartBMS-Venus/current | tai64nlocal
```

The `@` files sort by name in time order, so the glob gives the history from old to new.

At every boot Venus OS adds a line such as `*** Venus OS v3.90-beta5 booted (0) ***` (older versions: `*** CCGX booted (0) ***`) to `current` in every folder under `/data/log`. That also happens in folders of services that no longer run, such as a `smartbms-dbus.ttyUSB<n>` from a cable that was plugged into another port years ago. No multilog rotates those, so they slowly grow past the 25000 byte limit with nothing but boot lines. They can be ignored.

This is the same setup Victron's own services use on Venus OS v3.90: a `run` file with `exec 2>&1`, a `log/run` with `multilog t s25000 n4 /var/log/<service>`, and Python `logging` inside the script (Victron's services call `setup_logging` from velib_python's `logger.py`, several of them run as `python3 -u`). The logging chapter of Victron's [howto add a driver](https://github.com/victronenergy/venus/wiki/howto-add-a-driver-to-Venus) wiki is still a placeholder; it only asks that a driver never fills up the data partition. As of December 2026 we found no Victron statement that calls this way of logging outdated.

Both the worker and the manager use Python logging at level INFO with the format `LEVEL:message`, written to stderr. stderr reaches multilog unbuffered through `exec 2>&1` in the service `run` files, so every line gets the time it was written. A worker start looks like this:

```
INFO:123\SmartBMS to dbus started on /dev/ttyUSB0
INFO:registered ourselves on D-Bus as com.victronenergy.battery.ttyUSB0
```

The second line comes about 8 seconds after the first, because the worker only claims its D-Bus name after its startup wait (see [D-Bus registration](architecture.md#d-bus-registration)). Up to v1.15 each start also logged two velib_python warnings, `USING OUTDATED REGISTRATION METHOD!` and `Please set register=False, ...`, right after the start line. After the start, the worker only logs when something happens: `Serial comm error` after 20 seconds without valid BMS data, `Serial comm restored`, and a traceback for a fatal exception. A stop from outside gives one last line: `Stopped by SIGTERM: /dev/ttyUSB<n> is gone (USB disconnected)` when the device node has disappeared, because serial-starter stops the worker as soon as its tty is removed (see [When the USB link drops](architecture.md#when-the-usb-link-drops)), or `Stopped by SIGTERM (service stopped or system shutdown)` otherwise. When the serial thread notices a lost port before serial-starter acts, the last line is `Serial port /dev/ttyUSB<n> lost (...), terminating` instead. The manager logs its own start, its D-Bus scans, when BMSes are found, dropped or excluded, the same `Stopped by SIGTERM (service stopped or system shutdown)` line, and a traceback when it crashes.

Python buffers stdout when it is not a terminal. Output written with `print()` would only reach the log when the buffer is full or the process exits normally, and is lost when the process ends with `os._exit`. That is why both scripts set stdout to line buffering at startup: velib_python's `ve_utils.exit_on_error` prints its message with `print()` just before `os._exit(1)`, and on a GX that message only showed up with line buffering on. The worker uses that `ve_utils.exit_on_error` for its timer. The manager uses its own `exit_on_error`, which logs a `CRITICAL` line with the traceback before it exits. Do not add `print()` calls for log messages; use `logging`.

Logs from v1.15 and older look different. There the worker used `print()`, so in normal operation its log holds only the two velib_python warnings per start, in the format `WARNING:root:...`. Its own messages are missing, or show up all at once with the wrong time when the process exits, for example "123\SmartBMS to dbus started" directly above a traceback. A USB disconnect or an `svc -d` leaves no line at all there; the next start line is the only sign.

A traceback ending in `Failed to connect to socket /run/dbus/system_bus_socket` right before a boot line was seen once on a GX. Most likely it came from a worker that was restarted during the reboot after D-Bus had already stopped, which is harmless.
