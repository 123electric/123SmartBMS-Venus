# Install and update

How the package gets onto a GX device and stays installed. Unless noted otherwise, everything here was checked against the actual scripts: Venus OS `update-data.sh` and SetupHelper v9.4.

## What setup does

`setup` is a SetupHelper install/uninstall script. It sources `/data/SetupHelper/HelperResources/IncludeHelpers`.

On install:

- Adds the udev rule (`ENV{VE_SERVICE}="smartbms"`) to `/etc/udev/rules.d/serial-starter.rules` and `service smartbms smartbms-dbus` to `/etc/venus/serial-starter.conf`. Both go through `updateActiveFile`, so uninstall can restore the originals with `restoreActiveFile`.
- Copies `workerService/` to `/opt/victronenergy/service-templates/smartbms-dbus`.
- Installs the manager service (`installService`).
- Removes legacy paths: `/data/smartbms`, `/data/smartbms-venus`, and the old lines in `/data/rc.local` and `/data/rcS.local`.
- From Venus OS v2.90~3 no reboot is needed: it stops the SmartBMS ttys, clears the serial-starter cache `/data/var/lib/serial-starter`, runs `udevadm trigger --action=add` and `svc -t /service/serial-starter`, and starts the ttys again. On older versions it asks for a reboot.

Uninstall restores both files, removes the service template and the manager service, and restarts serial-starter.

## Venus OS updates

Venus OS has two rootfs partitions and image-based updates. A firmware update overwrites the rootfs completely. Only `/data` is kept. Everything `setup` changes in `/etc` and `/opt` has to be applied again after a Venus OS update. SetupHelper does that with a reinstall.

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

From `PackageManager.py` (SetupHelper v9.4) and the test GX:

- The user and branch per package are D-Bus settings, `/Settings/PackageManager/<n>/GitHubUser` and `/GitHubBranch`, so a typed branch survives a reboot. They are only reset when PackageManager is reinitialized. To read them on a device: `dbus -y com.victronenergy.settings /Settings/PackageManager/1/GitHubBranch GetValue` (the number differs per system; `/PackageName` tells which package it is).
- `gitHubInfo` is only read when a package is added to the list. For a package that is already in the list it is ignored. So a test branch can keep `gitHubInfo` at `123electric:latest`, and installing it does not switch the branch setting back. Confirmed on the test GX: the branch `docs-test` typed on 2026-10-09 was still set on 2026-12-04, after several reboots.
- PackageManager reads the GitHub version from `https://raw.githubusercontent.com/<user>/<package>/<branch>/version`. It refreshes about every 10 minutes, and sooner after the user or branch is changed.
- With auto-install on, PackageManager installs the downloaded version whenever it differs from the installed one. It runs `setup` with the action and `runFromPm`. Exit code 123 asks for a reboot, 124 for a GUI restart.
- Consequence for a test branch: a system stays on that branch until someone types `latest` again and presses Download, because `latest` is usually not newer than the test version.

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
- The shell tools are BusyBox: `head -n 20` works, `head -20` and `head -c` do not.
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

In normal operation a worker log holds little more than two velib_python warnings per start (see [open-points.md](open-points.md)):

```
WARNING:root:USING OUTDATED REGISTRATION METHOD!
WARNING:root:Please set register=False, then call the register method after adding all mandatory paths. See https://github.com/victronenergy/venus/wiki/dbus-api
```

Those two lines mark the moment the worker (re)started. The worker's own messages (start, serial lost, communication error) are often missing or show up late; see the open point on worker log output.

A traceback ending in `Failed to connect to socket /run/dbus/system_bus_socket` right before a boot line was seen once on the test GX. Most likely it came from a worker that was restarted during the reboot after D-Bus had already stopped, which is harmless.

The manager uses Python logging at level INFO with the format `LEVEL:message`. It logs its own start, its D-Bus scans, and when BMSes are found, dropped or excluded.
