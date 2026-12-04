# Open points

Observations that still need a decision or a test on a device. Remove an item once it is resolved, and move what was learned to the relevant doc.

## Outdated D-Bus registration method

Both scripts create their service with `VeDbusService(name)` and add the paths afterwards. Since July 2024, velib_python logs `USING OUTDATED REGISTRATION METHOD!` for that call. It still works: the service name is claimed on D-Bus straight away in the constructor, so other processes (systemcalc, the GUI, our own manager) can see the service before `/DeviceInstance`, `/ProductName` and the other paths exist. Victron's [dbus-api](https://github.com/victronenergy/venus/wiki/dbus-api) wiki asks to publish a service only after `/DeviceInstance` is added, and preferably after all paths are set up and filled.

The new way is `VeDbusService(name, register=False)`, then all `add_path` calls (in the worker also `/CustomName`, which comes after the settings registration), then `register()`. Catch: velib_python is not shipped with the package but loaded from the GX, and `firstCompatibleVersion` is `v2.8~10`. Older velib_python has `__init__(self, servicename, bus=None)` and raises `TypeError` on `register=False`, so the change needs a fallback to the old call. Venus OS v3.90-beta5 has the new signature (`register=None`). The first Venus OS version with it is not known yet. To check on a device:

```sh
grep -n "def __init__\|OUTDATED" /opt/victronenergy/dbus-systemcalc-py/ext/velib_python/vedbus.py
```

### Effect on the manager: an 8 second stall per worker start

The worker claims its D-Bus name in the constructor and then sleeps 8 seconds in the main thread before it starts the GLib main loop. During those seconds it is on D-Bus but cannot answer calls. The manager's `DbusMonitor` scans a new service with blocking `GetItems` calls (`call_blocking` in velib_python's `dbusmonitor.py`), so the manager's own main loop, including the 200 ms limit calculation, waits until the worker answers. The manager log on the test GX shows it: `Found: com.victronenergy.battery.ttyUSB0, scanning` and the line with its device instance are 8 to 10 seconds apart, at every worker start. systemcalc uses the asynchronous scan and does not wait.

Calling `register()` only after the sleep, just before the main loop starts, would remove the stall. Not tested yet.

## Worker log output

The worker reports its own events with `print()` to stdout ("123\SmartBMS to dbus started", "Serial lost: terminating...", "Serial comm error", "Fatal exception"). Python buffers stdout when it is not a terminal, so these lines only reach multilog when the buffer is full or the process exits normally, and then with the timestamp of that moment. When the process ends through `os._exit` (as in `ve_utils.exit_on_error`) the buffered lines are lost. velib_python's warnings go through `logging` to stderr, which is not buffered, so they do show up.

Confirmed on the test GX (2026-12-04): a worker that had been running for 36 days had nothing in its log but the two velib_python warnings. In an older log, "123\SmartBMS to dbus started" only shows up at the moment the process crashed, directly above the traceback and after the warnings that it actually preceded.

Possible fixes: start the worker with `python3 -u` (or `PYTHONUNBUFFERED=1`), print with `flush=True`, or switch the worker to `logging` like the manager. This matters for any diagnostics work, because today the worker log hardly shows what went wrong.

## Logs from systems without SSH access

Goal: read the logs of a customer system for diagnosis when we have no SSH access to it. Idea under discussion: a separate diagnostics branch that the customer selects in PackageManager (typing another branch of `123electric`), which then sends the logs to us. Design not decided yet. What is known so far:

- PackageManager keeps a typed branch (see [install-and-update.md](install-and-update.md#packagemanager-updates-from-github)), so the customer has to switch back to `latest` by hand afterwards.
- Today the worker log shows little; see "Worker log output" above.
- PackageManager's settings backup may already be a route without SSH or a new branch: unless "settings only" is chosen, it zips all of `/data/log` (which includes our logs) into `logs.zip` next to the backup. Confirmed in the source of SetupHelper v9.4 on the test GX. The GUI flow and the contents of a real backup have not been tried yet.
- Tools on Venus OS v3.90-beta5 that a diagnostics build could use: `curl`, `wget`, `zip`, `tar`, `openssl`, `nc`, `ssh`, `scp`, and Python 3.12 with `ssl`, `urllib.request`, `http.client` and `smtplib`. There is no `mail` or `sendmail`.
- Since 2022 the manager has a commented-out line for a `BufferingSMTPHandler` that mails the log to Albertronic. It was never built.

## Updates do not arrive through the combined archive when SetupHelper is installed

Our package sits in the same archive as SetupHelper's `rc/` hooks. On a system that already has the same SetupHelper version, `pre-hook.sh` exits non-zero and the whole archive is skipped, so a new 123SmartBMS-Venus version does not arrive this way. Not decided yet how to solve this.

PackageManager can also take over separate package archives (`*.tar.gz`) from USB/SD, but `transferPackage` derives the package name with `os.path.basename(path).split('-', 1)[0]`. For `123SmartBMS-Venus-...tar.gz` that gives `123SmartBMS`, so that route does not seem usable without a change, because of the hyphen in our package name.

## Logging of the blind-install hooks

In `pre-hook.sh` and `post-hook.sh` (upstream SetupHelper), `if ! [ "$logDir" ]` is always false and `mkdir -P` is not a valid option. If `/var/log/PackageManager` does not exist yet (fresh install), the hook lines do not show up in the log, even when the hooks run. Check for `/data/SetupHelper` and `/etc/venus/installedVersion-SetupHelper` instead.

## Changelog is missing v1.15

`version` is `v1.15`, but `changelog.txt` starts at `v1.14`.

## README install instructions

The install instructions in `README.md` point to `venus-data.tar.gz` on 123electric.eu and mention two reboots. With the post-hook of SetupHelper v9.x and the no-reboot route in `setup` (Venus OS v2.90~3 and later), one reboot may be enough now. Verify on a device before changing the README.

## Relation between main and v1

`main` and `v1` are identical since 2026-10-08. Not decided yet whether new work goes to `main` first and is then brought to `v1` before a release, or the other way around.
