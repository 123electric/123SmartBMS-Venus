# Open points

Observations that still need a decision or a test on a device. Remove an item once it is resolved, and move what was learned to the relevant doc.

## Recovering a stuck USB port without a reboot

After some interference drops the GX's USB port stays stuck and the converter never comes back by itself. Binding the port's EHCI controller again cures it within a second (see [Two kinds of interference drop](architecture.md#two-kinds-of-interference-drop)). Not decided whether the package should do this by itself, for example when a converter that was there has been missing for some time and the kernel log shows `port 1 reset error` for that controller. Points to weigh: it resets every other device on that USB port as well, it acts on Venus OS rather than on our own services, and it must not end up in a loop. Seen once so far; it needs more drops of this kind before anything is built.

This is really a Venus OS problem: it hits any full-speed USB device in that port. Reported to Victron on 2026-12-04 as [victronenergy/venus#1761](https://github.com/victronenergy/venus/issues/1761). An older report of an FTDI device that did not come back on a Cerbo GX, [victronenergy/venus#621](https://github.com/victronenergy/venus/issues/621) (2020), was closed until more cases were reported. If Victron fixes it in Venus OS, our own recovery is not needed.

The package runs on several GX models (Cerbo GX, the newer Cerbo GX, Ekrano GX and others) with the same Venus OS but different USB hardware. The stuck state seen here depends on the controller layout of that Cerbo GX: a USB 2.0 EHCI controller with a separate OHCI companion that takes over full-speed devices such as the FT232R. A model whose USB controller handles full speed itself (no companion) may get stuck differently, or not at all. So a recovery must not use a fixed controller name or driver. It would have to find, at runtime from sysfs, the host controller the converter was attached to (the parent of its root hub `usb<n>`) and the driver bound to it, or take the controller named in the kernel's `reset error` line. Before building it, check the layout per model:

```sh
for u in /sys/bus/usb/devices/usb*; do c=$(readlink -f $u/..); echo "$(basename $u) $c driver=$(basename $(readlink $c/driver))"; done
```

On a Cerbo GX (Allwinner A20, `/etc/venus/machine` is `einstein`) the two controllers of one USB-A port can be paired without fixed names: both have a device link in sysfs to the same PHY (`supplier:phy:phy-1c13400.phy.1` for `1c14000.usb` and `1c14400.usb`). The other USB-A port uses `phy.2`, and the internal hub with the Wi-Fi adapter uses `phy.0`. Each of these root hubs has a single port, so resetting the pair touches only the physical port the converter was in. A converter behind a USB hub is a different case: the hub runs on EHCI and the FT232R is reached through the hub, so the OHCI handover that got stuck here does not happen.

An Ekrano GX with Venus OS v3.86 (kernel lines from a diagnostics upload, December 2026) has three EHCI controllers (`1c1b000.usb`, `1c1c000.usb`, `1c1d000.usb`) and three OHCI controllers (`1c1a400.usb`, `1c1c400.usb`, `1c1d400.usb`), all with the `ehci-platform` or `ohci-platform` driver. Its two FT232R converters sat on `1c1a400.usb` and `1c1d400.usb`. `1c1d400.usb` is the OHCI companion of `1c1d000.usb`, like on the Cerbo GX, but `1c1a400.usb` has no EHCI controller at the matching address. Which physical port belongs to which controller, and whether either can get stuck the same way, has not been checked.

Where the recovery would run is open too. The worker stops with its tty, and the manager calculates the DVCC limits and should not touch Venus OS hardware, so a small separate service like the one proposed in [diagnostics.md](diagnostics.md) is the more likely place. SetupHelper supports more than one service per package since v4.39 (a `services` folder in the package, or `installService <name> <folder>`).

## Worker crash loop when the BMS sends no valid data

Up to v1.16 a worker crashes when no valid packet has come in from the BMS since the worker started. Its first timer tick, about 8 seconds after the start, runs `_update_time_to_go()`, which multiplies by `nominal_battery_voltage`. That value is only set when a packet is parsed, so it is still `None`, the tick raises a `TypeError` and velib's `exit_on_error` ends the process. daemontools starts the worker again and the same happens, every 10 to 12 seconds, for as long as the BMS sends nothing valid. The worker never gets to its `Serial comm error` after 20 seconds. Up to v1.15 its battery service appears on D-Bus and disappears again with every crash; from v1.16 on it is not registered at all, because registration follows the first tick.

Seen in a diagnostics upload on 2026-12-08 from a system on v1.15. On 2026-12-03 the manager and systemcalc saw the battery service disappear every 10 seconds for at least 56 minutes (their logs only went back that far), with the converter's tty present the whole time. In the two days after that the worker kept running, but the manager excluded the BMS on and off (see [the manager's `excluded BMSes` line](diagnostics.md#what-is-known)), so the data from the BMS kept dropping out. What caused that is not known.

Up to v1.16 there is a second, related problem. The filters for "allowed to charge" and "allowed to discharge" start at "not allowed" and need two of three packets to change. When a worker has only one or two valid packets at its first update, it reports its BMS as blocking charge and discharge, and the manager publishes a CCL and DCL of 0 for a moment (see [Limits of 0](architecture.md#limits-of-0)). Normally the 8 second wait at startup hides this, but it is exactly how a crash loop ends: the first start that survives is one where the data began during the wait.

Fixed in v1.16.1. The worker skips the calculations until the first valid packet, and keeps its serial communication alarm on until 3 valid packets came in after the start or after a gap of 20 seconds. So a BMS without data stays in the device list with empty values and one module offline, the manager excludes it, and the worker logs `Serial comm error: no valid data from the BMS since the start`. Both problems were reproduced with the v1.16 code, and the fix checked, in a test on a PC with the Venus OS modules replaced by stand-ins. On a GX with Venus OS v3.90-beta5 (2026-12-08), v1.16.1 starts normally with a BMS that sends data: it registers on D-Bus without a communication error and the manager publishes its usual limits. Started while no data came in, it logged `Serial comm error: no valid data from the BMS since the start` at its first update, registered on D-Bus and kept running for 42 seconds without a restart until the data came back. The manager excluded the BMS in the meantime and published no limits.

## Reopening the serial port when no valid data comes in

The 2024 prototype in `archive/main-2024-08` (its first commit was tagged v1.12 on 2024-08-08) had two watchdogs that ended the process with `os._exit(1)`, so that daemontools started it again:

- The worker exited when no valid packet had come in for 10 seconds. The reason: a worker had been seen to receive no more data until the script was restarted, possibly because the serial port, pySerial or the FTDI driver got stuck.
- The manager exited when it had seen no 123\SmartBMS on D-Bus for 30 seconds, because its D-Bus scan sometimes missed a BMS that was there.

The prototype went wrong at random, after hours or days of running fine, with vague low voltage warnings from the Multi (see [Limits of 0](architecture.md#limits-of-0)). It was never the release on `latest`. v1.12 may have reached a few systems, and four days later v1.13 put the stable v1.11 code back for everyone. No later version has either watchdog. From v1.13 to v1.16 a worker without valid data keeps running with a serial communication alarm and never reopens the port. The crash described above restarts it, but only when no valid packet has come in since its start.

Whether a port really gets stuck is not known. A port that disappears is already handled: serial-starter stops the worker, and the worker stops by itself on a serial error. The diagnostics upload of 2026-12-08 does not point to a stuck port. During the crash loop the port was opened again every 10 seconds for at least 56 minutes without valid data coming in. In the two days after that the manager excluded the BMS about 30 times, once for 5 hours (a serial or cell communication alarm; v1.15 does not log which), and each time it came back without a restart of the worker.

Decided on 2026-12-08 not to bring back the restart after 10 seconds without data. For as long as a BMS is silent, it would make the battery service come and go every 12 seconds or so, as in the crash loop above. That pushes the history out of the logs (in that upload the manager's log only went back to the crash loop), and on older Venus OS the manager stalls for 8 to 10 seconds at every worker start (see [D-Bus registration](architecture.md#d-bus-registration)). Instead, v1.16.1 has the two parts described under [smartbms.py (worker)](architecture.md#smartbmspy-worker): it reopens the port after 5 seconds without a valid packet, and it only restarts the process when its own serial thread hangs. On a GX with Venus OS v3.90-beta5 (2026-12-08) it ran for 10 minutes with a BMS that sends data normally, without a single reopen or communication error. With the data connection to the BMS interrupted for about 30 seconds, it reopened the port 5 seconds after the last packet and logged that once, raised its communication alarm after 20 seconds, and logged `Valid data from the BMS again` when the data came back. In a longer gap the reopens repeated 30 seconds apart. The check for a hanging serial thread has not run on a device yet.

What is still open is whether a port ever gets stuck. The worker logs `Valid data from the BMS again, <t> seconds after reopening the port (<n> reopens in this gap)`. One short time proves nothing, because a gap can end by itself just after a reopen. A port that gets stuck shows as data that comes back within about a second of the first reopen, time after time.

## Low battery warning from the Multi with a healthy battery

The diagnostics upload of 2026-12-08 shows a Multi with a low battery warning (`/Alarms/LowBattery` 1 on its vebus service) at the moment of the snapshot, while the battery was at 53.1 V and 43% SoC, the manager published normal limits and `/Alarms/BmsConnectionLost` was 0. The GX notification list was empty. Three minutes before, the package update had restarted the manager twice, and the worker was off D-Bus for 17 seconds. Whether that caused the warning is not known. The snapshot is only taken at upload time, so it does not show when the warning started. Logging every change of the limits and of the Multi's alarms in the diagnostics log would show it, and would also show whether a limit of 0 or no limits is ever published by mistake (see [Limits of 0](architecture.md#limits-of-0)).

## Time without BMS limits after a lost link

When the last BMS is gone, it takes about 5 minutes before the Multi raises "BMS connection lost": 60 seconds in the manager, then about 4 minutes in Venus OS (see [When no BMS is left](architecture.md#when-no-bms-is-left)). Not decided whether that is acceptable, or whether the manager should shorten it, for example by publishing a charge and discharge limit of 0 as soon as no BMS is left.

## Logs from systems without SSH access

The diagnostics service and its upload script are built and have run on GX devices since 2026-12-08. What is still open is in [diagnostics.md](diagnostics.md#still-to-find-out).

## Updates do not arrive through the combined archive when SetupHelper is installed

Our package sits in the same archive as SetupHelper's `rc/` hooks. On a system that already has the same SetupHelper version, `pre-hook.sh` exits non-zero and the whole archive is skipped, so a new 123SmartBMS-Venus version does not arrive this way. Not decided yet how to solve this.

PackageManager can also take over separate package archives (`*.tar.gz`) from USB/SD, but `transferPackage` derives the package name with `os.path.basename(path).split('-', 1)[0]`. For `123SmartBMS-Venus-...tar.gz` that gives `123SmartBMS`, so that route does not seem usable without a change, because of the hyphen in our package name.

## Logging of the blind-install hooks

In `pre-hook.sh` and `post-hook.sh` (upstream SetupHelper), `if ! [ "$logDir" ]` is always false and `mkdir -P` is not a valid option. If `/var/log/PackageManager` does not exist yet (fresh install), the hook lines do not show up in the log, even when the hooks run. Check for `/data/SetupHelper` and `/etc/venus/installedVersion-SetupHelper` instead.

## README install instructions

The install instructions in `README.md` point to `venus-data.tar.gz` on 123electric.eu and mention two reboots. With the post-hook of SetupHelper v9.x and the no-reboot route in `setup` (Venus OS v2.90~3 and later), one reboot may be enough now. Verify on a device before changing the README.

## Relation between main and v1

`main` and `v1` are identical since 2026-10-08. Not decided yet whether new work goes to `main` first and is then brought to `v1` before a release, or the other way around.
