# Open points

Observations that still need a decision or a test on a device. Remove an item once it is resolved, and move what was learned to the relevant doc.

## Outdated D-Bus registration method

Both scripts create their service with `VeDbusService(name)` and add the paths afterwards. Since July 2024, velib_python logs `USING OUTDATED REGISTRATION METHOD!` for that call. It still works: the service name is claimed on D-Bus straight away in the constructor, so other processes (systemcalc, the GUI, our own manager) can see the service before `/DeviceInstance`, `/ProductName` and the other paths exist. Victron's [dbus-api](https://github.com/victronenergy/venus/wiki/dbus-api) wiki asks to publish a service only after `/DeviceInstance` is added, and preferably after all paths are set up and filled.

The new way is `VeDbusService(name, register=False)`, then all `add_path` calls (in the worker also `/CustomName`, which comes after the settings registration), then `register()`. Catch: velib_python is not shipped with the package but loaded from the GX, and `firstCompatibleVersion` is `v2.8~10`. Older velib_python has `__init__(self, servicename, bus=None)` and raises `TypeError` on `register=False`, so the change needs a fallback to the old call. Venus OS v3.90-beta5 has the new signature (`register=None`). The first Venus OS version with it is not known yet. To check on a device:

```sh
grep -n "def __init__\|OUTDATED" /opt/victronenergy/dbus-systemcalc-py/ext/velib_python/vedbus.py
```

### Effect on the manager: an 8 second stall per worker start

The worker claims its D-Bus name in the constructor and then sleeps 8 seconds in the main thread before it starts the GLib main loop. During those seconds it is on D-Bus but cannot answer calls. The manager's `DbusMonitor` scans a new service with blocking `GetItems` calls (`call_blocking` in velib_python's `dbusmonitor.py`), so the manager's own main loop, including the 200 ms limit calculation, waits until the worker answers. The manager log shows it: `Found: com.victronenergy.battery.ttyUSB0, scanning` and the line with its device instance are 8 to 10 seconds apart, at every worker start. systemcalc uses the asynchronous scan and does not wait.

Calling `register()` only after the sleep, just before the main loop starts, would remove the stall. Not tested yet.

## Recovering a stuck USB port without a reboot

After some interference drops the GX's USB port stays stuck and the converter never comes back by itself. Binding the port's EHCI controller again cures it within a second (see [Two kinds of interference drop](architecture.md#two-kinds-of-interference-drop)). Not decided whether the package should do this by itself, for example when a converter that was there has been missing for some time and the kernel log shows `port 1 reset error` for that controller. Points to weigh: it resets every other device on that USB port as well, it acts on Venus OS rather than on our own services, and it must not end up in a loop. Seen once so far; it needs more drops of this kind before anything is built.

This is really a Venus OS problem: it hits any full-speed USB device in that port. Reported to Victron on 2026-12-04 as [victronenergy/venus#1761](https://github.com/victronenergy/venus/issues/1761). An older report of an FTDI device that did not come back on a Cerbo GX, [victronenergy/venus#621](https://github.com/victronenergy/venus/issues/621) (2020), was closed until more cases were reported. If Victron fixes it in Venus OS, our own recovery is not needed.

The package runs on several GX models (Cerbo GX, the newer Cerbo GX, Ekrano GX and others) with the same Venus OS but different USB hardware. The stuck state seen here depends on the controller layout of that Cerbo GX: a USB 2.0 EHCI controller with a separate OHCI companion that takes over full-speed devices such as the FT232R. A model whose USB controller handles full speed itself (no companion) may get stuck differently, or not at all. So a recovery must not use a fixed controller name or driver. It would have to find, at runtime from sysfs, the host controller the converter was attached to (the parent of its root hub `usb<n>`) and the driver bound to it, or take the controller named in the kernel's `reset error` line. Before building it, check the layout per model:

```sh
for u in /sys/bus/usb/devices/usb*; do c=$(readlink -f $u/..); echo "$(basename $u) $c driver=$(basename $(readlink $c/driver))"; done
```

On a Cerbo GX (Allwinner A20, `/etc/venus/machine` is `einstein`) the two controllers of one USB-A port can be paired without fixed names: both have a device link in sysfs to the same PHY (`supplier:phy:phy-1c13400.phy.1` for `1c14000.usb` and `1c14400.usb`). The other USB-A port uses `phy.2`, and the internal hub with the Wi-Fi adapter uses `phy.0`. Each of these root hubs has a single port, so resetting the pair touches only the physical port the converter was in. A converter behind a USB hub is a different case: the hub runs on EHCI and the FT232R is reached through the hub, so the OHCI handover that got stuck here does not happen.

Where the recovery would run is open too. The worker stops with its tty, and the manager calculates the DVCC limits and should not touch Venus OS hardware, so a small separate service like the one proposed in [diagnostics.md](diagnostics.md) is the more likely place. SetupHelper supports more than one service per package since v4.39 (a `services` folder in the package, or `installService <name> <folder>`).

## No BMS left: the Multi keeps charging without BMS limits

Seen on a GX with a Multi in ESS on 2026-12-04, while the only converter was stuck for a few minutes: after 60 seconds the manager dropped the BMS (`Total managed BMSes: 0`). It kept `/Connected` at 1, but `/Info/MaxChargeVoltage`, `/Info/MaxChargeCurrent`, `/Info/MaxDischargeCurrent` and `/Soc` were empty. systemcalc only counts a battery service as a BMS when `/Info/MaxChargeVoltage` has a value, so it then saw no BMS at all: `/ActiveBmsService` empty, `/Control/BmsParameters` 0, and DVCC's "BMS lost" path, which only stops passing limits to solar chargers. The Multi went on charging (state bulk, `AllowToCharge` 1) with its own limits, and raised no "BMS connection lost" alarm because its `/Bms/BmsExpected` was 0. During that time only the 123\SmartBMS's own outputs protect the battery.

Not decided whether the manager should act differently when no BMS is left, for example by publishing a charge and discharge limit of 0.

## Logs from systems without SSH access

Proposal and open decisions are in [diagnostics.md](diagnostics.md).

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
