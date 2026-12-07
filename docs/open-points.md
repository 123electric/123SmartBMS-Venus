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

Where the recovery would run is open too. The worker stops with its tty, and the manager calculates the DVCC limits and should not touch Venus OS hardware, so a small separate service like the one proposed in [diagnostics.md](diagnostics.md) is the more likely place. SetupHelper supports more than one service per package since v4.39 (a `services` folder in the package, or `installService <name> <folder>`).

## Time without BMS limits after a lost link

When the last BMS is gone, it takes about 5 minutes before the Multi raises "BMS connection lost": 60 seconds in the manager, then about 4 minutes in Venus OS (see [When no BMS is left](architecture.md#when-no-bms-is-left)). Not decided whether that is acceptable, or whether the manager should shorten it, for example by publishing a charge and discharge limit of 0 as soon as no BMS is left.

## Logs from systems without SSH access

The diagnostics service and its upload script are built, but not yet tested on a GX. What is still open is in [diagnostics.md](diagnostics.md#still-to-find-out).

## Updates do not arrive through the combined archive when SetupHelper is installed

Our package sits in the same archive as SetupHelper's `rc/` hooks. On a system that already has the same SetupHelper version, `pre-hook.sh` exits non-zero and the whole archive is skipped, so a new 123SmartBMS-Venus version does not arrive this way. Not decided yet how to solve this.

PackageManager can also take over separate package archives (`*.tar.gz`) from USB/SD, but `transferPackage` derives the package name with `os.path.basename(path).split('-', 1)[0]`. For `123SmartBMS-Venus-...tar.gz` that gives `123SmartBMS`, so that route does not seem usable without a change, because of the hyphen in our package name.

## Logging of the blind-install hooks

In `pre-hook.sh` and `post-hook.sh` (upstream SetupHelper), `if ! [ "$logDir" ]` is always false and `mkdir -P` is not a valid option. If `/var/log/PackageManager` does not exist yet (fresh install), the hook lines do not show up in the log, even when the hooks run. Check for `/data/SetupHelper` and `/etc/venus/installedVersion-SetupHelper` instead.

## README install instructions

The install instructions in `README.md` point to `venus-data.tar.gz` on 123electric.eu and mention two reboots. With the post-hook of SetupHelper v9.x and the no-reboot route in `setup` (Venus OS v2.90~3 and later), one reboot may be enough now. Verify on a device before changing the README.

## Relation between main and v1

`main` and `v1` are identical since 2026-10-08. Not decided yet whether new work goes to `main` first and is then brought to `v1` before a release, or the other way around.
