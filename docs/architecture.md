# Architecture

## Hardware path

The 123\SmartBMS to USB cable converts the UART of the 123\SmartBMS to a virtual COM port with an FTDI FT232 chip. The chip keeps FTDI's standard USB ids (`0403:6001`); 123electric programs the product string `SmartBMSToUSB` and the manufacturer string `123electric`. udev turns the product string into `ID_MODEL=SmartBMSToUSB`, and that is how serial-starter tells our cable apart from other FTDI cables (see below). The serial link runs at 9600 baud.

The data path is galvanically isolated: an optocoupler separates the 123\SmartBMS from the FTDI chip, and the FTDI side is powered by the GX through USB. The converter has a Mini USB socket and is supplied with a 1 metre Mini USB to USB-A cable of good quality, with a ferrite bead at the USB-A end. The FT232 is a full-speed (12 Mbit/s) device, so on the Cerbo GX it is handled by an OHCI controller (`ohci-platform`), not by EHCI.

Each cable is one 123\SmartBMS instance and gets its own worker process and its own `/dev/ttyUSB<n>`. serial-starter decides which tty that is and passes it to the worker.

### When the USB link drops

In the field the USB link sometimes drops because of electromagnetic interference, while the cable is still plugged in. To the GX that looks the same as unplugging: the FTDI device and its `ttyUSB<n>` disappear. Sometimes the link comes back by itself, sometimes the customer has to restart the GX or plug the cable in again.

Because of the optocoupler, conducted interference from the BMS side is not expected. The USB cable between the converter and the GX is the weak spot: in the field, replacing the 1 metre cable by a short Mini USB to USB-A adapter often solves the drops.

What the software then does (seen on a Cerbo GX on 2026-12-04 by unplugging the cable for a few seconds):

1. serial-starter's udev rule for a removed tty (`ACTION=="remove"` in `/etc/udev/rules.d/serial-starter.rules`) runs `/opt/victronenergy/serial-starter/cleanup.sh <tty>`, which does `svc -d /service/*.<tty>`. The TERM reaches `start-smartbms.sh`, whose trap from `run-service.sh` kills the Python process. This happens at once: corrected for the `dmesg -T` offset described below, the worker was stopped about half a second after the kernel's `USB disconnect`.
2. The worker's SIGTERM handler logs `Stopped by SIGTERM: /dev/ttyUSB<n> is gone (USB disconnected)` and exits. If the device node still exists, the stop came from `svc` or a shutdown, and the handler logs `Stopped by SIGTERM (service stopped or system shutdown)` instead. Up to v1.15 there is no handler and the worker logs nothing here. The worker's serial thread can be quicker than serial-starter: then it gets an `OSError` from the dead tty first and logs `Serial port /dev/ttyUSB<n> lost ([Errno 5] Input/output error), terminating`. Both orders were seen.
3. The manager and systemcalc log that `com.victronenergy.battery.ttyUSB<n>` disappeared. The manager keeps the BMS in its list for 60 seconds (see below), so a short drop does not change the managed BMS count.
4. When the device comes back, the kernel attaches it again, serial-starter logs `Start service smartbms-dbus.ttyUSB<n>` about a second later, and the worker starts a second after that. In the test the cable got the same `ttyUSB0` back. A different number (`ttyUSB1`) is possible in theory, which would give the worker a new D-Bus service name and device instance, but has not been seen.

So in the worker log a USB drop shows up as the `is gone (USB disconnected)` line or the `Serial port ... lost` line and, once the device is back, a new start line. A crash leaves a traceback instead.

### Two kinds of interference drop

Both were seen on a Cerbo GX (Venus OS v3.90-beta5, kernel 6.12) on 2026-12-04, both caused by interference:

- The converter disappears without any USB error before the `USB disconnect`, and attaches again by itself within a second, on the same `ttyUSB<n>`. The worker is back about 4 seconds after the drop, with the same device instance, and the manager keeps the BMS because the drop is shorter than 60 seconds. Nothing needs to be done.
- The GX disables the port (`usb usb<n>-port1: disabled by hub (EMI?), re-enabling...`), and resetting it fails with `ehci-platform <controller>: port 1 reset error -110`. From then on the kernel logs `usb usb<n>-port1: attempt power cycle` every one or two minutes, but the converter does not come back: there is no `ttyUSB<n>`, and the OHCI controller that normally takes over full-speed devices sees nothing on its port. This fits the field reports of drops that only a GX reboot or a replug cures.

The stuck case was cured without reboot or replug by binding the EHCI controller of that port again. The controller name is in the `reset error` line:

```sh
echo 1c14000.usb > /sys/bus/platform/drivers/ehci-platform/unbind
echo 1c14000.usb > /sys/bus/platform/drivers/ehci-platform/bind
```

Within a second the converter was back on the same `ttyUSB<n>` and the worker started again. This resets every device on that USB port, and only that port. Turning the port off and on through its `disable` file in sysfs did not help. Whether a replug also cures this state has not been checked. Up to v1.15 a USB drop shows up only as a new start line without any last words before it.

The kernel logs these events (`USB disconnect`, `FTDI USB Serial Device converter now attached to ttyUSB<n>`) only in its ring buffer, not in `/data/log/messages`. `/data/log/dmesg` is a copy taken at boot. Kernel lines from before a reboot are therefore lost, which matters exactly in the cases where the customer had to restart the GX. Do not trust `dmesg -T` to line kernel events up with the other logs. Kernel timestamps drift away from the NTP-corrected clock over a long uptime. On one GX, after 36 days of uptime, they were 5.3 seconds behind `/proc/uptime`, so `dmesg -T` placed kernel events 5.3 seconds too early. Without that correction the logs would suggest that the worker lived on for several seconds after the disconnect. To line kernel events up with the other logs, write a marker into the kernel log (`echo marker > /dev/kmsg`), note the clock time, and count from the marker's kernel timestamp. Comparing with a known event in another log works too.

## Processes on the GX

| Process | Started by | D-Bus service | Device instance | Log |
|---|---|---|---|---|
| `smartbms.py`, one worker per cable | Victron's `serial-starter` | `com.victronenergy.battery.ttyUSB<n>` | 288 + n | `/var/log/smartbms-dbus.ttyUSB<n>/current` |
| `smartbms_manager.py`, one per system | daemontools service `123SmartBMS-Venus` | `com.victronenergy.battery.smartBMSManager` | 287 | `/var/log/123SmartBMS-Venus/current` |
| `diagnostics/smartbms_diagnostics.py`, only on the `diagnostics` branch | daemontools service `smartbms-diagnostics` | none | none | `/var/log/smartbms-diagnostics/current` |

The diagnostics service is described in [diagnostics.md](diagnostics.md).

`velib_python` is not shipped with the package. Both scripts load the system copy from `/opt/victronenergy/dbus-systemcalc-py/ext/velib_python`.

### How a worker gets started

1. `setup` adds a udev rule to `/etc/udev/rules.d/serial-starter.rules` that sets `ENV{VE_SERVICE}="smartbms"` for the cable, and adds `service smartbms smartbms-dbus` to `/etc/venus/serial-starter.conf`.
2. When the cable is plugged in, serial-starter reads `VE_SERVICE=smartbms` and creates a service for that tty from the template `/opt/victronenergy/service-templates/smartbms-dbus`. That template is a copy of `workerService/`, with the placeholder `TTY` replaced by the tty name.
3. The service runs `start-smartbms.sh`, which sources `/opt/victronenergy/serial-starter/run-service.sh` and starts `/data/123SmartBMS-Venus/smartbms.py -d /dev/<tty>`.

### smartbms.py (worker)

- `SmartBMSSerial` polls the serial port and parses the BMS packets.
- From BMS firmware v3.3.6 the BMS also sends key-value pairs, one per second (SoH, charge cycles, total charged and discharged kWh, firmware version). `KeyValuePairGuard` tracks each value and when it was last received.
- `SmartBMSToDbus` publishes the data with `VeDbusService`. Product name `123SmartBMS`, product id `0xB050`. A one-second GLib timer pushes the updates. After startup the script waits 8 seconds before the first update, so the filters have data, and only then claims its D-Bus name (see [D-Bus registration](#d-bus-registration)).

### smartbms_manager.py (manager)

- `SmartBMSManagerDbus` uses `DbusMonitor` to watch all `com.victronenergy.battery` services. A service counts as a SmartBMS when `/ProductName` is `123SmartBMS`, `/Connected` is 1 and `/UpdateTimestamp` exists. A BMS that has not been seen for 60 seconds is dropped.
- A BMS whose custom name starts with `*` is ignored. Of the remaining BMSes, only those with the highest cell count are managed.
- The manager runs whenever the package is installed, also when no cable is connected.
- The manager combines the managed BMSes (minimum and maximum cell voltage and temperature, SoC, SoH, current, power and more) into one combined battery, and calculates the charge and discharge limits (CVL, CCL, DCL) in `_calculate_current_limits`. Its timer runs every 200 ms.

### D-Bus registration

Both scripts create their service with `VeDbusService(name, register=False)`, add all paths and only then call `register()`, as Victron's [dbus-api](https://github.com/victronenergy/venus/wiki/dbus-api) wiki asks. The worker registers after its 8 second startup wait and one update, so no process sees it without values.

Up to v1.15 both scripts claimed their name as soon as the service was created, and velib_python logged `USING OUTDATED REGISTRATION METHOD!` for that. The worker was then on D-Bus during its 8 second wait without answering calls. The manager scans a new service with blocking `GetItems` calls (`call_blocking` in velib_python's `dbusmonitor.py`), so its own main loop, including the 200 ms limit calculation, stood still for 8 to 10 seconds at every worker start. systemcalc uses the asynchronous scan and does not wait. With the new registration, on a GX with Venus OS v3.90-beta5 on 2026-12-07, the manager scanned a new worker in 0.15 seconds instead of about 8, and neither script logged the warning.

velib_python is not shipped with the package but loaded from the GX, and the package supports Venus OS from v2.8. Older velib_python has no `register` argument (`__init__(self, servicename, bus=None)`) and claims the name when the service is created. Both scripts check the signature and fall back to that call, so on such systems the manager still waits at each worker start. Venus OS v3.90-beta5 has the new signature; the first Venus OS version with it is not known. To check on a device:

```sh
grep -n "def __init__\|OUTDATED" /opt/victronenergy/dbus-systemcalc-py/ext/velib_python/vedbus.py
```

### Battery operation limits and DVCC

The manager publishes the battery operation limits (BOL) of the combined battery. In the GX GUI they are on the Parameters page of the 123\SmartBMS Manager.

| Limit | D-Bus path |
|---|---|
| Charge voltage limit (CVL) | `/Info/MaxChargeVoltage` |
| Charge current limit (CCL) | `/Info/MaxChargeCurrent` |
| Discharge current limit (DCL) | `/Info/MaxDischargeCurrent` |

The GX only acts on these limits when DVCC is on and the 123\SmartBMS Manager is selected as the BMS. They are upper limits: a correctly configured Victron system tries to stay within them. The workers publish no limits of their own, so the manager is the only sensible choice as BMS.

#### When no BMS is left

Seen on a GX with a MultiPlus on 2026-12-04, while the only converter was gone for about six minutes:

1. 60 seconds after the worker disappeared, the manager dropped the BMS (`Total managed BMSes: 0`). It kept `/Connected` at 1 but left the limits and `/Soc` empty.
2. systemcalc only counts a battery service as a BMS when `/Info/MaxChargeVoltage` has a value, so from then on it saw no BMS (`/ActiveBmsService` empty, `/Control/BmsParameters` 0). Its "BMS lost" path stops passing limits to solar chargers. For the moment the Multi kept running on its own limits.
3. About 4 minutes later the Multi raised "BMS connection lost" (`/Alarms/BmsConnectionLost` on its vebus service), and a second later "Low battery voltage", although the SoC was 75%. The GX beeps for these alarms. The same alarm follows in other tests where the manager is gone.
4. When the BMS came back, the manager published limits again and the alarms cleared.

So Venus OS does fall back to an alarm, but only some 5 minutes after the link was lost: 60 seconds in the manager, then about 4 minutes until the Multi reacts. In that window only the 123\SmartBMS's own outputs protect the battery.

Venus OS has a comparable service of its own, `dbus-parallel-bms`. It combines parallel Victron Lynx Smart BMSes into one battery called "Lynx Smart BMS Totals" (`com.victronenergy.battery.lynxparallel<n>`), and adds up their charge and discharge current limits. It only accepts Lynx Smart BMS product ids, so it ignores the 123\SmartBMS (`0xB050`). On a GX without a Lynx Smart BMS the service is installed but not running.

## Repo layout

| File or folder | Role |
|---|---|
| `setup` | SetupHelper install/uninstall script (bash). See [install-and-update.md](install-and-update.md). |
| `start-smartbms.sh` | Worker start script, called by serial-starter through `run-service.sh`. |
| `workerService/` | Service template for serial-starter (placeholder `TTY`), logs to `/var/log/smartbms-dbus.TTY`. |
| `service/` | Manager service, starts `smartbms_manager.py`, logs to `/var/log/123SmartBMS-Venus`. |
| `smartbms.py` | Worker: serial polling, parsing and D-Bus publication. |
| `smartbms_manager.py` | Manager: aggregation over all SmartBMSes and the charge and discharge limits. |
| `diagnostics/` | Diagnostics service and its service folder. Shipped in every release, but only installed when the flag file `diagnostics/enabled` exists. See [diagnostics.md](diagnostics.md). |
| `server/` | `upload.php`, the receiving end of the diagnostics uploads on 123electric.eu. Kept out of the GitHub archive with `export-ignore`. |
| `version` | Package version, must start with `v`. |
| `firstCompatibleVersion` | Oldest supported Venus OS version (`v2.8~10`). |
| `gitHubInfo` | `123electric:latest`, the GitHub user and ref that PackageManager downloads from. |
| `changelog.txt`, `README.md`, `LICENSE` | Public files, also shipped to the GX. |
| `AGENTS.md`, `docs/`, `.gitattributes` | Developer files, kept out of the GitHub archive with `export-ignore`. |
