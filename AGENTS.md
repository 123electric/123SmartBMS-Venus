# 123SmartBMS-Venus

Driver package that publishes 123\SmartBMS data on D-Bus on a Victron GX device (Venus OS). It is installed and updated through kwindrem's SetupHelper (PackageManager). `README.md` is for customers and dealers. This file and `docs/` are for developers and coding agents such as Claude Code, and are kept off the GX with `export-ignore` in `.gitattributes`.

## Documentation

- [docs/architecture.md](docs/architecture.md): what runs on the GX, the D-Bus services and the repo layout.
- [docs/install-and-update.md](docs/install-and-update.md): what `setup` does, blind install from USB/SD, PackageManager downloads from GitHub, building the install archive, keeping files off the GX, useful commands on the device, reading the logs.
- [docs/open-points.md](docs/open-points.md): observations that still need a decision or a test on a device.
- [docs/diagnostics.md](docs/diagnostics.md): the diagnostics service that uploads logs from customer systems without SSH access, and its server script.

Read the relevant file before changing `setup`, the service files or the release process. When you learn something about Venus OS, SetupHelper or this package that is not written down yet, add it to `docs/`, so it survives between sessions and machines.

## Branches and releases

- Customers get whatever the `latest` tag points to. `gitHubInfo` is `123electric:latest`, so PackageManager downloads that ref. The tag is force-moved for each stable release; see [Releasing a new version](docs/install-and-update.md#releasing-a-new-version), which also lists where the version number lives.
- `main` and `v1` were made identical on 2026-10-08 (v1.15, the commit `latest` points to). Keep `v1` as a separate branch.
- `diagnostics` is a release plus one commit that adds the flag file `diagnostics/enabled` and sets `version` to `v<release>-diagnostic`. Customers on that branch upload logs to 123electric.eu. It is rebuilt and force-pushed for each release; see [Releasing a diagnostics build](docs/diagnostics.md#releasing-a-diagnostics-build).
- `archive/main-2024-08` holds a 2024 prototype (Vfull, watchdogs, per-cell data for GuiMods) that went wrong at random. It never became the release on `latest`; its history is in [docs/open-points.md](docs/open-points.md#reopening-the-serial-port-when-no-valid-data-comes-in). It is kept for reference only. Do not build on it.

## Working rules

- Do not commit, push or move tags unless the maintainer asks for it.
- If the SSH host alias `gx` is set up on the machine you run on, it reaches the maintainer's test GX. You may use it to read logs, settings and files. Ask the maintainer before you change anything on the device (files, settings, services, package installs). Never log in with a password. Without that alias you have no access to a GX.
- Report changes as not tested on a device until they have run on a GX, on the test GX with the maintainer's consent or confirmed by the maintainer on real hardware.
- Feature pull requests from outside contributors are not merged. If a feature is wanted, it is built in-house so it can be tested on GX hardware first. Per-cell voltages and temperatures on D-Bus are on hold until Victron shows per-cell data in the GX GUI.
- Before you change how the worker or the manager react to missing or bad BMS data, read [Time budget when BMS data stops](docs/architecture.md#time-budget-when-bms-data-stops). After 20 seconds without valid data the system already has no limits, and about 4 minutes later the Multi raises alarms.
- Keep the indentation style of each file. `setup` uses tabs.
- A file that must not end up on the GX needs an `export-ignore` line in `.gitattributes`. See [docs/install-and-update.md](docs/install-and-update.md).
- The repo is public, this file and `docs/` included, so customers can read everything in it. Do not describe in-house test equipment, test setups or test procedures. Write a fact as seen on a GX, with the date or Venus OS version where that matters, and keep internal test notes out of the repo.
- README, changelog and release notes are read by customers and dealers. Write them in English and follow the style rules below. The same rules apply to `docs/`.
  - No em dashes. Use a comma, a hyphen, a colon or parentheses, or split the sentence.
  - No constructions like "it's not just X, it's Y".
  - No fixed rhythm of lists with exactly three items.
  - Avoid words like "crucial", "seamless", "robust", "dive into", "game-changer" and "in today's landscape".
  - No emoji.
