# Manual Transmission

Full manual transmission for GTA VI: real gearbox shifting, clutch with stall simulation, an automatic P/R/N/D/2/1 mode, per-vehicle Range / Splitter / Jake Brake auto-assignment and per-car shop upgrades (saved by model + license plate), a gear & RPM HUD, and Patient Traffic (beta: AI cars wait behind your stopped car instead of overtaking or bumping it). The HUD movie is built from `movie/` (see `movie/build.sh`).

A [VIper](https://github.com/viper-community/viper) mod for GTA VI. Install it from the mod store
in the VIper launcher.

## Controls

**Keyboard** (works out of the box):

- `PageUp` / `PageDown`: shift up / down
- `End`: switch between Manual and Automatic

You start in Manual with the Auto clutch, so you don't need a clutch to shift.

**Controller** (off by default): controller shifting starts as "Off (Key Bindings Only)". To turn it
on, open the mod menu and go to **Controller Buttons → Controller Shift Preset**, then pick
**B (Up) · X (Down)** (Circle / Square on PlayStation), **LB / RB** (L1 / R1) or **D-Pad Up / Down**.
The LB / RB preset pauses while you have a weapon out, because those buttons aim and fire.

**Clutch on L1 / R1**: holding L1 / R1 (LB / RB) is the clutch, not shifting. It only does anything
when **Clutch → Clutch Mode** is **Manual** and a button is set under **Controller Buttons →
Controller Clutch**. The default is the Auto clutch, so you never need to hold anything.

**Opening the mod menu**: the VIper launcher gives the menu the next free key from `F5`–`F12` (or a
key chord such as `Shift+F5` when those are taken). See **VIper Launcher → Mods → Manual
Transmission → Key Bindings** for your key; you can rebind every key there too. On a controller,
hold **View + D-pad Down** to open the VIper mods picker and choose **Manual Transmission**.

**Patient Traffic (beta)**: open the mod menu, go to **Traffic (beta)** and turn on **Patient
Traffic Behind You**. AI cars that queue behind your stopped car then wait like they do behind AI
traffic (red lights, stop signs, jams) instead of overtaking you or nudging into you. **Their
Patience** sets how long they wait before they may go around. It works with the gearbox switched
off, so you can use it on its own.

**Config**: there is no `.ini`. Settings are saved when you change them in the menu, and key
bindings live in `mods\viper_manual_transmission.toml` inside your game folder.

## Building

```sh
rustup target add x86_64-pc-windows-msvc
cargo build --release --locked
```

The DLL is `target/x86_64-pc-windows-msvc/release/viper_manual_transmission.dll`.

## Releasing

Bump `version` in `Cargo.toml`, add a `## v<version>` section to `CHANGELOG.md`, and merge the
change into `main` through a pull request. GitHub Actions builds and attests the DLL, and the
VIper marketplace publishes it after its checks. See
[docs/mod-repos.md](https://github.com/viper-community/viper/blob/main/docs/mod-repos.md).

Don't edit `.github/` or `CODEOWNERS`: they come from the VIper template.

## License

GPL-3.0-or-later. See `LICENSE`.

## Credits

- **bobinson** (`@sirbobinson`, [Discord](https://discord.com/users/733819417489702973)) — original mod request, tuning & extensive playtesting
