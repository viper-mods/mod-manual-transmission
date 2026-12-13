# Manual Transmission

Full manual transmission for GTA VI: real gearbox shifting, clutch with stall simulation, an automatic P/R/N/D/2/1 mode, per-vehicle Range / Splitter / Jake Brake auto-assignment and per-car shop upgrades (saved by model + license plate), and a gear & RPM HUD. The HUD movie is built from `movie/` (see `movie/build.sh`).

A [VIper](https://github.com/viper-community/viper) mod for GTA VI. Install it from the mod store
in the VIper launcher.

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
