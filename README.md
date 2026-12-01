# Custom Flight Computer

Primary avionics, tracking, and telemetry, built for the STM32G474RE (Cortex-M4F, 170 MHz).

## Layout

| Crate | Runs on | Purpose |
|---|---|---|
| `proto/` | both | Shared `no_std` code: message types, encoding, CRC |
| `onboard/` | STM32G474RE | Flight firmware (bare-metal Rust, Embassy async, `embassy-stm32` HAL) |
| `ground/` | your computer | Ground station: receives and decodes telemetry |

`proto` and `ground` form a Cargo workspace at the repository root. `onboard` is kept out of the workspace because it builds for the `thumbv7em-none-eabihf` target with its own linker scripts and runner; build it from inside `onboard/`. Everything uses stable Rust.

## Dev container

`.devcontainer/` contains a ready-made environment with stable Rust, the `thumbv7em-none-eabihf` target, and probe-rs. Open the repository in VS Code with the Dev Containers extension and choose **Reopen in Container** (Docker must be running).

**Flashing from the container:** Docker Desktop on macOS and Windows cannot pass USB devices into containers. Build inside the container, then flash from a terminal on your computer (this needs probe-rs installed there):

```sh
probe-rs run --chip STM32G474RETx onboard/target/thumbv7em-none-eabihf/release/onboard
```

On a Linux host, `runArgs` in `.devcontainer/devcontainer.json` gives the container your USB devices, and `cargo run --release` will flash directly.

## Manual setup

```sh
rustup target add thumbv7em-none-eabihf
cargo install probe-rs-tools --locked   # or see https://probe.rs/docs/getting-started/installation/
```

## Onboard firmware

Connect the board through an SWD debug probe (ST-LINK, J-Link, or the ST-LINK on a Nucleo-G474RE), then build, flash, and stream logs:

```sh
cd onboard
cargo run --release
```

Logs use [defmt](https://defmt.ferrous-systems.com/) over RTT, so they appear in the `probe-rs run` output rather than on a serial port. Set the level with `DEFMT_LOG` (default `debug`, in `onboard/.cargo/config.toml`). Use `cargo build --release` to build without flashing.

## Ground station and tests

From the repository root:

```sh
cargo run -p ground
cargo test
```
