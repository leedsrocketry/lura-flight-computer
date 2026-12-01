# Dev environment for the whole repo:
#   - stable Rust for `proto` and `ground`
#   - the thumbv7em-none-eabihf target (Cortex-M4F) for `onboard` on the STM32G474
#   - probe-rs for flashing and defmt/RTT logging over SWD (ST-LINK, J-Link, ...)
FROM mcr.microsoft.com/devcontainers/rust:1

ARG PROBE_RS_VERSION=0.32.0

# libudev is needed by probe-rs to talk to USB debug probes.
RUN apt-get update \
    && export DEBIAN_FRONTEND=noninteractive \
    && apt-get install -y --no-install-recommends libudev-dev pkg-config \
    && rm -rf /var/lib/apt/lists/*

USER vscode

RUN rustup target add thumbv7em-none-eabihf

# cargo-binstall downloads prebuilt binaries instead of compiling them (much faster).
RUN curl -L --proto '=https' --tlsv1.2 -sSf \
        https://raw.githubusercontent.com/cargo-bins/cargo-binstall/main/install-from-binstall-release.sh \
        | bash \
    && cargo binstall -y --locked "probe-rs-tools@${PROBE_RS_VERSION}"
