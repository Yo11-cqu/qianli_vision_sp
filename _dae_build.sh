#!/bin/bash
# DSH temporary: set up Rust + system deps and build Daedalus (bevy_robomaster_simulator)
exec > /mnt/d/_trash/daedalus_build.log 2>&1
set -x
export DEBIAN_FRONTEND=noninteractive
sudo apt-get -o DPkg::Lock::Timeout=180 update -qq
sudo apt-get -o DPkg::Lock::Timeout=180 install -y -qq \
  build-essential pkg-config libssl-dev libasound2-dev libudev-dev \
  libx11-dev libxkbcommon-dev libwayland-dev libvulkan-dev \
  libxrandr-dev libxi-dev libxcursor-dev xvfb mesa-vulkan-drivers
echo "APT_EXIT=$?"

if ! command -v cargo >/dev/null 2>&1; then
  curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal
  echo "RUSTUP_EXIT=$?"
fi
source "$HOME/.cargo/env"
cargo --version
rustc --version

rm -rf "$HOME/daedalus"
cp -r /mnt/d/bevy_robomaster_simulator "$HOME/daedalus"
cd "$HOME/daedalus" || exit 9
cargo build --release
echo "BUILD_EXIT=$?"
ls -la target/release/daedalus 2>/dev/null
