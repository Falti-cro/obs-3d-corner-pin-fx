# 3D Corner Pin FX

A real-time 3D perspective and corner pin effect for OBS Studio.

**Adjust all four corners directly in the main OBS preview — no sliders, no separate editor window.**

## Requirements

- OBS Studio 28.1.2
- Windows x64
- Visual Studio 2022 / MSVC
- Qt 6.3.1 from the OBS 28 build dependencies
- CMake

## Installation

Open the [GitHub Releases](https://github.com/Falti-cro/obs-3d-pinfx/releases) page and download the latest **3D-Corner-Pin-FX-Setup-vX.Y.Z.exe** installer. Close OBS Studio, run the installer, and restart OBS Studio.

## Build and versioning

GitHub Actions builds against OBS Studio 28.1.2 and uploads a versioned Windows x64 installer. Tagged versions (vX.Y.Z) are published as GitHub Releases with the installer attached. Development builds use 0.2.0-dev; official releases use an explicit semantic version independent of the Actions run number.

## CI cache strategy

GitHub Actions caches the OBS Studio 28.1.2 source checkout and the built OBS SDK/dependencies separately from the plugin build. This allows subsequent plugin builds to reuse the expensive OBS build.
