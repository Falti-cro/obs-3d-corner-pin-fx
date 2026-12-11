# 3D Corner Pin FX

An OBS Studio filter for perspective-transforming a source by moving its four corners.

## Editing

The four corner handles are manipulated directly in the OBS filter preview:

- Drag a corner to reposition it.
- Drag an edge to move that side.
- Hold **Shift** to move a side parallel.
- Hold **Shift** or **Alt** while dragging a corner to constrain movement to one dimension.
- Use the arrow keys while holding a corner for one-pixel adjustments.

The filter keeps the quad valid while it is being edited; corners cannot be dragged through one another to flip the shape.

## Other controls

- Zoom and rotation.
- 90-degree rotation buttons.
- Horizontal and vertical flip.
- Optional perspective guides inside the image, with an adjustable guide color.

## Requirements

- OBS Studio 28.1.2
- Windows x64

## Installation

Download either package from [GitHub Releases](https://github.com/Falti-cro/obs-3d-corner-pin-fx/releases):

- **OBS-3D-Corner-Pin-FX-vX.Y.Z.zip** — manual installation.
- **3D-Corner-Pin-FX-Setup-vX.Y.Z.exe** — Windows installer.

Close OBS Studio before installing, then restart OBS.

## Build

The project uses CMake, Visual Studio 2022 / MSVC and the OBS Studio plugin API. GitHub Actions builds the Windows x64 installer. Tagged versions (vX.Y.Z) are published as GitHub Releases.
