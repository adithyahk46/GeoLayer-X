# Building GeoLayer-X and osgEarth

This guide covers the Windows x64 dependency setup and build flow for
GeoLayer-X. It assumes Visual Studio 2022, CMake, Ninja, and vcpkg are
installed. The commands use `C:\src` as a workspace directory; replace it
with your preferred location.

## 1. Set up vcpkg

Clone and bootstrap vcpkg if it is not already installed:

```powershell
git clone https://github.com/microsoft/vcpkg.git C:\vcpkg
Set-Location C:\vcpkg
.\bootstrap-vcpkg.bat
```

Set `VCPKG_ROOT` to the vcpkg checkout. For the current PowerShell session:

```powershell
$env:VCPKG_ROOT = "C:\vcpkg"
```

Install the base packages used by the dependency build:

```powershell
.\vcpkg.exe install "icu[*]:x64-windows" "doxygen[*]:x64-windows"
.\vcpkg.exe install "osg[*]:x64-windows"
.\vcpkg.exe install basisu:x64-windows
```

If the osgEarth build requires the OpenGL 3 profile, set
`osg_OPENGL_PROFILE` to `GL3` in the `x64-windows` triplet before installing
OSG. Rebuild the affected vcpkg package after changing the triplet.

## 2. Build Cesium Native (if required)

Clone Cesium Native with its submodules:

```powershell
$workspace = "C:\src"
New-Item -ItemType Directory -Force $workspace | Out-Null
Set-Location $workspace
git clone --recurse-submodules https://github.com/CesiumGS/cesium-native.git
Set-Location cesium-native
```

Copy the preset file supplied by the Cesium Native checkout, then configure it
with the vcpkg toolchain. Set `CMAKE_INSTALL_PREFIX` to a local install
directory and adjust `ICU_INCLUDE_DIR` if needed:

```powershell
Copy-Item doc\cmake-presets\CMakeUserPresets.json .
cmake --preset vcpkg-windows-vs `
  -DICU_INCLUDE_DIR="C:\vcpkg\installed\x64-windows\include" `
  -DCMAKE_INSTALL_PREFIX="$PWD\install" `
  -DCMAKE_DEBUG_POSTFIX=d --fresh
cmake --build build --config Debug --parallel
cmake --build build --config Release --parallel
cmake --install build --config Debug
cmake --install build --config Release
```

If you do not use that preset, configure with the vcpkg toolchain file and set
the same install prefix manually. Keep the resulting install directory for
osgEarth's `CMAKE_PREFIX_PATH`.

## 3. Build osgEarth

Clone osgEarth and its submodules:

```powershell
$workspace = "C:\src"
Set-Location $workspace
git clone --recurse-submodules https://github.com/adithyahk46/osgearth.git
Set-Location osgearth
```

Configure an install prefix for the build. Include the vcpkg package prefix and
any separately installed dependencies (for example Cesium Native) in
`CMAKE_PREFIX_PATH`. Replace the example paths with paths on your machine:

```powershell
$env:CMAKE_PREFIX_PATH = "C:\vcpkg\installed\x64-windows;C:\path\to\cesium-native\install"
cmake -S . -B build\Release -G "Visual Studio 17 2022" `
  -DCMAKE_INSTALL_PREFIX="$PWD\install\Release" `
  -DCESIUM_NATIVE_DIR="C:\path\to\cesium-native\install"
cmake --build build\Release --config Release --parallel
cmake --install build\Release --config Release
```

If Cesium Native is not used, omit its path from `CMAKE_PREFIX_PATH`.

## 4. Build GeoLayer-X

From the GeoLayer-X repository root, open a Visual Studio x64 developer
terminal and configure/build with the included vcpkg preset:

```powershell
cmake --preset vcpkg-release
cmake --build --preset vcpkg-release --parallel 4
```

The preset uses the `x64-windows` triplet and enables Qt runtime deployment.
Set `CMAKE_PREFIX_PATH` to include your osgEarth install prefix if CMake cannot
find `osgEarthConfig.cmake`. The preset currently points to `C:\vcpkg`; if
vcpkg is installed elsewhere, change `CMAKE_TOOLCHAIN_FILE` in
`CMakePresets.json` or override it when configuring. To build Debug instead,
use `vcpkg-debug` in both commands.

Launch the built application from the repository root:

```powershell
.\deployment\bin\GeoLayer-X.exe
```

See [deploymentGuid.md](./deploymentGuid.md) for the output directory layout
and runtime environment configuration.

## Cesium ion credentials

Do not put Cesium ion tokens in source files or documentation. If your
application workflow needs a token, supply it through a protected local
environment variable or secret manager, for example:

```powershell
$env:OSGEARTH_CESIUMION_KEY = "<your Cesium ion token>"
```
