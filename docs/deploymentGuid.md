# GeoLayer-X Deployment Guide

## Build output

The CMake build writes runtime binaries to `deployment\bin`. When
`GLX_DEPLOY_QT` is enabled (the default on Windows), `windeployqt` installs
the Qt runtime and its plugins/QML modules in `deployment\apps\qt`.

```text
deployment\
|-- apps\
|   `-- qt\
|       |-- Qt runtime DLLs
|       |-- platforms\
|       |-- imageformats\
|       |-- plugins and QML modules
|       `-- ...
|-- bin\
|   |-- GeoLayer-X.exe
|   |-- glx.env
|   |-- glx.bat
|   |-- glx_app.dll
|   |-- glx_core.dll
|   |-- other runtime DLLs
|   |-- plugins\
|   |-- settings.ini
|   `-- ...
|-- data\
|   |-- osg\
|   `-- osgearth\
|-- share\
|   |-- osgearth\shaders
|   |-- proj
|   |-- gdal
|   `-- ...
`-- resources\
    `-- ...
```

The `data`, `share`, and `resources` directories contain runtime assets from
the dependencies and application that are not installed by Qt deployment.
Include the assets required by the libraries and features enabled in your
build.

## Qt runtime deployment

On Windows, the build's post-build step runs `windeployqt` on the launcher and
application DLLs. It places Qt DLLs, platform plugins, and the QML dependencies
it detects in:

```text
deployment\apps\qt
```

The matching Qt installation must be available when configuring the project.
If `windeployqt` is not found automatically, set `WINDEPLOYQT_EXECUTABLE` to
its full path. To disable the post-build step, configure with:

```powershell
cmake --preset vcpkg-release -DGLX_DEPLOY_QT=OFF
```

The deployment omits Qt translations, QML debugging tools, generic touch
input, unused Quick Controls styles, and the Visual C++ redistributable
installer. The application selects the Fusion Quick Controls style; Basic and
Material modules are retained for its QML imports. Install the matching
Microsoft Visual C++ Redistributable separately on machines that do not
already have it. Other Qt modules and runtime plugins referenced by the app's
linked libraries and QML imports are still deployed. The SQLite driver,
Windows TLS backend, and common GIF, JPEG, SVG, and WebP image handlers are
retained; unused SQL drivers, uncommon image handlers, OpenSSL, and vector
image plugins are excluded. Adjust the plugin exclusions in
`cmake/DeployQt.cmake` if the application adds a dependency on one of them.

## Runtime environment

The launcher reads `glx.env` from the same directory as `GeoLayer-X.exe`.
Keep the file at `deployment\bin\glx.env`. It derives `GLX_ROOT` as the parent
of `bin`, then uses paths relative to that root.

The Qt settings in `glx.env` and `glx.bat` point to the deployed runtime:

```text
PATH=%GLX_ROOT%\apps\qt;%PATH%
QT_PLUGIN_PATH=%GLX_ROOT%\apps\qt
QT_QPA_PLATFORM_PLUGIN_PATH=%GLX_ROOT%\apps\qt\platforms
QML2_IMPORT_PATH=%GLX_ROOT%\apps\qt\qml
```

Keep the OSG, osgEarth, GDAL, PROJ, and font environment settings in these
files consistent with the locations of their runtime plugins and data.
`glx.bat` is useful when launching from a console; the executable normally
loads `glx.env` itself.

## Installing to a different prefix

The runtime build output and CMake install prefix are separate settings.
`CMAKE_OUTPUT_DIR` controls the repository's `deployment` build output.
`CMAKE_INSTALL_PREFIX` controls the destination used by `cmake --install`.
When installing to a custom prefix, place the launcher environment file and
runtime assets alongside the installed binaries, and update their relative
paths if the directory structure differs from the layout above.

## Launch

Run the launcher from the repository root:

```powershell
.\deployment\bin\GeoLayer-X.exe
```

For console logging, pass `--debug`:

```powershell
.\deployment\bin\GeoLayer-X.exe --debug
```
