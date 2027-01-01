# PointPrep

For the **Owl** station laser scanner (model code `JMK8`): turns its project folder into a clean, coloured **E57** file, without
the vendor's desktop software. The result opens in Autodesk ReCap, CloudCompare and other point cloud programs.

Projects of other scanners cannot be opened. This project is not affiliated with the manufacturer.

![A scanned flat cropped open from above, with a measured distance](docs/screenshot.png)

What it does today, in a desktop application (Finnish and English) or on the command line:

- reads the project folder as the scanner writes it: raw data, station placements, factory calibration and photos
- computes the points from the raw data: denser and less noisy than the ready-made clouds, and also closer than 0.5 m
- corrects the calibration of the lidar from the scan itself, so that walls do not become double
- measures: one click gives the distance from a surface to what is opposite, like a laser distance meter; also between two parallel planes, facing each other or side by side at different depths, or two points
- refines the placement of the stations (point-to-plane ICP)
- colours the points from the original photos, taking into account what each camera can really see
- renders a 360° panorama per station from the same photos
- thins the points computed from the raw data to 5 mm, or to 3 mm for small things such as thin pipes
- levels the floors and turns the walls parallel to the axes, automatically or from a clicked floor and wall
- sets the origin by clicking: a point, or X, Y and Z separately from walls and the floor
- shows a floor grid at round coordinates and a navigation cube for looking straight from any side, and the directions of the axes
- shows the rooms from inside: a click on the number of a station goes there to look around in its panorama and to walk in the cloud
- crops the cloud with a box whose sides are dragged in the 3D view or typed in millimetres
- writes one E57 with a scan and a panorama per station, or everything merged into one cloud

## Supported scanner

Only the Owl, model code `JMK8`, and tested with one device. The program reads the folder as this scanner writes it, see
[docs/scanner-format.md](docs/scanner-format.md).

## Use

Windows: download the zip from [Releases](https://github.com/octanik/PointPrep/releases), unpack it and start `PointPrep.exe`.
Nothing is installed.

The program also works in macOS, where the shortcuts have Command instead of Ctrl, but there is no ready package for it yet.
From the source it starts with the .NET 10 SDK:

```
dotnet run --project src/PointPrep.App -c Release
```

Open the project folder (Ctrl+O, or drop it on the window), straighten, set the origin, crop (R, Enter accepts) and export
(Ctrl+E). Left drag orbits, right drag pans, the wheel zooms, F fits the view. Ctrl+Z undoes changes of orientation and origin,
Esc cancels a click command. The panoramas follow the stations and are never cropped.

To see past the ceiling and the walls, click the number of a station in the view, or press I for the nearest one. Inside, left drag
looks around, the wheel goes forwards and back, W A S D or the arrow keys walk, and the other numbers lead to the other stations.
At a station the view shows the panorama made of the photos of the scanner; P or the Photo button changes between it and the points.
It is right only from there, so walking away changes to the points, as does cropping. Measuring and the other click commands work
inside too, also on the photo. Esc goes back out.

The origin stays where it is when the cloud is turned, so orientation and origin can be set in any order. A click on a flat
surface uses the plane of the whole surface around it (up to 2 m), not the noise of one point.

The same on the command line:

```
dotnet run --project src/PointPrep.Cli -c Release -- info   <project folder>
dotnet run --project src/PointPrep.Cli -c Release -- export <project folder> -o scan.e57
```

`--scanner-points` takes the points as the scanner thinned them (quicker), `--spacing 3` changes the distance between the points (mm), `--merge` writes a single cloud, `--straighten` levels and turns the scan automatically, `--crop x0,y0,z0,x1,y1,z1` keeps only a box, `--save-panoramas <dir>` also saves the panoramas as JPEG. Run without arguments for all options.
The project folder is only read, never changed.

### Autodesk ReCap

Both layouts import into ReCap 2026 (26.1). When ReCap asks about the images in the file, choose to import them: the panoramas
become the RealViews of the stations. The import can also be tested without the user interface:

```
decap.exe --importWithLicense <output folder> <project name> --e57EnableImageImport scan.e57
```

## Limits

- Without the raw data (`StationN/taskN.bag`) the ready-made point clouds are used: sparser, noisier and nothing closer than 0.5 m.
- Reading the raw data takes about 5 seconds and a gigabyte of memory per station.
- The photos do not cover the area straight below the scanner and a small area straight above it. Those points take their
  colour from another station, or stay grey.
- The direction of a clicked wall is that of the clicked surface: a door or a cabinet can be a degree off the building.
- Edges of near objects can be ragged in the panorama.

## Structure

| Project | Contents |
|---|---|
| `PointPrep.Core` | geometry, PCD and ROS bag readers, E57 writer, thinning, station alignment; no dependencies |
| `PointPrep.Scanner` | scanner folder, raw data, camera model, colouring, panoramas (SkiaSharp) |
| `PointPrep.Viewer` | 3D view with the crop box, point picking, floor grid, navigation cube, axis arrows and station markers as Avalonia controls; knows nothing about scanners |
| `PointPrep.App` | desktop application (Avalonia) |
| `PointPrep.Cli` | `pointprep` command |

Tests use synthetic data only: `dotnet test PointPrep.slnx`. Never commit real scans; they contain photos and device
serial numbers.

## Packages

`packaging/windows.ps1` makes a zip with one program file that needs no .NET, and `packaging/macos.sh`, run in macOS, makes
`PointPrep.app`. Both come to `out/`. They sign the program when they are told how; see the beginning of each script.
The version is in `Directory.Build.props`.

## License

MIT. The licenses of the software it is made with are in [packaging/licenses](packaging/licenses/third-party.txt) and in the packages.
