# Point Cloud Library (PCL) Pose Estimation Using FPFH Descriptors and GICP
This repository contains files for an attempt to automate scan body recognition in a dental arch.
> [!CAUTION]
> This is a work in progress and needs refinement.
> ![Example](Example.PNG)

## Requirements (see CmakeLists file) for install:
- [polyscope]('https://polyscope.run/building/')
- PCL 

Adjust CMakeSettings.json so vcpkg can find PCL:
 ```json
"cmakeToolchain": "PATH/vcpkg/scripts/buildsystems/vcpkg.cmake"
```
Install PCL with vcpkg on Windows:```PS> .\vcpkg install pcl"```
Add Polyscope on Windows by editing CMakeLists file ```add_subdirectory("YOUR/PATH/polyscope" "polyscope")``` 
## Usage (PowerShell)
Release_FPFH direcotry contains "alignment_FPFH.exe"
Example usage in terminal:
 ```
./alignment_FPFH --feature_radius 1.2 --scan_count 6 --setMaxCorrespondenceDistance 2 --dist_remove 2 --Target "PATH/CONTAINING/TARGET/MODEL.stl" --Source "PATH/CONTAINING/SOURCE/MODEL.stl"
```