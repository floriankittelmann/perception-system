# Zurich UAS Racing - Perception System
## Content of the Repository
- **fs_zhaw_lidar_perecption**: Perception pipeline based on the LiDAR data
- **fs_zhaw_zed_perception**: Perception pipeline based on data from the ZED2i stereo camera
- **fs_zhaw_lidar_zed_calibration**: Package which is used for calibration of the coordinate systems between LiDAR and ZED2i stereo camera 
- **image_common**: Because there is a problem with the image_transport in ZED2i ROS2 Wrapper, the image_common release v3.0.0 needs to compiled as well. See https://github.com/stereolabs/zed-ros2-wrapper#known-issues. This folder may be removed in the future, when this issue is resolved in the next release.
- **zed-ros2-wrapper**: Publishes the ROS Topics for the ZED2i stereo camera. Because the ROS2-Wrapper is not available as package to install per sudo apt, this is checked in as submoodule in the repository

## Installation

### Clone Repository
The Repository contains two submodules:
- yolov5 from ultralytics: https://github.com/ultralytics/yolov5
- the zed-ros2-wrapper from stereolabs: https://github.com/stereolabs/zed-ros2-wrapper

Therefore it is needed to clone the repository with the `--recursive` flag, which should automatically clone as well the two above mentioned repositories to the correct place:
```
git clone --recursive https://github.zhaw.ch/FSZHAW/perception-system-fs22
```
**Known Issues**: It happened already that an error occured when checking out the submodules. I was able to fix it by going to the path of the submodules and reset the git branch. Solution found here: https://stackoverflow.com/questions/61163082/why-does-git-submodule-update-fail-with-fatal-remote-error-upload-pack-not-o
```
cd perception-system-fs22/zed-ros2-wrapper
git reset --hard origin/master
cd perception-system-fs22/fs_zhaw_zed_perception/fs_zhaw_zed_perception/yolov5
git reset --hard origin/master
```

### Installation of additional packages / dependencies
Usually all the dependencies are declared in the package description, which makes sure that the `rosdep install --from-paths src --ignore-src -r -y --rosdistro foxy` command installs all the dependencies automatically.
Unfortunately for some package it was not possible to make a declaration there.

**1. ZED2i SDK**

Check out the newest SDK Release here: https://www.stereolabs.com/developers/release/
Please download there the correct SDK-Release depending on your OS you are working on. **Be careful**: the installation installs the correct CUDA-version automatically. So don't try to install CUDA before manually. The installation script for the SDK takes care of it.
Please also remember the CUDA version you have installed with the script for the installation of PyTorch in the next step.

**2. PyTorch**

Install the PyTorch package by pip manually. On the PyTorch webpage (https://pytorch.org/) you can choose the combination.
![PyTorch Installation](doc/pytorch_installation.png)

Afterwards you can adjust the cuda version from the command. I choosed CUDA Version 11.5, because this was installed the ZED2i SDK installation script:
```
pip3 install torch==1.11.0+cu115 torchvision==0.12.0+cu115 torchaudio==0.11.0+cu115 -f https://download.pytorch.org/whl/cu115/torch_stable.html
```

**3. PCL Library**

The LiDAR pipeline needs the PCL Library for C++. This is not a ros-package and therefore it can not be declared as dependency in the ros package. But it is easily to install it by sudo apt command:
```
sudo apt install libpcl-dev
```

### Building the Colcon Workspace
Please make sure that the repository is cloned to the colcon workspace. Afterwards you can build the workspace with following commands which is here done with the ros2-distro foxy:
```
source /opt/ros/foxy/setup.bash
. ~/ros2_foxy/ros2-linux/setup.bash
cd <path-to-your-colcon-workspace>
rosdep install --from-paths src --ignore-src -r -y --rosdistro foxy
colcon build --symlink-install
. install/local_setup.bash
```

## Using the Perception System
Documentation of the Launch files and how to use them

## Update Submodules
The Code of the submodules should be regulary updated. Be carefull when doing that. The zed-ros2-wrapper works isolated for itself because it is ROS-Node, so it is less risky to update. But the yolov5 repository has neither a well defined api nor is available as a package. So in case they changed some part of the code, the the whole perception-system-fs22 package might not working accordingly anymore

```
cd perception-system-fs22
git pull --recurse-submodules
git push
```
