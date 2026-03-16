# AGCMapping_modified
A modified version for AGCMapping.
### Dependencies
The codes are tested on Ubuntu 20.04 and RTX 3060.
1. Install [cuda-11.3](https://developer.nvidia.com/cuda-11.3.0-download-archive). 

2. Create the anaconda environment.
```sh
conda create -n AGCMapping python=3.8
conda activate AGCMapping
```

3. [PyTorch](https://pytorch.org/).
```sh
pip install torch==1.10.0+cu113 torchvision==0.11.1+cu113 torchaudio==0.10.0+cu113 -f https://download.pytorch.org/whl/torch_stable.html
```

4. [MinkowskiEngine](https://github.com/NVIDIA/MinkowskiEngine).
```sh
conda install openblas-devel -c anaconda
git clone https://github.com/NVIDIA/MinkowskiEngine.git
cd MinkowskiEngine
export CXX=g++-7
git checkout v0.5.4 
python setup.py install --blas_include_dirs=${CONDA_PREFIX}/include --blas=openblas
cd ..
```

5. Install python requirements.
```sh
pip install setuptools==58.0.4
pip install tqdm open3d tensorboard pandas matplotlib ptflops pillow==10.2.0 timm==0.9.2 rospkg==1.6.1
```

6. Install torchsparse.
```
git clone https://github.com/mit-han-lab/torchsparse.git
git checkout -v 1.4.0
cd torchsparse
python setup.py install
```

7. Install Eigen 3.4.0 and GTSAM 4.0.3. 

Remember to use Eigen 3.4.0 when building GTSAM. Edit the CMakeLists.txt as follows:
```
option(GTSAM_USE_SYSTEM_EIGEN "Find and use system-installed Eigen. If 'off', use the one bundled with GTSAM" ON)
option(GTSAM_WITH_EIGEN_UNSUPPORTED "Install Eigen's unsupported modules" OFF)

# Switch for using system Eigen or GTSAM-bundled Eigen
if(GTSAM_USE_SYSTEM_EIGEN)

	set(EIGEN3_INCLUDE_DIR "$ENV{HOME}/agcmapping_ws/third_party/eigen-3.4.0/include/eigen3")
```

8. Other requirements.

Following the setup file of `FAST_LIO`.

## Test the ground-aerial mapping
```sh
1. mkdir catkin_ws && cd catkin_ws
2. mkdir src
3. mkdir -p result/{aerial,ground,log,pcd,poses}
4. cd src && git clone https://github.com/Yangrlan/AGCMapping_modified.git
5. cd .. && catkin_make
6. source devel/setup.bash
7. roslaunch ga_slam run_main.launch
8. roslaunch fast_lio run_all.launch
9. rosrun ga_slam generate_gd_corrs.py
10. rosbag play your.bag
```
Remember to modify the file path in `main.yaml` and `generate_gd_corrs.py`.

After playing the bag, check the mapping result using pcl_viewer:
```
cd ./result/pcd
pcl_viewer -bc 255,255,255 -fc 255,0,0 ground.pcd -fc 0,255,0 aerial.pcd
```
Visualize the trajectories:
```
cd ./result
evo_traj tum --ref=tum_uav.txt tum_ugv.txt -p
```

### Known Issues
1. Solve the Eigen linking problem:
```
sudo mv /usr/include/eigen3 /usr/include/eigen3.system
sudo ln -s ./eigen-3.4.0 /usr/include/eigen3
```
