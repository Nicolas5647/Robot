# Robot

Simulation of various robots using Gaussian splatting rendering with the Sofa.PointCloud plugin and other SOFA plugins.

## Clone the repository

```bash
git clone --recurse-submodules https://github.com/Nicolas5647/Robot.git
```

If you already cloned the repository without submodules, initialize them manually:

```bash
git submodule update --init --recursive
```

## Installation 

1. Clone SOFA (on the master branch): `git clone git@github.com:sofa-framework/sofa.git`
2. Compile SOFA from source following the instructions from the SOFA website: https://www.sofa-framework.org/download/. Once done test the default simulation to ensure SOFA is working correctly. In a terminal, navigate to the build directory and run: `./bin/runSofa`.
3. Clone the required plugins into a single directory e.g. `plugins`. Create the following structure:
    ```
    |-- SOFA
      |-- plugins
      |   |-- ModelOrderReduction
      |   |-- RigidBodyDynamics
      |   |-- Sofa.PointCloud
      |   |-- SofaGLFW
      |   |-- SofaPython3
      |   |-- SoftRobots
      |   |-- SoftRobots.Inverse  
      |   |-- STLIB
      |   |-- CMakeLists.txt
      |-- build
      |-- src
    ```
    - SofaPython3:   
        `git clone git@github.com:sofa-framework/SofaPython3.git`
    - SofaGLFW (on the robotics branch if you use `git@github.com:SofaComplianceRobotics/SofaGLFW.git`):   
        `git clone git@github.com:sofa-framework/SofaGLFW.git`  
    - RigidBodyDynamics:     
        `git clone git@github.com:sofa-framework/RigidBodyDynamics.git`
    - SoftRobots:  
        `git clone git@github.com:SofaDefrost/SoftRobots.git`
    - SoftRobot.Inverse:  
        `git@github.com:SofaDefrost/SoftRobots.Inverse.git`
    - STLIB:  
        `git clone git@github.com:SofaDefrost/STLIB.git`
    - Sofa.PoitCloud:   
        `git clone --recurse-submodules git@github.com:CRIStAL-PADR/Sofa.PointCloud.git`
    - ModelOrderReduction:   
        `git clone git@github.com:SofaDefrost/ModelOrderReduction.git`
4. Add the plugins to SOFA by editing the `CMakeLists.txt` file in the `plugins` directory:
    ```cmake
    cmake_minimum_required(VERSION 3.22)

    sofa_add_subdirectory(plugin SofaPython3 SofaPython3 ON)
    sofa_add_subdirectory(plugin SoftRobots SoftRobots ON)
    sofa_add_subdirectory(plugin SoftRobots.Inverse SoftRobots.Inverse ON)
    sofa_add_subdirectory(plugin SofaGLFW SofaGLFW ON)
    sofa_add_subdirectory(plugin STLIB STLIB ON)
    sofa_add_subdirectory(plugin RigidBodyDynamics Sofa.RigidBodyDynamics ON)
    sofa_add_subdirectory(plugin Sofa.PointCloud  Sofa.PointCloud ON)
    sofa_add_subdirectory(plugin ModelOrderReduction ModelOrderReduction ON)
    ```
5. Add to Cmake the path to the CMakeLists.tkt file by adding the following variable: `SOFA_EXTERNAL_DIRECTORIES=PATH_TO_/plugins` 
6. Install pinocchio (to model the rigid robot):
    1. Follow installation procedure from: https://stack-of-tasks.github.io/pinocchio/download.html
    2. In CMake: `CMAKE_PREFIX_PATH = /opt/openrobots/lib/cmake/`
7. Now that the plugins have been added you can recompile SOFA.

## How to run the simulation

1. Add SOFA to your PATH. In a terminal, run:
    ```bash
    export SOFA_ROOT=PATH_TO_SOFA/build
    export PATH=$SOFA_ROOT/bin:$PATH
    export PYTHONPATH=$SOFA_ROOT/lib/python3/site-packages
    ```
2. In the same terminal, launch the simulation by running:
    ```bash
    runSofa -l SofaPython3,SofaImGui -g imgui inverse.py
    ```
    - `inverse.py`: Spot follows the animations using inverse kinematics
    - `collision.py`: Spot is subject to gravity and moves forward through foot friction
    - `trunk.py`: Trunk follows target using inverse kinematics
    - `sofiaSixLegs.py`: six-legged soft robot with reduced legs, steered with the arrow keys
    - `meshAnimation.py`: replays a joint animation on Spot and records the feet positions