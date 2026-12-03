
# UR5 Robot – Obstacle Avoidance Controller

## Project Description

The purpose of this project is to develop an obstacle avoidance controller for a UR5 robotic manipulator with six degrees of freedom (6-DOF).

The main objective is to move the end-effector from an initial position A to a desired position B while avoiding a spherical obstacle.

For this project, I developed two controllers:

- A basic controller that follows the desired trajectory without considering the obstacle.
- A designed controller that follows the desired trajectory while considering obstacle avoidance.

The calculations were developed using linear algebra equations and numerical methods in Python without using a specialized robotics toolbox.

## Project Objectives

- Model the kinematics of a 6-DOF robotic manipulator.
- Calculate the forward kinematics and Jacobian matrix.
- Develop a basic trajectory tracking controller.
- Use the redundancy of the robot for obstacle avoidance.
- Compare the performance of both controllers.
- Visualize the movement of the robot and its interaction with the obstacle.

## Mathematical Background

### Forward Kinematics

Forward kinematics is used to determine the position and orientation of the end-effector based on the joint angles of the robot.

$$
T_{06}(q)=T_{01}T_{12}T_{23}T_{34}T_{45}T_{56}
$$

Each transformation matrix represents the position and orientation of one coordinate frame with respect to the previous frame.

By multiplying these matrices, I can determine the position of the end-effector and the configuration of the robot.

### Jacobian Matrix

The Jacobian matrix relates the joint velocities to the Cartesian velocity of the end-effector.

$$
\dot{x}=J(q)\dot{q}
$$

Where:

- $J(q)$ is the Jacobian matrix.
- $\dot{q}$ represents the joint velocities.
- $\dot{x}$ represents the Cartesian velocity of the end-effector.

Since the UR5 has six joints and the position task only requires three Cartesian coordinates, the robot has redundant degrees of freedom that can be used for a secondary task such as obstacle avoidance.

### Position Error

The position error is calculated as the difference between the desired and actual position of the end-effector.

$$
e=x_d-x
$$

Where:

- $x_d$ is the desired position.
- $x$ is the actual position.
- $e$ is the position error.

This error is used to correct the movement of the robot as it follows the desired trajectory.

### Basic Controller

The basic controller uses the pseudoinverse of the Jacobian to calculate the joint velocities required to follow the desired trajectory.

$$
\dot{q}=J^{+}(q)v
$$

The desired Cartesian velocity is calculated using:

$$
v=\dot{x}_d+K_pe
$$

Where:

- $J^{+}$ is the pseudoinverse of the Jacobian.
- $K_p$ is the proportional gain.
- $e$ is the position error.
- $\dot{x}_d$ is the desired Cartesian velocity.

This controller focuses on following the desired trajectory without considering the obstacle.

Because of this, the robot may collide with the obstacle even when the end-effector is following the desired trajectory correctly.

### Designed Obstacle Avoidance Controller

The designed controller includes a secondary task that allows the robot to modify its configuration while following the desired trajectory.

$$
\dot{q}=J^{+}(q)v+\left(I-J^{+}(q)J(q)\right)\dot{q}_0
$$

Where:

- $I$ is the identity matrix.
- $\dot{q}_0$ represents the secondary obstacle avoidance task.
- $I-J^{+}J$ is the null-space projection matrix.

The null-space projection allows the robot to use its redundant degrees of freedom for obstacle avoidance while minimizing interference with the main position task.

For this project, the secondary task focuses on increasing the distance between the robot links and the spherical obstacle.

Instead of only considering the position of the end-effector, the controller also considers the configuration of the robot.

### Joint Position Update

After calculating the joint velocities, the joint positions are updated using numerical integration.

$$
q_{k+1}=q_k+\dot{q}_k\Delta t
$$

Where:

- $q_k$ is the current joint configuration.
- $\dot{q}_k$ is the calculated joint velocity.
- $\Delta t$ is the simulation time step.

This calculation is repeated throughout the simulation to update the configuration of the robot.

## Development Environment

This project was developed and tested using Ubuntu through Windows Subsystem for Linux (WSL2).

The main tools used during development were:

- Windows Subsystem for Linux (WSL2).
- Ubuntu.
- Python 3.
- NumPy.
- Matplotlib.
- FFmpeg.
- Visual Studio Code.

NumPy was used for matrix operations, linear algebra, and numerical calculations. Matplotlib was used to generate plots, visualizations, and animations.

The robot kinematics and controllers were developed without using a specialized robotics toolbox.

## Project Files

| File | Description |
| --- | --- |
| `main.py` | Defines the simulation, desired trajectory, obstacle, and comparison between controllers. |
| `robot.py` | Contains the robot geometry, forward kinematics, and Jacobian calculations. |
| `controller.py` | Contains the basic and designed controllers. |
| `visualization.py` | Generates the robot visualization and simulation videos. |
| `requirements.txt` | Contains the required Python libraries. |
| `comparison.png` | Comparison between both controllers. |
| `designed_views.png` | Different views of the designed controller. |
| `videos/` | Contains the simulation videos. |
| `index.html` | Project homepage. |
| `README.md` | Project documentation and execution instructions. |

The Python files include comments explaining the different sections of the code, the calculations performed, and the purpose of the equations used.

## Installation and How to Run the Project

The following instructions assume that the user is starting with a new Windows computer that does not have Ubuntu, Python, or any of the required libraries installed.

Since the project was developed using Ubuntu through WSL2, the following steps are recommended to reproduce the same development environment.

The project may also run directly on other operating systems because it uses Python and numerical libraries, but those environments have not been tested.

### Step 1: Install Windows Subsystem for Linux (WSL2)

Open Windows PowerShell as an administrator.

Run the following command:

```powershell
wsl --install -d Ubuntu
```

This installs Windows Subsystem for Linux and Ubuntu.

Restart the computer if Windows requests it.

After restarting, open Ubuntu from the Windows Start menu.

Ubuntu may ask the user to create a username and password during the first installation.

To verify that Ubuntu is using WSL2, open PowerShell and run:

```powershell
wsl -l -v
```

Ubuntu should appear in the list with version 2.

If the user already has Ubuntu installed directly on their computer, this step can be skipped.

### Step 2: Update Ubuntu

Open the Ubuntu terminal and run:

```bash
sudo apt update
```

This updates the package information used by Ubuntu.

### Step 3: Install Python and the Required Tools

Inside the Ubuntu terminal, run:

```bash
sudo apt install python3 python3-pip python3-venv git
```

These packages install Python, the Python package installer, virtual environment support, and Git.

To verify that Python was installed correctly, run:

```bash
python3 --version
```

To verify that Git was installed correctly, run:

```bash
git --version
```

### Step 4: Download the Project

Inside the Ubuntu terminal, run:

```bash
git clone https://github.com/priscilagarnicachavira-art/UR5-Obstacle-avoidance-.git
```

Once the repository has been downloaded, enter the project folder:

```bash
cd UR5-Obstacle-avoidance-
```

To verify that the project files are available, run:

```bash
ls
```

The terminal should display the Python files, requirements.txt, README.md, and the other project files.

### Step 5: Create a Virtual Environment (Recommended)

A virtual environment was not used during the development of this project. However, creating one is recommended for new users to avoid dependency conflicts and provide a clean installation.

To create a virtual environment, run:

```bash
python3 -m venv venv
```

To activate the virtual environment, run:

```bash
source venv/bin/activate
```

Once the environment is activated, `(venv)` should appear at the beginning of the terminal.

This step keeps the libraries required for the project separate from the libraries installed on the rest of the system.

### Step 6: Install the Required Python Libraries

With the virtual environment activated, run:

```bash
python -m pip install -r requirements.txt
```

This installs the libraries listed in the requirements.txt file.

The main libraries required for this project are:

- NumPy: Used for linear algebra, matrix operations, and numerical calculations.
- Matplotlib: Used for plotting, visualization, and animation.

To verify that the libraries were installed correctly, run:

```bash
python -c "import numpy; import matplotlib; print('Libraries installed correctly')"
```

The project does not require MATLAB, ROS, ROS2, or a specialized robotics toolbox.

### Step 7: Install FFmpeg

FFmpeg is used to generate the simulation videos in MP4 format.

Inside the Ubuntu terminal, run:

```bash
sudo apt install ffmpeg
```

To verify that FFmpeg was installed correctly, run:

```bash
ffmpeg -version
```

This step is required for generating new MP4 videos. It can be skipped if the user only wants to run the numerical simulation or watch the videos already included in the repository.

### Step 8: Install Graphical Display Support

Matplotlib uses a graphical interface to display the simulation figures.

For Ubuntu, Tkinter support can be installed using:

```bash
sudo apt install python3-tk
```

For Windows users running Ubuntu through WSL2, graphical application support is also needed if the user wants to display interactive figures.

On supported Windows installations, WSLg provides this functionality.

If graphical applications are not working, open Windows PowerShell and run:

```powershell
wsl --update
```

Restart WSL if necessary:

```powershell
wsl --shutdown
```

Then open Ubuntu again, navigate to the project folder, and reactivate the virtual environment.

### Step 9: Run the Main Simulation

Make sure the terminal is located inside the project folder.

Run the following command:

```bash
python main.py
```

If running the project without a virtual environment, use:

```bash
python3 main.py
```

The program runs the basic controller and the designed controller using the same desired trajectory and obstacle position.

This allows the user to compare the performance of both controllers and analyze the obstacle avoidance behavior.

### Step 10: Run the Robot Visualization

To generate the robot visualization, run:

```bash
python visualization.py
```

If running without a virtual environment, use:

```bash
python3 visualization.py
```

The visualization shows the movement of the UR5 robot, the spherical obstacle, and the performance of both controllers.

The simulation videos already included in the repository can also be accessed through the videos folder.

### Step 11: Modify the Obstacle Position

The obstacle position and other simulation parameters can be modified inside the main.py file.

The user can open the file using a text editor or Visual Studio Code.

Changing the obstacle position allows the user to evaluate the performance of the designed controller under different conditions.

After modifying the parameters, save the file and run the simulation again:

```bash
python main.py
```

The visualization can also be generated again:

```bash
python visualization.py
```

### Step 12: Run the Project Again in the Future

If Ubuntu has been closed, there is no need to repeat the installation process.

Open Ubuntu and navigate to the project folder:

```bash
cd ~/UR5-Obstacle-avoidance-
```

Activate the virtual environment:

```bash
source venv/bin/activate
```

Run the simulation:

```bash
python main.py
```

To run the visualization:

```bash
python visualization.py
```

## Simulation Results

### Basic Controller vs. Designed Controller

![Controller Comparison](comparison.png)

The basic controller follows the desired trajectory without considering the obstacle.

The designed controller introduces a secondary task that allows the robot to modify its configuration while following the desired trajectory.

This comparison demonstrates the importance of considering the entire robot configuration instead of only controlling the position of the end-effector.

### Designed Controller – Different Views

![Designed Controller Views](designed_views.png)

Different views of the robot are included to better understand its movement and position with respect to the spherical obstacle.

These views also help visualize the clearance between the robot links and the obstacle.

## Simulation Videos

### Basic Controller vs. Designed Controller

[Watch or download the comparison video](videos/comparison.mp4)

This video shows the difference between the basic controller and the designed obstacle avoidance controller.

### Designed Controller – Different Views

[Watch or download the designed controller video](videos/designed_views.mp4)

This video shows the movement of the robot from different perspectives to better understand the obstacle avoidance behavior.

## Project Homepage

The project homepage includes the project description, mathematical background, images, simulation videos, and access to the source code.

[Open Project Homepage](https://priscilagarnicachavira-art.github.io/UR5-Obstacle-avoidance-/)

## Troubleshooting

### Ubuntu is not opening

Verify that WSL is installed by running the following command in Windows PowerShell:

```powershell
wsl -l -v
```

If necessary, update WSL:

```powershell
wsl --update
```

### Python is not installed

Run the following command inside Ubuntu:

```bash
sudo apt install python3 python3-pip python3-venv
```

### NumPy or Matplotlib is not found

Activate the virtual environment:

```bash
source venv/bin/activate
```

Install the required libraries again:

```bash
python -m pip install -r requirements.txt
```

### Python cannot find a project file

Make sure the terminal is located inside the project folder.

To check the current location, run:

```bash
pwd
```

To display the files inside the folder, run:

```bash
ls
```

### FFmpeg is not found

Install FFmpeg using:

```bash
sudo apt install ffmpeg
```

Verify the installation:

```bash
ffmpeg -version
```

### The simulation figures are not displaying

Make sure graphical applications are supported by the WSL installation.

Install Tkinter support if necessary:

```bash
sudo apt install python3-tk
```

## Conclusion

For this project, I developed an obstacle avoidance controller for a UR5 robotic manipulator using linear algebra equations and numerical calculations.

The basic controller was used as a reference to demonstrate the limitations of following a desired trajectory without considering obstacles.

The designed controller uses the redundancy of the robot to introduce a secondary obstacle avoidance task through null-space projection.

This project helped me better understand how forward kinematics, the Jacobian matrix, the pseudoinverse, and null-space projection can be combined to control a robotic manipulator and perform more than one task.

It also allowed me to apply the concepts learned in class to a simulation and evaluate the performance of the controller under different obstacle positions.

