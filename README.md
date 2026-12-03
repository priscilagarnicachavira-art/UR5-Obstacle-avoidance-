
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
- Visualize the movement of the robot.

## Mathematical Background

### Forward Kinematics

Forward kinematics is used to calculate the position and orientation of the end-effector based on the joint angles of the robot.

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
- $\dot{x}$ represents the Cartesian velocity.

Since the UR5 has six joints and the position task only requires three Cartesian coordinates, the remaining degrees of freedom can be used for a secondary task such as obstacle avoidance.

### Position Error

The position error is calculated as the difference between the desired and actual position of the end-effector.

$$
e=x_d-x
$$

This error is used to correct the movement of the robot as it follows the desired trajectory.

### Basic Controller

The basic controller uses the pseudoinverse of the Jacobian to calculate the joint velocities.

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

This controller focuses on following the desired trajectory without considering the obstacle. Because of this, the robot may collide with the obstacle even if the end-effector is following the desired trajectory.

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

The Python files contain comments explaining the equations, calculations, and purpose of the different sections of the code.

## Installation and How to Run the Project

The following instructions explain how to download and run the project on a computer that does not have Python or the required libraries installed.

This project was developed using Python on Ubuntu through Windows Subsystem for Linux (WSL). However, WSL is not required to run the project.

The project does not require MATLAB, ROS, ROS2, or a specialized robotics toolbox.

### Step 1: Install Python

For Windows or macOS, download Python from:

https://www.python.org/downloads/

Python 3.12 is recommended.

If using Windows, select the "Add Python to PATH" option during installation if available.

After installing Python, open Command Prompt on Windows and type:

```bash
python --version
```

For macOS, open Terminal and type:

```bash
python3 --version
```

If using Ubuntu, open the terminal and run:

```bash
sudo apt update
sudo apt install python3 python3-pip python3-venv
```

Verify the installation:

```bash
python3 --version
```

### Step 2: Download the Project

Open this GitHub repository:

https://github.com/priscilagarnicachavira-art/UR5-Obstacle-avoidance-

1. Click on the green "Code" button.
2. Select "Download ZIP".
3. Extract the downloaded ZIP file.
4. Open the extracted project folder.

Git is not required when downloading the project as a ZIP file.

### Step 3: Open the Terminal

Open a terminal inside the extracted project folder.

For Windows, open the project folder in File Explorer, type `cmd` in the address bar, and press Enter.

For Ubuntu or macOS, open the terminal and use the `cd` command to navigate to the extracted project folder.

Make sure the terminal is located inside the folder containing the Python files and `requirements.txt`.

### Step 4: Create a Virtual Environment (Recommended)

A virtual environment was not used during the development of this project. However, creating one is recommended for new users to avoid conflicts with other Python libraries and provide a clean installation.

For Windows:

```bash
python -m venv venv
```

For Ubuntu or macOS:

```bash
python3 -m venv venv
```

Activate the virtual environment.

For Windows Command Prompt:

```bash
venv\Scripts\activate.bat
```

For Ubuntu or macOS:

```bash
source venv/bin/activate
```

Once activated, `(venv)` should appear at the beginning of the terminal.

### Step 5: Install the Required Libraries

Install the required Python libraries using:

```bash
python -m pip install -r requirements.txt
```

The main libraries used in this project are:

- NumPy: Used for matrix operations, linear algebra, and numerical calculations.
- Matplotlib: Used for plotting, visualization, and animation.

If running the project without a virtual environment, use `python3` instead of `python` on Ubuntu or macOS.

### Step 6: Run the Main Simulation

Once the required libraries are installed, run:

```bash
python main.py
```

If using Ubuntu or macOS without a virtual environment, run:

```bash
python3 main.py
```

The program runs both controllers and allows the user to compare their performance using the same desired trajectory and obstacle position.

### Step 7: Install FFmpeg (Optional)

FFmpeg is used to generate MP4 simulation videos.

This step is not required if the user only wants to run the main simulation or watch the videos already included in the repository.

For Ubuntu:

```bash
sudo apt install ffmpeg
```

For Windows, open Command Prompt and run the following command if Windows Package Manager is available:

```bash
winget install --id Gyan.FFmpeg -e
```

For macOS, if Homebrew is installed:

```bash
brew install ffmpeg
```

Homebrew can be downloaded from:

https://brew.sh/

FFmpeg can also be downloaded from:

https://ffmpeg.org/download.html

Verify the installation by running:

```bash
ffmpeg -version
```

If the command is not recognized, restart the terminal and make sure FFmpeg is added to the system PATH.

### Step 8: Run the Visualization

To generate the robot visualization, run:

```bash
python visualization.py
```

If using Ubuntu or macOS without a virtual environment:

```bash
python3 visualization.py
```

The visualization shows the movement of the UR5 robot and its position with respect to the spherical obstacle.

### Step 9: Modify the Obstacle Position

The obstacle position and other simulation parameters can be modified inside the `main.py` file.

This allows the user to test different obstacle positions and analyze how the designed controller responds under different conditions.

After modifying the parameters, save the file and run the simulation again.

## Simulation Results

### Basic Controller vs. Designed Controller

![Controller Comparison](comparison.png)

The basic controller follows the desired trajectory without considering the obstacle.

The designed controller introduces a secondary task that allows the robot to modify its configuration while following the desired trajectory.

This comparison helps demonstrate the importance of considering the entire robot configuration instead of only controlling the position of the end-effector.

### Designed Controller – Different Views

![Designed Controller Views](designed_views.png)

Different views of the robot are included to better understand its movement and position with respect to the obstacle.

These views also help visualize the clearance between the robot links and the obstacle.

## Simulation Videos

### Basic Controller vs. Designed Controller

[Watch or download the comparison video](videos/comparison.mp4)

### Designed Controller – Different Views

[Watch or download the designed controller video](videos/designed_views.mp4)

## Project Homepage

The project homepage includes the project description, images, simulation videos, and access to the source code.

[Open Project Homepage](https://priscilagarnicachavira-art.github.io/UR5-Obstacle-avoidance-/)

## Troubleshooting

### Python is not recognized

Make sure Python is installed and added to the system PATH. Restart the terminal after installation.

### NumPy or Matplotlib is not found

Make sure the required libraries are installed:

```bash
python -m pip install -r requirements.txt
```

If using a virtual environment, make sure it is activated.

On Ubuntu, if the system does not allow libraries to be installed directly, follow Step 4 to create a virtual environment.

### Python cannot find a project file

Make sure the terminal is located inside the extracted project folder.

### The videos cannot be generated

Make sure FFmpeg is installed correctly:

```bash
ffmpeg -version
```

### No graphical display is available

Run the project on a computer with a graphical desktop environment. If using WSL, make sure graphical applications are supported.

## Conclusion

For this project, I developed an obstacle avoidance controller for a UR5 robotic manipulator using linear algebra equations and numerical calculations.

The basic controller was used as a reference to demonstrate the limitations of following a desired trajectory without considering obstacles.

The designed controller uses the redundancy of the robot to introduce a secondary obstacle avoidance task through null-space projection.

This project helped me better understand how forward kinematics, the Jacobian matrix, the pseudoinverse, and null-space projection can be combined to control a robotic manipulator and perform more than one task.

It also allowed me to apply the concepts learned in class to a simulation and evaluate the performance of the controller under different conditions.
