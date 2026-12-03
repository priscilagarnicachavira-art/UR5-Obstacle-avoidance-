
# UR5 Robot – Obstacle Avoidance Controller

## Project Description

The purpose of this project is to develop an obstacle avoidance controller for a UR5 robotic manipulator with six degrees of freedom (6-DOF).

The main objective is to move the end-effector from an initial position A to a desired position B while avoiding a spherical obstacle.

For this project, I developed two controllers:

- A basic controller that follows the desired trajectory without considering the obstacle.
- A designed controller that follows the desired trajectory while using the redundancy of the robot for obstacle avoidance.

The calculations were developed using the linear algebra and robotics concepts learned in class. Additional geometric and numerical calculations were included to implement these concepts in a computer simulation.

The project was developed in Python without using a specialized robotics toolbox.

## Project Objectives

- Model the kinematics of a 6-DOF robotic manipulator.
- Apply screw theory and the Product of Exponentials.
- Calculate the space Jacobian and position Jacobian.
- Develop a basic trajectory tracking controller.
- Use robot redundancy for obstacle avoidance.
- Compare the performance of both controllers.
- Visualize the movement of the robot and its interaction with the obstacle.

## Mathematical Background

### 1. Screw Axes

To represent the motion of each joint, I used the screw axis representation learned in class.

For a revolute joint, the screw axis is represented as:

$$
S=\begin{bmatrix}\omega\\v\end{bmatrix}
$$

Where:

- $\omega$ represents the direction of the rotation axis.
- $v$ represents the linear component of the screw axis.

The linear component is calculated using:

$$
v=-\omega\times r
$$

Where $r$ is a point located on the rotation axis.

I used this representation to define the six revolute joints of the UR5 robot in its home configuration.

This allows me to describe the motion of each joint.

### 2. Forward Kinematics

Forward kinematics is used to calculate the position and orientation of the end-effector based on the joint angles.

For this project, I used the Product of Exponentials formulation learned in class.

$$
T(q)=e^{[S_1]q_1}e^{[S_2]q_2}\cdots e^{[S_6]q_6}M
$$

Where:

- $S_i$ represents the screw axis of joint i.
- $q_i$ represents the angle of joint i.
- $M$ represents the home configuration of the end-effector.
- $T(q)$ represents the resulting transformation matrix.

Each matrix exponential represents the motion produced by one joint.

By multiplying these transformations and the home configuration matrix, I can determine the position and orientation of the end-effector for a given joint configuration.

### 3. Matrix Exponential

To calculate the rotation associated with each revolute joint, I used Rodrigues' rotation formula.

$$
R=I+\sin(q)[\omega]+(1-\cos(q))[\omega]^2
$$

The translation component of the transformation is calculated using:

$$
G(q)=Iq+(1-\cos(q))[\omega]+(q-\sin(q))[\omega]^2
$$

The homogeneous transformation associated with the screw motion is:

$$
e^{[S]q}=
\begin{bmatrix}
R&G(q)v\\
0&1
\end{bmatrix}
$$

These equations are based on the exponential representation of rigid-body motion learned in class.

I implemented these calculations directly in Python using NumPy to construct the transformation matrices.

### 4. Adjoint Transformation

The adjoint transformation is used to express a twist in a different coordinate frame.

$$
\mathrm{Ad}_T=
\begin{bmatrix}
R & 0 \\
[p]R & R
\end{bmatrix}
$$

Where:

- $R$ represents the rotation matrix.
- $p$ represents the position vector.
- $[p]$ represents the skew-symmetric matrix of the position vector.

I used the adjoint transformation to calculate the screw axes at the current robot configuration when constructing the space Jacobian.

This is based on the transformation of twists between coordinate frames learned in class.

### 5. Space Jacobian

The space Jacobian relates the joint velocities to the spatial twist of the end-effector.

$$
V_s=J_s(q)\dot{q}
$$

The first column of the space Jacobian corresponds to the first screw axis.

The remaining columns are calculated by transforming their screw axes using the preceding joint transformations.

$$
J_{s,i}(q)=
\mathrm{Ad}_{e^{[S_1]q_1}\cdots e^{[S_{i-1}]q_{i-1}}}S_i
$$

I used this formulation to calculate the space Jacobian of the UR5 robot.

The space Jacobian contains information about both angular and linear motion.

### 6. Position Jacobian

For this project, the main objective is to control the Cartesian position of the end-effector rather than its complete position and orientation.

Therefore, I needed a position Jacobian with dimensions of 3 by 6.

The velocity of a point associated with a spatial twist can be calculated using:

$$
\dot{p}=\omega\times p+v
$$

Using this relationship, each column of the position Jacobian is calculated as:

$$
J_{p,i}=\omega_i\times p+v_i
$$

The resulting relationship is:

$$
\dot{p}=J_p(q)\dot{q}
$$

Although the specific construction of a position-only Jacobian for this application may not have been presented in this exact form in class, it comes from the relationship between rigid-body motion, angular velocity, and linear velocity.

I used this relationship because the project only requires three Cartesian coordinates.

Since the UR5 has six joints, a full-row-rank position Jacobian leaves three redundant degrees of freedom that can be used for a secondary task.

### 7. Desired Trajectory

The desired trajectory is defined as a straight line from point A to point B.

$$
p_d(t)=A+\frac{t}{T_f}(B-A)
$$

Where:

- $A$ is the initial end-effector position.
- $B$ is the desired final position.
- $t$ is the current simulation time.
- $T_f$ is the total simulation time.

The desired Cartesian velocity is obtained by differentiating the desired position with respect to time.

$$
\dot{p}_d=\frac{B-A}{T_f}
$$

This equation is based on the trajectory design concepts learned in class.

For this project, I selected a straight-line trajectory because it provides a simple way to compare the performance of both controllers under the same conditions.

The constant-velocity trajectory is a design choice for the simulation. It is not intended to represent a complete industrial motion profile with acceleration and deceleration limits.

### 8. Position Error

The position error is calculated as the difference between the desired and actual position of the end-effector.

$$
e=p_d-p
$$

Where:

- $p_d$ is the desired position.
- $p$ is the actual position.
- $e$ is the position error.

This follows the feedback control concept learned in class, where the error is calculated by comparing the desired output with the actual output.

I use this error to correct the movement of the robot during the simulation.

### 9. Desired Cartesian Velocity

The Cartesian velocity used by the controller is calculated as:

$$
v_c=\dot{p}_d+K_pe
$$

Where:

- $\dot{p}_d$ is the desired Cartesian velocity.
- $K_p$ is the proportional gain.
- $e$ is the position error.

The first term moves the robot along the desired trajectory.

The second term corrects the position error when the actual position does not match the desired position.

Although this specific controller combines the terms in a form that may not have been explicitly presented in class, it is based on the feedback control concepts that we studied.

I included the desired velocity so the robot can follow the trajectory, and I added the proportional correction to reduce the difference between the desired and actual positions.

If the position error increases, the correction also increases.

### 10. Jacobian Pseudoinverse

The position Jacobian has three rows and six columns. Therefore, it is not a square matrix and a regular matrix inverse cannot be used.

For this reason, I used the Jacobian pseudoinverse learned in class.

For a full-row-rank Jacobian:

$$
J_p^+=J_p^T(J_pJ_p^T)^{-1}
$$

The pseudoinverse allows me to calculate joint velocities from a desired Cartesian velocity.

$$
\dot{q}=J_p^+v_c
$$

In the Python implementation, I used NumPy's linear equation solver to evaluate this expression instead of explicitly calculating the matrix inverse.

Both approaches are based on the same equation.

The code also checks that the Jacobian has full row rank before performing this calculation.

### 11. Basic Controller

The basic controller is defined as:

$$
\dot{q}_{basic}=J_p^+v_c
$$

This controller uses the pseudoinverse of the position Jacobian to calculate the joint velocities required to follow the desired Cartesian trajectory.

This is based on the inverse velocity kinematics concepts learned in class.

The basic controller does not consider the location of the obstacle.

Because of this, the robot may collide with the obstacle even when the end-effector is following the desired trajectory.

I used this controller as a reference to compare the performance of the designed obstacle avoidance controller.

### 12. Robot Redundancy

The UR5 has six joints, while the Cartesian position task only requires three coordinates.

For a full-row-rank position Jacobian:

$$
\dim(\ker J_p)=6-3=3
$$

This means that there are joint motions that do not change the instantaneous Cartesian velocity of the end-effector.

These additional degrees of freedom can be used to change the configuration of the robot while maintaining the main position task.

I used this concept to introduce obstacle avoidance as a secondary task.

### 13. Null-Space Projection

The null-space projection matrix is calculated using:

$$
N=I-J_p^+J_p
$$

Where:

- $I$ is the identity matrix.
- $J_p$ is the position Jacobian.
- $J_p^+$ is the pseudoinverse of the position Jacobian.

This equation is an application of the Jacobian pseudoinverse, redundancy, and linear algebra concepts learned in class.

To understand why this equation is useful, I multiply the position Jacobian by the null-space projection matrix.

$$
J_pN=J_p(I-J_p^+J_p)
$$

Expanding the expression gives:

$$
J_pN=J_p-J_pJ_p^+J_p
$$

For the full-row-rank Jacobian used in this project:

$$
J_pJ_p^+=I_3
$$

Therefore:

$$
J_pN=J_p-J_p=0
$$

This demonstrates that a joint velocity projected into the null space does not change the instantaneous Cartesian velocity of the end-effector.

Even if this exact projection equation was not explicitly presented in class, it can be justified using the properties of the pseudoinverse.

I included this calculation because I needed a way to introduce obstacle avoidance without directly interfering with the primary position tracking task.

### 14. Designed Obstacle Avoidance Controller

The designed controller is defined as:


$$
\dot{q}_{\mathrm{designed}}=J_p^+v_c+(I-J_p^+J_p)b
$$


Where:

- $J_p^+v_c$ represents the primary position tracking task.
- $b$ represents the secondary obstacle avoidance task.
- $I-J_p^+J_p$ represents the null-space projection matrix.

The first term is the same as the basic controller.

The second term allows the robot to modify its configuration to improve the distance between its links and the obstacle.

This controller combines the concepts of inverse velocity kinematics, the Jacobian pseudoinverse, and robot redundancy.

The additional obstacle avoidance term was included specifically for this project.

The objective is to improve obstacle clearance while maintaining the instantaneous Cartesian velocity required by the main task.

However, the null-space projection does not guarantee that every possible obstacle can be avoided. The result depends on the robot configuration, obstacle location, and available redundant motion.

### 15. Simplified Collision Model

To determine whether the robot is close to the obstacle, I needed a mathematical representation of its geometry.

For this project, each robot link is represented as a capsule, which consists of a line segment surrounded by a constant radius.

The obstacle is represented as a sphere.

This simplified geometry was added for the implementation of the project rather than as a direct equation from the class material.

I selected this approach because it allows me to calculate the distance between the robot links and the obstacle using vector operations without requiring a complete CAD model or an external collision detection library.

The model is a simplified representation of the UR5 and does not reproduce its exact physical geometry.

### 16. Closest Point on a Robot Link

To determine the distance between a robot link and the spherical obstacle, I first calculate the closest point on the line segment representing the link.

Let:

- $a$ be the starting point of the link.
- $b_l$ be the ending point of the link.
- $c$ be the center of the spherical obstacle.

The direction of the link is calculated as:

$$
u=b_l-a
$$

The projection parameter is calculated using:

$$
s=\frac{(c-a)^Tu}{u^Tu}
$$

This value is restricted to the interval from 0 to 1.

$$
s_c=\max(0,\min(1,s))
$$

The closest point is then calculated as:

$$
p_c=a+s_cu
$$

Although this specific collision detection calculation was not part of the main robot kinematics equations, it comes from the vector projection concepts used in linear algebra.

I used the dot product to project the obstacle center onto the robot link.

Restricting the projection parameter between 0 and 1 ensures that the closest point remains within the actual line segment rather than extending beyond the robot link.

This calculation is necessary because checking only the end-effector position would not detect collisions with the other links of the robot.

### 17. Obstacle Clearance

After finding the closest point on the robot link, I calculate the distance between that point and the center of the spherical obstacle.

$$
d=\|p_c-c\|
$$

To calculate the clearance between the surfaces, I subtract the radius of the obstacle and the radius of the robot link.

$$
C=d-r_o-r_l
$$

Where:

- $C$ is the surface clearance.
- $r_o$ is the obstacle radius.
- $r_l$ is the simplified robot link radius.

The clearance is interpreted as follows:

- Positive clearance: The robot link and obstacle are separated.
- Zero clearance: The two surfaces are touching.
- Negative clearance: The simplified geometries overlap.

This equation was added to the project as a geometric way to evaluate obstacle avoidance.

It is based on the Euclidean distance between two points and the dimensions of the objects.

I used surface clearance instead of only measuring the distance to the obstacle center because both the robot links and the obstacle occupy space.

### 18. Obstacle Avoidance Direction

After calculating the closest point, I determine the direction in which the robot link should move away from the obstacle.

$$
n=\frac{p_c-c}{\|p_c-c\|}
$$

The resulting vector has a magnitude of one and points away from the obstacle center.

This equation comes from vector normalization.

I included this step because knowing the distance to the obstacle is not enough. The controller also needs to know the direction in which the clearance can increase.

The implementation avoids dividing by zero when the distance is extremely small.

### 19. Point Jacobian for Obstacle Avoidance

The position Jacobian used for the primary task describes the motion of the end-effector.

However, the obstacle may be close to any link of the robot.

For this reason, I also calculate a position Jacobian for the closest point on each link.

$$
\dot{p}_c=J_c(q)\dot{q}
$$

This Jacobian uses the same rigid-body velocity relationship as the end-effector position Jacobian.

$$
J_{c,i}=\omega_i\times p_c+v_i
$$

Only the joints that affect the corresponding link are included in this calculation.

This is an application of the Jacobian concepts learned in class to a different point on the robot.

I used this approach because the controller needs to determine how the movement of each joint affects the robot link that is close to the obstacle.

### 20. Clearance Gradient

To determine how the joint angles affect obstacle clearance, I use the direction pointing away from the obstacle together with the point Jacobian.

Starting from the distance equation:

$$
d=\|p_c-c\|
$$

Since the obstacle is stationary, the rate of change of distance can be expressed as:

$$
\dot{d}=n^T\dot{p}_c
$$

Substituting the point Jacobian gives:

$$
\dot{d}=n^TJ_c\dot{q}
$$

Therefore, the joint-space gradient of distance is:

$$
\nabla_q d=J_c^Tn
$$

Although this specific gradient equation was not explicitly identified in the class material, it can be obtained using the derivative of the distance equation and the chain rule.

I used this calculation because the obstacle avoidance direction is originally expressed in Cartesian space, but the controller needs joint velocities.

The transpose of the point Jacobian allows me to determine the joint-space direction associated with increasing the distance from the obstacle.

### 21. Repulsive Obstacle Avoidance Term

The secondary task is calculated using a repulsive term that becomes larger as the robot approaches the obstacle.

For each link inside the influence distance:

$$
b_i=K_a(C_{inf}-C_i)J_{c,i}^Tn_i
$$

Where:

- $K_a$ is the obstacle avoidance gain.
- $C_{inf}$ is the influence distance.
- $C_i$ is the clearance of the corresponding link.
- $J_{c,i}$ is the position Jacobian of the closest point.
- $n_i$ is the direction pointing away from the obstacle.

The contributions of the affected links are added together.

$$
b=\sum_i b_i
$$

The repulsive term is only applied when the clearance is smaller than the influence distance.

If the robot is sufficiently far from the obstacle, the corresponding avoidance term is zero.

This specific repulsive controller was added as a design choice for this project.

I selected a linear relationship between the clearance and the repulsive term because it provides a simple way to increase the avoidance response as the robot approaches the obstacle.

The avoidance gain was selected through numerical testing.

Finally, the secondary task is projected into the null space:

$$
\dot{q}_{secondary}=Nb
$$

This allows the robot to use its redundant degrees of freedom for obstacle avoidance while maintaining the main position task at the velocity level.

### 22. Joint Position Update

The controller calculates joint velocities, but the forward kinematics requires the current joint positions.

For this reason, I needed a numerical method to update the joint configuration during the simulation.

By definition, joint velocity is the derivative of joint position.

$$
\dot{q}=\frac{dq}{dt}
$$

For a small time interval, this derivative can be approximated as:

$$
\dot{q}_k\approx
\frac{q_{k+1}-q_k}{\Delta t}
$$

Rearranging the equation gives:

$$
q_{k+1}=q_k+\dot{q}_k\Delta t
$$

Where:

- $q_k$ is the current joint configuration.
- $\dot{q}_k$ is the calculated joint velocity.
- $\Delta t$ is the simulation time step.
- $q_{k+1}$ is the updated joint configuration.

This method is known as Forward Euler numerical integration.

Although this specific integration equation was not explicitly identified in the class material, it comes directly from the relationship between position and velocity.

In class, we learned how to calculate joint velocities using the Jacobian and its pseudoinverse.

For the simulation, I needed to convert these velocities into changes in joint position.

I used a small time step of 0.02 seconds and repeated this calculation throughout the simulation.

This allows me to calculate the new robot configuration, update the forward kinematics and Jacobian, and calculate the next controller response.

The numerical integration is an implementation step that allows the equations learned in class to be used in a computer simulation.

### 23. Jacobian Verification

To verify that my analytical position Jacobian was implemented correctly, I compared it against a numerical approximation.

The numerical derivative is calculated using:

$$
J_{num,i}\approx
\frac{p(q+he_i)-p(q-he_i)}{2h}
$$

Where:

- $h$ is a small change in the joint angle.
- $e_i$ is a unit vector corresponding to joint i.
- $p(q)$ is the end-effector position obtained from forward kinematics.

This is known as the central finite difference method.

It was included as a verification step rather than as part of the obstacle avoidance controller.

Since the Jacobian represents the derivative of the end-effector position with respect to the joint angles, I can approximate each column by making a small change to one joint angle and measuring the resulting change in position.

I used this calculation to check that the analytical Jacobian agrees with the numerical approximation.

The analytical Jacobian is still the one used by the controllers.

## Simulation Parameters

Both controllers use the same initial configuration, desired trajectory, and obstacle position to provide a fair comparison.

| Parameter | Value |
| --- | --- |
| Number of joints | 6 |
| Simulation time | 5 seconds |
| Time step | 0.02 seconds |
| Position tracking gain | 8 |
| Obstacle avoidance gain | 75 |
| Obstacle influence distance | 0.10 m |
| Obstacle radius | 0.045 m |
| Simplified robot link radius | 0.025 m |

These values can be modified inside the main.py file to evaluate the performance of the controllers under different conditions.

The avoidance gain and influence distance are simulation design parameters rather than fixed properties of the UR5 robot.

## Performance Evaluation

To compare both controllers, I evaluate the position tracking error and the minimum clearance between the robot and the obstacle.

### Position Tracking Error

$$
E(t)=\|p_d(t)-p(t)\|
$$

This equation gives the magnitude of the difference between the desired and actual end-effector positions.

I used the Euclidean norm to express the error as a single value instead of three separate Cartesian components.

### Minimum Clearance

$$
C_{min}(t)=\min_i C_i(t)
$$

This calculation determines the smallest clearance among the robot links at each simulation time step.

I used the minimum clearance because a collision involving any link represents a collision for the simplified robot model.

The program also reports:

- Minimum obstacle clearance during the simulation.
- Maximum position tracking error.
- Final position tracking error.
- Number of simulation samples with a collision.

These measurements provide a numerical comparison between the basic and designed controllers.

## Development Environment

This project was developed and tested using Ubuntu through Windows Subsystem for Linux (WSL2).

The main tools used were:

- Windows Subsystem for Linux (WSL2).
- Ubuntu.
- Python 3.
- NumPy.
- Matplotlib.
- FFmpeg.
- Visual Studio Code.

NumPy was used for linear algebra, matrix operations, and numerical calculations.

Matplotlib was used for plotting, visualization, and animation.

FFmpeg was used to generate the simulation videos.

No specialized robotics toolbox, ROS, ROS2, or MATLAB is required.

## Project Files

| File | Description |
| --- | --- |
| `robot.py` | Contains screw axes, forward kinematics, adjoint transformations, and Jacobian calculations. |
| `controller.py` | Contains the pseudoinverse, collision calculations, and both controllers. |
| `main.py` | Defines the simulation parameters, trajectory, obstacle, numerical integration, and performance comparison. |
| `visualization.py` | Generates the robot visualization and simulation videos. |
| `requirements.txt` | Contains the required external Python libraries. |
| `comparison.png` | Comparison between both controllers. |
| `designed_views.png` | Different views of the designed controller. |
| `videos/` | Contains the simulation videos. |
| `index.html` | Project homepage. |
| `README.md` | Project documentation and installation instructions. |

The Python files include detailed comments explaining the calculations, equations, and purpose of the different sections of the code.

## Installation and How to Run the Project

The following instructions assume that the user is starting with a new Windows computer that does not have Ubuntu, Python, or the required libraries installed.

Since the project was developed using Ubuntu through WSL2, the following steps are recommended to reproduce the same development environment.

The project may also run directly on other operating systems because it uses Python and numerical libraries. However, those environments have not been tested.

### Step 1: Install Windows Subsystem for Linux (WSL2)

Open Windows PowerShell as an administrator.

Run:

```powershell
wsl --install -d Ubuntu
```

Restart the computer if requested.

Open Ubuntu from the Windows Start menu.

Ubuntu may ask the user to create a username and password during the first installation.

To verify the WSL version, open PowerShell and run:

```powershell
wsl -l -v
```

Ubuntu should appear in the list with version 2.

If the user already has Ubuntu installed directly on the computer, this step can be skipped.

For additional WSL installation information:

https://learn.microsoft.com/en-us/windows/wsl/install

### Step 2: Update Ubuntu

Open the Ubuntu terminal and run:

```bash
sudo apt update
```

This updates the package information used by Ubuntu.

### Step 3: Install Python and the Required Tools

Inside the Ubuntu terminal, run:

```bash
sudo apt install python3 python3-pip python3-venv git python3-tk
```

These packages install Python, the Python package installer, virtual environment support, Git, and graphical interface support.

Verify that Python was installed correctly:

```bash
python3 --version
```

Verify that Git was installed correctly:

```bash
git --version
```

### Step 4: Download the Project

Inside the Ubuntu terminal, run:

```bash
cd ~
git clone https://github.com/priscilagarnicachavira-art/UR5-Obstacle-avoidance-.git
```

Enter the project folder:

```bash
cd UR5-Obstacle-avoidance-
```

To display the project files, run:

```bash
ls
```

The folder should contain the Python files, README.md, requirements.txt, and the other project files.

### Step 5: Create a Virtual Environment

A virtual environment was not used during the development of this project.

However, creating one is recommended for new users because it keeps the required libraries separate from the system Python installation and helps avoid dependency conflicts.

Create the virtual environment:

```bash
python3 -m venv venv
```

Activate the virtual environment:

```bash
source venv/bin/activate
```

Once activated, `(venv)` should appear at the beginning of the terminal.

The remaining installation commands assume that the virtual environment is active.

### Step 6: Install the Required Python Libraries

Run:

```bash
python -m pip install -r requirements.txt
```

This installs the external libraries required for the project.

The main libraries are:

- NumPy.
- Matplotlib.

To verify the installation, run:

```bash
python -c "import numpy; import matplotlib; print('Libraries installed correctly')"
```

### Step 7: Install FFmpeg

FFmpeg is used to generate the simulation videos in MP4 format.

Inside Ubuntu, run:

```bash
sudo apt install ffmpeg
```

Verify the installation:

```bash
ffmpeg -version
```

This step is required when generating new simulation videos.

It can be skipped if the user only wants to run the numerical simulation or watch the videos already included in the repository.

### Step 8: Configure Graphical Display Support

Matplotlib uses a graphical interface to display the simulation figures.

On supported Windows installations, WSLg provides graphical application support for Ubuntu.

If the figures are not displaying, open Windows PowerShell and run:

```powershell
wsl --update
```

Restart WSL if necessary:

```powershell
wsl --shutdown
```

Open Ubuntu again.

Return to the project folder:

```bash
cd ~/UR5-Obstacle-avoidance-
```

Reactivate the virtual environment:

```bash
source venv/bin/activate
```

### Step 9: Verify the Robot Model

Before running the complete simulation, the robot model can be tested independently.

Run:

```bash
python robot.py
```

This displays the home transformation matrix, screw axes, end-effector position, position Jacobian, Jacobian rank, and null-space dimension.

It also compares the analytical Jacobian against the numerical approximation.

If the verification checks pass, continue to the main simulation.

### Step 10: Run the Main Simulation

Run:

```bash
python main.py
```

The program executes the basic controller and the designed obstacle avoidance controller.

Both controllers use the same desired trajectory, initial configuration, and obstacle position.

The program displays the performance measurements and generates the simulation figures.

To run the simulation without displaying the figures, use:

```bash
python main.py --no-show
```

The numerical simulation generates the following output files:

- controller_comparison.png
- controller_metrics.png
- simulation_data.npz

These files contain the controller comparison, performance plots, and numerical simulation data.

### Step 11: Generate the Robot Visualization

To generate the simulation videos, run:

```bash
python visualization.py
```

The program creates animations of both controllers and saves them inside the videos folder.

The generated files include:

- videos/comparison.mp4
- videos/designed_views.mp4
- videos/comparison.png
- videos/designed_views.png

To generate only the controller comparison:

```bash
python visualization.py --view comparison
```

To generate only the designed controller visualization:

```bash
python visualization.py --view designed
```

To change the video frame rate:

```bash
python visualization.py --fps 20
```

The frame rate can be selected between 5 and 25 frames per second.

Changing the video frame rate does not change the actual numerical simulation time step.

To display the visualization after generating the video:

```bash
python visualization.py --show
```

### Step 12: Modify the Obstacle Position

The obstacle position and other simulation parameters can be modified inside the main.py file.

The user can open this file using a text editor or Visual Studio Code.

The obstacle center is defined by its Cartesian coordinates.

Changing these coordinates allows the user to evaluate the performance of the designed controller under different obstacle positions.

After modifying the parameters, save the file and run:

```bash
python main.py
```

To generate the updated visualization:

```bash
python visualization.py
```

Different obstacle positions may produce different results.

The controller does not guarantee collision avoidance for every possible obstacle location.

### Step 13: Run the Project Again in the Future

If Ubuntu has been closed, there is no need to repeat the installation process.

Open Ubuntu and navigate to the project folder:

```bash
cd ~/UR5-Obstacle-avoidance-
```

Activate the virtual environment:

```bash
source venv/bin/activate
```

Run the main simulation:

```bash
python main.py
```

Generate the visualization:

```bash
python visualization.py
```

If the libraries were installed without a virtual environment, use the corresponding Python 3 command instead.

## Simulation Results

### Basic Controller vs. Designed Controller

![Controller Comparison](comparison.png)

The basic controller follows the desired trajectory without considering the obstacle.

The designed controller introduces a secondary task that allows the robot to modify its configuration to improve obstacle clearance.

The comparison demonstrates why obstacle avoidance should consider the entire configuration of the robot instead of only the position of the end-effector.

### Designed Controller – Different Views

![Designed Controller Views](designed_views.png)

Different views of the robot are included to better understand its movement and position with respect to the spherical obstacle.

These perspectives help visualize the clearance between the robot links and the obstacle.

## Simulation Videos

### Basic Controller vs. Designed Controller

[Watch or download the comparison video](videos/comparison.mp4)

This video compares the movement of the basic controller and the designed obstacle avoidance controller.

### Designed Controller – Different Views

[Watch or download the designed controller video](videos/designed_views.mp4)

This video shows the designed controller from different perspectives to provide a better understanding of its obstacle avoidance behavior.

## Project Homepage

The project homepage includes the project description, mathematical background, images, simulation videos, and access to the source code.

[Open Project Homepage](https://priscilagarnicachavira-art.github.io/UR5-Obstacle-avoidance-/)

## Troubleshooting

### Ubuntu is not opening

Open Windows PowerShell and verify that WSL is installed:

```powershell
wsl -l -v
```

If necessary, update WSL:

```powershell
wsl --update
```

### Python is not installed

Inside Ubuntu, run:

```bash
sudo apt install python3 python3-pip python3-venv
```

### NumPy or Matplotlib is not found

Make sure the virtual environment is active:

```bash
source venv/bin/activate
```

Install the required libraries again:

```bash
python -m pip install -r requirements.txt
```

### Python cannot find a project file

Make sure the terminal is located inside the project folder.

Check the current location:

```bash
pwd
```

Display the available files:

```bash
ls
```

### FFmpeg is not found

Install FFmpeg:

```bash
sudo apt install ffmpeg
```

Verify the installation:

```bash
ffmpeg -version
```

### Simulation figures are not displaying

Make sure graphical applications are supported by the WSL installation.

Install Tkinter support if necessary:

```bash
sudo apt install python3-tk
```

The simulation can also be executed without displaying the figures:

```bash
python main.py --no-show
```

### The position Jacobian loses rank

The pseudoinverse formulation used in this project assumes that the position Jacobian has full row rank.

If a modified robot configuration causes the Jacobian to lose rank, the program reports an error.

This is a limitation of the current implementation near singular configurations.

## Limitations

The robot links are represented using simplified capsule geometry rather than the exact UR5 CAD geometry.

The controller focuses on the Cartesian position of the end-effector and does not require a specific end-effector orientation.

The simulation is based on kinematic equations and does not include a complete dynamic model of the robot.

The simulation also does not include physical actuator limits, joint limits, or self-collision detection.

Obstacle avoidance performance depends on the available redundant motion, obstacle location, and selected controller parameters.

Collision clearance is evaluated at discrete simulation time steps. The simulation does not guarantee continuous collision-free motion between every sample.

The project is intended to demonstrate the application of robotics and linear algebra concepts in a numerical simulation.

## Connection to Course Material

The main concepts used in this project come from the material learned in class:

- Screw theory.
- Homogeneous transformation matrices.
- Matrix exponentials.
- Product of Exponentials.
- Adjoint transformations.
- Space Jacobian.
- Inverse velocity kinematics.
- Jacobian pseudoinverse.
- Robot redundancy.
- Feedback control.
- Trajectory design.

Additional calculations were necessary to implement the complete simulation:

- Construction of the position-only Jacobian.
- Null-space projection for the secondary task.
- Vector projection for collision detection.
- Simplified capsule collision geometry.
- Surface clearance calculations.
- Joint-space clearance gradients.
- Repulsive obstacle avoidance controller.
- Forward Euler numerical integration.
- Central finite difference verification.

These additional calculations are based on linear algebra, geometry, calculus, and numerical methods.

They were included to apply the robotics concepts learned in class to the specific requirements of the obstacle avoidance project.

## References

- Kim, J. (2026). MECH 5390/6390: Special Topics – Modern Robotics. Course lecture presentations. The University of Texas at El Paso.

- Lynch, K. M., & Park, F. C. (2017). Modern Robotics: Mechanics, Planning, and Control. Cambridge University Press.

  https://modernrobotics.org/

- NumPy Documentation.

  https://numpy.org/doc/

- Matplotlib Documentation.

  https://matplotlib.org/stable/

## Conclusion

For this project, I developed an obstacle avoidance controller for a UR5 robotic manipulator using the robotics and linear algebra concepts learned in class.

The basic controller was used as a reference to demonstrate the limitations of following a desired trajectory without considering obstacles.

The designed controller uses the redundancy of the robot to introduce an additional obstacle avoidance task through null-space projection.

To implement the complete simulation, I also needed to include geometric calculations for collision detection and numerical integration to update the robot configuration.

This project helped me understand how screw theory, forward kinematics, the Jacobian matrix, the pseudoinverse, and robot redundancy can be combined to control a robotic manipulator.

It also helped me understand how mathematical equations can be implemented in Python and evaluated through numerical simulations and visualization.
