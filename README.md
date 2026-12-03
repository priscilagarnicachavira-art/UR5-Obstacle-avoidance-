
# Trajectory Tracking and Obstacle Avoidance

## 6-DOF UR5 Robotic Manipulator

**Student:** Priscila Garnica Chavira  
**Course:** Modern Robotics  
**University:** University of Texas at El Paso  
**Semester:** Fall 2026

## Project Objective

The main objective of this project is to move the end-effector of a robotic manipulator from point A to point B while avoiding an obstacle.

For this project, I compare two different controllers using the same robot, initial configuration, desired trajectory and obstacle position.

The basic controller only takes into consideration the desired trajectory of the end-effector, while the designed controller also takes into consideration the distance between the links of the robot and the obstacle.

The project is based on linear algebra equations and different concepts that we covered throughout the semester. I use Python and NumPy for the mathematical calculations and Matplotlib for the visualization of the robot.

The simulation runs on Ubuntu using WSL2 without using ROS or specialized robotics libraries.

## Robot Manipulator

For this project, I decided to use the UR5 manipulator as a reference since it has six revolute joints.

Since I am only interested in controlling the position of the end-effector in x, y and z, the robot has three extra degrees of freedom when the position Jacobian has full row rank.

$$
6-3=3
$$

The reason why redundancy is important is because it allows the robot to change its configuration without necessarily changing the position of the end-effector.

This is what makes it possible to avoid the obstacle while continuing to follow the desired trajectory.

For the simulation, I use a simplified geometry based on the dimensions of the UR5 instead of using the actual CAD model.

[UR5 Reference Model](https://github.com/parhamkebria/UR5)

[UR5 Dimensions](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/)

## Forward Kinematics

To calculate the position and orientation of the end-effector, I use the Product of Exponentials equation.

$$
T(q)=e^{[S_1]q_1}e^{[S_2]q_2}\cdots e^{[S_6]q_6}M
$$

Where:

- M represents the home configuration.
- S represents the screw axis of each joint.
- q represents the joint angles.

To obtain the linear part of each screw axis, I use the following equation:

$$
v=-\omega\times r
$$

With this information, I can calculate the configuration of the robot for different joint angles.

## Basic Controller

For the basic controller, I use the Jacobian to relate the velocities of the joints to the velocity of the end-effector.

$$
\dot{p}=J(q)\dot{q}
$$

Since the position Jacobian is a 3 by 6 matrix, I cannot obtain its regular inverse. For that reason, I use the pseudoinverse, assuming that the Jacobian has full row rank.

$$
J^{+}=J^{T}(JJ^{T})^{-1}
$$

I also include a proportional gain to correct the difference between the desired and actual position of the end-effector.

$$
v_c=\dot{p}_d+K_p(p_d-p)
$$

With this information, I can calculate the joint velocities.

$$
\dot{q}=J^{+}v_c
$$

The problem with this controller is that it does not take into consideration the position of the obstacle.

Even if the end-effector is following the desired trajectory correctly, one of the other links of the robot can still collide with the obstacle.

## Designed Controller

For the designed controller, I use the same equation as the basic controller, but I add another term using the null space of the Jacobian.

$$
\dot{q}=J^{+}v_c+(I-J^{+}J)b
$$

The first part of the equation is responsible for following the desired trajectory, while the second part allows the robot to change its configuration to avoid the obstacle.

To understand why this works, we can multiply the null-space projection matrix by the Jacobian.

$$
J(I-J^{+}J)=J-JJ^{+}J=0
$$

This means that the second part of the equation does not directly affect the instantaneous velocity of the end-effector.

Because of this, I can take advantage of the extra degrees of freedom of the robot to perform both tasks.

### Obstacle Avoidance

To determine how close the robot is to the obstacle, I calculate the distance between the closest point of each link and the center of the sphere.

$$
d_i=\|p_i-c\|-r_o-r_l
$$

Where:

- p_i represents the closest point on the link.
- c represents the center of the sphere.
- r_o represents the radius of the obstacle.
- r_l represents the simplified radius of the robot link.

I subtract both radii from the distance to obtain the clearance.

- A positive clearance means there is no collision.
- A negative clearance means there is a collision.
- A clearance equal to zero means there is contact.

When one of the links gets close enough to the obstacle, I calculate a unit vector pointing away from the sphere.

$$
n_i=\frac{p_i-c}{\|p_i-c\|}
$$

The avoidance vector is calculated using:

$$
b=\sum_{d_i \lt d_s} K_a(d_s-d_i)J_i^{T}n_i
$$

The avoidance gain determines the strength of the avoidance term, while the influence distance determines when the robot starts reacting to the obstacle.

The Jacobian of each point is used to relate the avoidance direction to the joint velocities.

I then project this vector into the null space of the position Jacobian.

## Simulation Parameters

To make a fair comparison between both controllers, I use the same initial configuration, desired trajectory and obstacle position.

| Parameter | Value |
|---|---|
| Degrees of freedom | 6 |
| Simulation time | 5 seconds |
| Time step | 0.02 seconds |
| Tracking gain (Kp) | 8 |
| Avoidance gain (Ka) | 75 |
| Influence distance | 0.10 m |
| Obstacle radius | 0.045 m |
| Link radius | 0.025 m |
| Obstacle position | (-0.50, 0.11, 0.28) m |

The initial joint configuration in degrees is:

$$
q_0=[0,-60,90,-60,45,0]^{T}
$$

The starting position of the end-effector is approximately:

$$
A=(-0.649922,-0.167345,0.208223)
$$

The final desired position of the end-effector is approximately:

$$
B=(-0.569922,0.192655,0.228223)
$$

All Cartesian coordinates are in meters.

The desired trajectory is a straight line between points A and B.

At every time step, I update the joint angles using the calculated joint velocities.

$$
q_{k+1}=q_k+\dot{q}_k\Delta t
$$

## Results

The following results correspond to the original simulation parameters.

| Parameter | Basic Controller | Designed Controller |
|---|---:|---:|
| Minimum clearance | -60.105 mm | 10.934 mm |
| Maximum tracking error | 0.014 mm | 0.075 mm |
| Final tracking error | 0.011 mm | 0.015 mm |
| Collision samples | 202 | 0 |

Something interesting about the results is that the basic controller has a smaller tracking error compared to the designed controller.

However, this does not necessarily mean that it is a better controller for this project since it collides with the obstacle.

With the designed controller, there is a small increase in the tracking error, but the robot is able to maintain a positive clearance at all the sampled configurations.

## Simulation Videos

### Comparison Between Both Controllers

![Controller Comparison](./comparison.png)

In this simulation, we can see how both robots start with the same configuration and follow practically the same desired trajectory.

The main difference is that the basic controller collides with the sphere, while the designed controller changes its configuration to move its links away from the obstacle.

The end-effector continues moving from point A to point B without significantly changing its desired trajectory.

[Watch Comparison Video](./videos/comparison.mp4)

### Different Viewing Angles

![Different Viewing Angles](./designed_views.png)

I also include different views of the simulation to make it easier to understand how the robot moves with respect to the obstacle.

These views also help visualize the desired and actual trajectories of the end-effector.

[Watch Different Viewing Angles](./videos/designed_views.mp4)

## Testing Different Conditions

Another way to test the performance of the designed controller is by changing some of the simulation parameters.

### Avoidance Gain

The avoidance gain can be changed directly in main.py.

```python
KA = 75.0
```

When the avoidance gain is equal to zero, the second term of the designed controller becomes zero. Because of this, both controllers should behave the same way.

Increasing the avoidance gain does not necessarily mean that the controller will perform better.

It is important to take into consideration both the tracking error and the minimum clearance when selecting the avoidance gain.

### Obstacle Position

The position of the obstacle can also be changed directly in main.py.

```python
obstacle_center = np.array([-0.50, 0.11, 0.28])
```

By changing the x, y and z coordinates of the sphere, I can test the behavior of both controllers under different conditions.

There is no need to change the controller equations since the distance and avoidance direction are calculated based on the position of the sphere.

However, this does not mean that the controller will be able to avoid the obstacle in every possible position.

## Code Explanation

### robot.py

This is where I define the dimensions of the robot, the home configuration, screw axes, transformation matrices, forward kinematics and Jacobian matrices.

These calculations are based on different linear algebra equations that we covered in class.

[View robot.py](./robot.py)

### controller.py

This file contains the equations for both the basic and designed controllers.

It also contains the calculations needed to determine the distance between the links of the robot and the obstacle, as well as the avoidance direction.

[View controller.py](./controller.py)

### main.py

This is where I define the initial configuration of the robot, points A and B, the position of the obstacle and the simulation parameters.

This file also executes both controllers and compares the results.

The different parameters can be modified to test the behavior of the robot under different conditions.

[View main.py](./main.py)

### visualization.py

This file uses the joint configurations obtained from the simulation to visualize the motion of the robot in three dimensions.

It also generates the videos used to compare both controllers.

Matplotlib is only used for visualization, while the mathematical calculations are done using NumPy.

[View visualization.py](./visualization.py)

## How to Run the Simulation

The project runs on Ubuntu using Python 3, NumPy, Matplotlib and FFmpeg.

From the project folder, execute the following command to obtain the simulation results:

```bash
python3 main.py --no-show
```

To display the graphs:

```bash
python3 main.py
```

To generate the videos:

```bash
python3 visualization.py
```

The videos are saved inside the videos folder.

The simulation parameters can be modified directly in main.py. Running the simulation again may overwrite the previous results.

## Conclusion and Limitations

From this project, we can see why having extra degrees of freedom in a robotic manipulator can be useful.

By using the null space of the Jacobian, the robot is able to perform a secondary task while continuing to perform its main task, which in this case is trajectory tracking.

One thing to take into consideration is that if the obstacle is placed directly on the desired trajectory of the end-effector, the designed controller may not be able to avoid it.

This is because the main task of the controller is still to follow the desired trajectory. In that situation, we would need to change the trajectory instead of only changing the configuration of the robot.

Another limitation is that the simulation uses simplified robot geometry and checks for collisions at discrete time steps.

Because of this, the results do not guarantee obstacle avoidance for every possible environment or a physical UR5.

Overall, this project demonstrates how different linear algebra equations and concepts covered throughout the semester, such as forward kinematics, screw axes, Jacobians, pseudoinverse and null-space control, can be combined to solve a trajectory tracking and obstacle avoidance problem.

## Project Homepage

[View Project Homepage](https://priscilagarnicachavira-art.github.io/UR5-Obstacle-Avoidance/)
