# Winter 2024/25 - Milestone 1: Vehicle Control

In this exercise, we will use two simple controllers for setting the throttle and steering angle of our car.
In particular, the throttle is calculated by a PID controller taking a constant reference speed as input.
The steering angle aims to follow a given path and is calculated by a Pure Pursuit Controller.

## Preparation:
Make sure that you have successfully build all code using `catkin build` from within `freicar_ws`.

## How to run the code:
1. Start the simulator:
    - Map 1: `roslaunch freicar_launch start_carla.launch map_name:=freicar_1.aismap`
    - Map 2: `roslaunch freicar_launch start_carla.launch map_name:=freicar_2.aismap`
2. Spawn a car: `roslaunch freicar_launch spawn_sim_car.launch agent_name:=freicar_1`
3. The car should automatically spawn on the road. If not, you can manually reset the car to the initial position:
    - Map 1: `rosservice call /freicar_1/set_position "{x: 0.8, y: 0.8, z: 0.0, heading: 30.0}"`
    - Map 2: `rosservice call /freicar_1/set_position "{x: 2.82, y: 2.92, z: 0.0, heading: -165.0}"`
4. Start the controller: `roslaunch freicar_control start_controller.launch`
5. Send the path:
    - Map 1: `rosrun freicar_control pub_path.py --rel_path data/path_aismap1.json --agent_name freicar_1`
    - Map 2: `rosrun freicar_control pub_path.py --rel_path data/path_aismap2.json --agent_name freicar_1`
6. NOT REQUIRED FOR EXERCISE 1: Record driven path: `rosrun freicar_control record_path.py --dest_path data/recorded_path_XYZ.json --agent_name freicar_1` (CTRL+C to stop recording, stores path until there)

## What you need to implement:
First, you will have to implement the update and reset steps of the PID controller.
Please find the functions `PID::step()` and `PID::resetIntegral()` in `src/pid.cpp`.

Second, you will fill out some gaps in the Pure Pursuit Controller.
You can find the function `PurePursuit::makeStep()` in `src/pure_pursuit.cpp`.
It is called everytime there is a new odometry incoming.
The path to be followed is automatically received and is accessible by reading the `path_` member variable, defined in `controller.h`.
In order to complete the task, you might have to introduce some helper functions in the `PurePursuit` class.

To play around with your code, you might find the following parameters, set in `launch/start_controller.launch`, interesting:
- `desired_velocity`
- `pid_p`, `pid_i`, `pid_d`
- `lookahead_dist`

## Other
Version 2
<br>
June 28, 2024
