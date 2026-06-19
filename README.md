# Wheeebo

## Overview

This project includes the use of an ESP32 board in the drone as well as in the remote controller acting as the main processing machine in each device. The ESP32 of the drone communicates with the motor drivers as well as the various sensors on the drone, whereas the ESP32 of the remote mainly connects to the joystick, LED indicators, and the BLE chip.

The drone operates with a differential motor drive, meaning that there are two motors in parallel facing the forward direction of the drone. These operate similar to a tank, where both motors are rotated when the drone moves forward, and only one motor is operated when the drone is turning. 

## Development Environment

We chose to migrate this project from Arduino to PlatformIO for scalability issues: We needed a solution that provided highly modular programming environments and the possibility for future automated testing and releasing. We are still in the process of 100% migrating the codebase over, and it is an ongoing task with lowered priority.

We use VSCode as our IDE for its simplicity, however CLion or any other IDE that supports C++ and PlatformIO may be used. Note that I have setup auto-saving and auto-formatting for C++ in VSCode, so the line breaks could feel a little bit weird.

We choose C++ instead of Python, C, or any other low-level programming language because the inital MVP made by the previous engineer was in C++/Arduino, and we decided to keep it that way.

The environment is OS-agnostic, so it does not matter what your local machine is. The only caveat is that each OS will detect serial ports in a different way, and there may be some setup required.

We chose to operate the software for the drone and the remote together under one repository as there are many shared libraries and functions that can be reused.
Also, both programs are small enough that combining them does not create any time lag issues as in other large-scale monorepos.

## Program Architecture

Both the Drone and the Remote programs contain a main state machine that defines overall state management for the system. These are well documented in the docs folder and are written in PlantUML, a programmable UML diagram language. Note that the main states documented here are based on the BLE communications between the drone and the remote. There are no state machines documented for the actual motor driver control as that is out of the scope for this project.

[Remote State Machine](https://github.com/Wheeebo/wheeebo/tree/main/docs/StateMachines/remote_state_machine)
[Drone State Machine](https://github.com/Wheeebo/wheeebo/tree/main/docs/StateMachines/drone_state_machine)

Apart from the operation of these state machines, there are several callback functions that are from the NimBLE package that we use. Functions like onDisconnect, onConnect, etc. are callbacks that are called when the BLE connection is connected, disconnected, etc.
You can find more information and all of the function definitions here
[NimBLE](https://h2zero.github.io/esp-nimble-cpp/index.html)

The folder structure is in such a way that it mimics the C++ best practices of separating header files, external lib files, and source code files with include/ lib/ src/ respectively. In each child structure, the directory is split on abstraction levels, with hardware/ middleware/ application/ being the main folders where the code is held. Note that there are remaining folders such as ble/ or logic/ that were created and managed in the process of migrating from Arduino to PlatformIO, and although they are not used they are still in the repo. Removing these unused folders and files is an ongoing task.

In general, both remote and drone codebases can be viewed at a high level in the main/src/application/mainStateMachine.cpp and remote/src/application/remoteStateMachine.cpp files. This would be the optimal location to learn the codebase.

## Program Details

The current program runs in a series of parallel cycles that are timed from simple if-statements and do not use any real-time OS (RTOS) or threading. Depending on the function, the program would actually pause the entire program for some time using delay() instead of parallel cycles. For example, LEDs and Vibrations need to use delay() or they are stopped instantaneously due to the parallel nature of tasks. This is a known issue in the efficiency of the program.

## Joystick Input

Joystick inputs currently are converted into an x-y coordinate system in the remote codebase. The range of values is -127 to 128 for both x and y, with 0, 0 being the bottom right corner. The reasoning for this is that the previous engineer wanted to encapsulate the joystick values in small byte-sizes while maintaining enough granularity of values. 
These inputs are sent to the drone, where they are converted into a polar coordinate system (radius, theta). This was done so that motor control can be more intuitive. Note that it is entirely possible to just convert the joystick values to polar coordinates in the remote codebase. This is a known issue that exists due to the migration from legacy Arduino to the updated architecture.

## Motor Control

The algorithm for converting joystick values in polar coordinates to motor values for a differential motor setup is as follows:

$$ mRight = {moment * joystickRadius * \sin{joystickAngle}^n} $$


$$ mLeft = {moment * joystickRadius} $$

For angles in the first quadrant,

$$ mRight = {moment * joystickRadius} $$


$$ mLeft = {moment * joystickRadius * \sin{joystickAngle}^n} $$

For angles in the second quadrant, and the reverse when the joystick is in the backwards position.

Here joystickRadius is how far the joystick is pushed out of the center, joystickAngle is how far away from theta = 0 the joystick currently is, moment is the absolute largest motor output value, and n is how steep the sin curve is.

Note that theta = 0 occurs when the joystick is all the way to the right.
Also note that when n is 1, this maps the motor to a sine curve. when n is larger than 1, the sine curve will get steeper, meaning that the joystick does not have to be moved as much to the side for the drone to turn very sharply.

The above algorithm calculates the current expected motor value for both motors, however this is not the only algorithm we put in place. The motor values also depend on a time factor, where they are smoothed depending on the value of the previous motors. This is more of an experimental algorithm that is based very much on testing. 

Here we check how much the joystick is moved compared to the previous time cycle. If the movement is large, we allocate more weight to the previous motor value, meaning that the current motor values will be more similar to the previous values than to the calculated values. If the movement is small compared to the previous time cycle, we allocate more weight to the calculated values and not the previous motor values. This means that there will be no sudden change in motor value, which can lead to a voltage spike in the motor and cause damage.

We also put into place various braking conditions to ensure that the motor drivers are protected. 

1. When the joystick is suddenly moved over ${ \pi \over 4 }$ radians
2. When the joystick moves from forward movement to backwards movement

Sudden shifts in motor value carry some risk in sync errors and motor driver failures, so we took the liberty and implemented a very strict and conservative braking schema. There are a lot of improvements that can be done here, but they must be done with the electronics in mind.

## プログラムの実行方法

このプログラムを実行するには：

1. ボードをコンピュータに接続します。
2. ターミナルまたはコマンドプロンプトを開きます。
3. `platformio.ini` ファイルが含まれているディレクトリに移動します。
4. 次のコマンドを実行します：

   ```bash
   pio run -e drone -t upload
   ```
   
   ```bash
   pio run -e remote -t upload
   ```
5. 次のコマンドを実行してSerialモニターを開きます（runしてる間はモニターできません）：

   ```bash
   pio device monitor --baud 115200

## リポジトリの開き方

このリポジトリはVSCodeやCLionなどのエディタで開くことができます。ただし、PlatformIOの拡張機能をダウンロードする必要があります。

1. VSCodeまたはCLionを開きます。
2. リポジトリをエディタで開きます。
3. PlatformIOの拡張機能をインストールします。
