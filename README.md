# 🤖 Distributed Mobile Robot Project - ROS 2

A practical robotics project developed early in the semester in partnership with Samuel and Paulo for the Systèmes embarqués numériques course. 

The system consists of an autonomous and teleoperated mobile robot utilizing a distributed architecture across three hardware levels, fully integrated via **ROS 2**.

---

## 📸 Hardware & Architecture

![Robot Prototype Physical Setup](robot.jpeg)

![System Hardware Architecture Diagram](architecture.png)

The robot's intelligence and control logic are strictly divided across the following three platforms:

### 1. STM32 (Low-Level Control & Evasion Logic)
The embedded board on the robot's chassis that deals directly with actuators and physical sensors.
* **Speed Control (Asservissement):** Receives the target speed and performs closed-loop control on the motors, ensuring they maintain the exact requested RPM.
* **Wander Mode Logic:** Processes the random free-roam navigation. It reads the distance sensors and autonomously decides when to brake, reverse, and turn to avoid obstacles.

### 2. Raspberry Pi (Computer Vision & Multiplexer)
Acts as the high-level bridge between the user interface and the hardware.
* **Video Acquisition & Processing:** Captures the webcam feed and applies computer vision filters (OpenCV) to isolate the selected color and calculate the target's centroid during Tracking mode.
* **ROS 2 Multiplexer:** The central decision router. It receives multiple speed commands (from the keyboard or the vision algorithm) and forwards only the valid command to the STM32, depending on which operation mode is currently active.

### 3. IHM / PC Host (Supervision & Command)
The graphical interface running on the main computer.
* **Mode & Target Management:** Allows dynamically switching between operation modes (Manual, Wander, Tracking) and choosing the exact color the robot should follow.
* **Teleoperation:** Sends movement commands via the keyboard when the robot is in manual mode.
* **Telemetry:** Displays real-time video, current motor speeds, and visual obstacle alerts (indicating if something is blocking the front or the rear of the robot).

---

## 📊 ROS 2 Graph (RQT)

Node and topic structure generated via `rqt_graph`:

![ROS 2 Computation Graph](ros2.png)

## 🛠️ Technology Stack

**Embedded (Hardware/Firmware):**
  - STM32 Nucleo Board (ARM Cortex-M)
  - C / C++ (STM32CubeIDE / HAL Libraries)
  - FreeRTOS (Real-Time Task Scheduling)
  - Micro-ROS (Serial/UART Communication over USB)
  - Hardware Timers (Quadrature Encoders & PWM)

**High-Level Processing (Raspberry Pi):**
  - Linux Ubuntu (ARM Architecture)
  - ROS 2 Humble Hawksbill (Middleware)
  - C++14
  - OpenCV (Computer Vision & Image Processing Pipeline)

**Desktop / Supervision (PC Host):**
  - Linux Ubuntu (x86 Architecture)
  - ROS 2 Humble Hawksbill
  - Python 3
  - PyQt5 (Graphical User Interface)
  - Bash/Shell (SSH & Rsync Automation)
  
## 👥 Authors

<table>
  <tr>
    <td align="center">
      <a href="https://github.com/Lucas-P-Souza" title="Lucas de Paula Souza">
        <img src="https://github.com/Lucas-P-Souza.png" width="100px;" alt="Lucas's GitHub Profile"/><br>
        <sub>
          <b>Lucas de Paula Souza</b>
        </sub>
      </a>
    </td>
    <td align="center">
      <a href="https://github.com/SamuelLoureiro" title="Samuel Loureiro">
        <img src="https://github.com/SamuelLoureiro.png" width="100px;" alt="Samuel's GitHub Profile"/><br>
        <sub>
          <b>Samuel Loureiro</b>
        </sub>
      </a>
    </td>
    <td align="center">
      <a href="https://github.com/pemcauwilla" title="Pemcauwilla">
        <img src="https://github.com/pemcauwilla.png" width="100px;" alt="Pemcauwilla's GitHub Profile"/><br>
        <sub>
          <b>Pemcauwilla</b>
        </sub>