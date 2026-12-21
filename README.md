# Ultrasonic-RADAR-With-Smart-Auto-Lock
A smart RADAR with with real-time speed, trajectory, and auto-lock object tracking system

## 🎯 Objectives

### 01. Auto-Locking on Moving Objects
The radar autonomously scans its 180° field of view, detects approaching objects, and dynamically engages a target lock onto them.

### 02. Speed Determination
The system calculates and displays the real-time speed of the locked object (measured in **cm/s**) based on positional changes across consecutive tracking packets.

### 03. Trajectory Tracking
The radar maps and evaluates the movement path (radial and sideways displacement vectors) of the locked object to predict and follow its directional trajectory.

advanceradar folder is the Arduino UNO code for the Ultrasonic RADAR With Smart Auto-Lock

targetlockgui folder is the Processing code for the Ultrasonic RADAR With Smart Auto-Lock
