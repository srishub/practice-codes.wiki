# Overview

In road-transport terminology, lane centering also known as auto-steer, is a mechanism designed to keep a car centered in the lane, relieving the driver from the task of steering. Lane centering is similar to lane departure warning, but rather than warn you, or ping-pong your car away from the lane edge, it keeps the car centered in the lane. Together with adaptive cruise control, these vehicles allow unassisted driving for some seconds. That is the meaning of Level 2 driverless, where two or more features work together to take over part of the driving. [1]

[1][Lane Centering](https://en.wikipedia.org/wiki/Lane_centering)

In this project, we used classical image processing methods to detect lane lines in images using Python (initial prototype version) and C++ (final version). In order to achieve the real-time performance of the system and to communicate with the micro-auto box in the vehicle, stand-alone PC version of the algorithm is ported to NVIDIA's TX2 leveraging GPU.  

This document walks through the entire process of development and explains the final version of source codes at an abstract level for understanding. 

# Requirements

* GoPro Camera
* NVIDIA TX2
* Linux / Windows PC for development / debugging
* OpenCV (image processing library)
* Ethernet / CAN communication 

# Camera Calibration

![](C:\Users\nz4449\Downloads\05_14_2018_11_47_output-0.00.03.40.jpg)

