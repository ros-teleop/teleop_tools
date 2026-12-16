key_teleop
==========

A text-based interface to send a ROS-powered robot movement commands

![attachment:pal_logo.png](doc/pal_logo.png)

## Overview

This package provides a Python node that implements simple keyboard
controller. When there is no joystick around but you need to test a
mobile base controller or a walking robot, this node will just do fine.
Use the arrow keys to give linear x and angular z commands on the output
topic.

![attachment:key_teleop.png](doc/key_teleop.png)

## ROS API

### key_teleop

Keyboard controller.
