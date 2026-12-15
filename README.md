# Pico4RAK

## Introduction

The purpose of this project is to provide a solution to use the [[https://store.freenove.com/products/fnk0036|Freenove Robotik Arm Kit]] (RAK) with a PiPico board instead of the Raspberry Pi that the kit is supposed to be used with.

There are several advantages in using a PiPico:
 - less complexity: a PiPico is a much simpler system with no OS and no complex software stack to deal with. It receives power and instantly starts controlling the arm
 - lower cost: a PiPico is cheaper than a Pi, especially if we include the cost of a microSD card that is required for the Pi. For the PiPico there is still the adapter board cost to consider, but that would get very cheap if manufactured in a reasonable quantity
 - battery life: the power consumption of the PiPico is much lower than a Pi, and that translates to longer battery life
 - real time: a micro-controller is a better match for a stepper motor controller than something running on a standard Linux OS in terms of handling the real time constraints

## Hardware

To be able to connect a PiPico to the robotic arm board, an adapter board is required to connect the pins of the PiPico as if they are header pins on a Pi.

The folder "gerber" contains the gerber files needed to manufacture the board. The board includes a few SMD components but they shouldn't be problematic for someone with a reasonable experience with a soldering iron.

The folder also contains the schematic in PDF format.

The board is designed to be mounted where the Raspberry Pi would be. It connects all the control pins of the robotic arm board to Pico pins and provides the remaining pins in a header.

## Software

The software is still under development. The current version can home the arm (with some limitations), provides control code to move the arm in "axis space" and some functions to handle inverse kinematics.

TODO:
 - move the homing code to the interrupt and handle it with a state machine. This should also change the homing sequence to move both L and R axis simultaneously (moving one at a time may fail depending on the initial position of the arm)
 - improve commands to move in cartesian space
 - implement a protocol to be used over USB or WiFi (on PicoW boards) to send control commands from an external software running on a PC (for instance). This should also include control for the servos and other ancillary hardware (buzzer, leds, header GPIOs, ...)

