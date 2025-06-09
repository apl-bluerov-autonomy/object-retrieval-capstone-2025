# AUROV
Collaborative repository containing source code for UW APL Autonomous Underwater Object Retrieval project under UW ECE ENGINE Capstone. Implementations using this system must be done on surface computers using either Linux OS or WSL with a working implementation of GStreamer. 

## Operation code in this repository includes:
    vision_full_function_classed.py - Top level code used for gstreamer frame parsing, OpenCV
        AprilTag detection, Frame Output, and Autonomous Controls Scripting
    vehicle.py - MavLink messaging class
    mavactive.py - MavLink heartbeat class for constant connection with ROV
    Brain.py - PID_Controller container and parameter modulator
    PID.py - Error intake and value output class for thruster operations, additionally output csv
        files containing error and output values

## Testing, Calibration, and Data Analysis code in this repository includes:
    vision_full_function.py - Tag detection code sans automated controls
    PID_plotting.py - Plotting function for PID csv files
    combine_plots.py - Function for collating PID plots
    AprilTagInitialTest.py and TestCode - Initial testcodes for basic operations in computer vision
        or MavLink messages
    Test_Script.py - full routine test for the vehicle.py class
    ROVCamTest.py - Camera movement test using vehicle.py
    Possible_PID_testcase.py - Test operations for PID controller operations

## Important Packages include:
    pymavlink
    openCV

## Simulations:
    For Running Simulations, configure the ardupilot SITL according to this guide: https://ardupilot.org/dev/docs/SITL-setup-landingpage.html 
    Interpreted using python 3.13.1
    When running a SITL simulation, the vehicle udp connection address must be set to the localhost followed by the udp port for the vehicle, in our cases we used 14550

## The MIT License (MIT):
    Copyright © 2025 <copyright holders>

    Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the “Software”), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:

    The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

    THE SOFTWARE IS PROVIDED “AS IS”, WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.