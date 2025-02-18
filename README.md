# AUROV
Soon to be collaborative repository for work related to ENGINE AUROV Object Retrieval Project.
ROV flight controls and computer vision applications will be done in this repository to launch an underwater ROV to retrieve cooperative objects autonomously.

## Important Packages include:
pymavlink
openCV

For Running Simulations, configure the SITL with QGroundControl according to this guide: https://ardupilot.org/dev/docs/SITL-setup-landingpage.html 
Interpreted using python 3.13.1

The data structure used in this implementation will reference the PIDcontroller nad Vehicle classes from @patrickelectric's rov-slam-test on GitHub: https://github.com/patrickelectric/rov-slam-test/blob/master/navigation/vehicle.py 