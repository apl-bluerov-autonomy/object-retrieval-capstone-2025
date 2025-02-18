# State Drafting for ROV Controls
In their final form, these states will be traversed by a script based on control signals sent from the computer vision system.

## Traversal: Survey -> LightNav -> AprilNav -> AprilRot -> Ram -> Reverse -> GoHome
During the transition between each state, the ROV will first enter a buffer state, after inquiring a heartbeat from the ROV it will transition to the next state. During buffer, the ROV will enter position_hold.