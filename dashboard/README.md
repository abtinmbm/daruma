# Dashboard

A single static web page that connects to the robot over Bluetooth Low Energy (Web Bluetooth) to:

- plot tilt, wheel speed, motor voltage and control-loop timing live
- change controller gains without reflashing
- drive the robot with an on-screen joystick

Web Bluetooth needs Chrome or Edge (desktop or Android) and a secure origin, so the page is served from GitHub Pages. A stretch goal after the first version, which tunes and logs over USB serial.
