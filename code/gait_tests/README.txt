BMO Junior: run the working gaits WITHOUT Claude Code (from any Linux/Mac terminal)
=====================================================================================
Nothing gets copied onto the Pi: each script is sent over ssh and runs from memory,
using the code already in ~/Robotics-Studio/code on the Pi.

0. Clone the repo and open a terminal in this folder:   cd Robotics-Studio/code/gait_tests   (kneel_shuffle.py is one folder up, in code/)
   Pi and your computer must be on the same Wi-Fi/hotspot. Find the Pi's address
   (ask Ketki, or try digirunner.local). Below, replace PI with it, e.g. 10.46.59.165.
   Test the login (password = the Pi password):   ssh ketkiketkar@PI hostname

1. STANDING GAIT (test 5, the one that walked forward, drifts a bit left)
   - Hold the robot standing on the floor, then run:
       ssh ketkiketkar@PI 'cd ~/Robotics-Studio/code && ~/robot-venv/bin/python -' < gait_test5.py
   - It moves into the stance (1.5 s), walks 20 s, then HOLDS the stance. Catch it if it tips;
     it stops by itself if it tilts more than 12 deg.
   - Straighter version (trim halved, checks the legs are near the stance first):
       ssh ketkiketkar@PI 'cd ~/Robotics-Studio/code && ~/robot-venv/bin/python -' < gait_test6.py

2. KNEELING SHUFFLE (moved about a laptop width in 45 s, no fall)
   - Run limp.py first, put the robot in the kneeling pose by hand, then:
       ssh ketkiketkar@PI 'cd ~/Robotics-Studio/code && ~/robot-venv/bin/python - 1.2 9 5 45 0.5 0.10 0.1 10 -3 3 0' < ../kneel_shuffle.py
   - Keep it still for the first seconds (IMU calibration). Goes limp at the end.
   - If it drifts left, raise the 7th number (0.1 -> 0.15); drifting right, lower it.

3. STOP / GO LIMP (any time; Ctrl+C stops a script, then run this so the servos let go)
       ssh ketkiketkar@PI 'cd ~/Robotics-Studio/code && ~/robot-venv/bin/python -' < limp.py

Battery: charge to 12.6 V (LiPo, 3S, CHARGE or BALANCE mode, not STORAGE). Below ~11.5 V
the Pi drops off Wi-Fi. Record with a tape measure in frame to get the speed.
