# Building Hands That Help: Webcam-Controlled Robotic Hand

A three-hour, hands-on biomedical engineering activity created by **ANCHOR** (Advancing. Network. Community. Health. Outreach. Representation.), a student-led bioengineering service organization at North Carolina A&T State University, and run with **The Nehemiah Foundation** for high school students.

Students build a 3D-printed robotic hand that copies their own hand movements through a laptop webcam. Along the way, they learn how a stroke affects the body, how robotic exoskeletons help patients recover hand function, and how engineers copy human anatomy to design medical technology.

---

## Why this activity exists

Every 40 seconds, someone in the U.S. has a stroke, and stroke is a leading cause of serious long-term disability. Many survivors are left with a weak or tightly clenched hand, which makes everyday tasks like holding a cup or buttoning a shirt difficult.

Robotic hand exoskeletons help by sensing what the patient is trying to do and moving the fingers with them. This makes the thousands of repetitions that rehabilitation needs possible. This activity gives students a working, hands-on version of that same idea: **sense → decide → move**.

ANCHOR's goal is to bring bioengineering to communities that are often left out of innovation, so students don't just hear about biomedical engineering, they build it.

---

## What students learn

**Biology and medicine**
- What a stroke is: the difference between a blocked (ischemic) and a burst (hemorrhagic) stroke
- How brain damage shows up in the body, including one-sided weakness and a clenched hand
- How to read a basic brain CT scan
- Anatomy of the human hand: bones, joints, flexor and extensor tendons, and forearm muscles

**Engineering**
- What biomedical engineering is and where biomedical engineers work
- How robotic exoskeletons work and how they differ from prosthetics
- Biomimicry: designing machines by copying the body
  - 3D-printed segments = bones
  - Hinge joints = joints
  - Fishing-line strings = tendons
  - Elastic = the tendons that straighten the fingers
  - Servo motors = forearm muscles
  - Arduino = the brain
- Basic electronics: breadboards, power rails, shared ground, and why servos need their own power supply
- Controlling servo motors with an Arduino
- Computer vision: using a webcam and hand tracking to turn a person's hand movement into motor commands
- Calibration, testing, and troubleshooting a real system

**Teamwork**
- Working in a split engineering team where hardware and electronics are built in parallel and integrated at checkpoints, like a real product team

---

## How the robotic hand works

1. **Sense:** A webcam watches your hand. The program `hand_tracker.py` tracks points on your hand to measure how curled your fingers are and where your thumb is.
2. **Decide:** The program converts those measurements into servo angles and sends them over USB to an Arduino Uno running `single_servo_hand.ino`.
3. **Move:** The Arduino drives two servos:
   - An **MG996R servo** in the forearm pulls fishing-line "tendons" to curl all four fingers.
   - A **mini servo** (SG90 or MG90S) in the palm swings the thumb.
   - Elastic cord inside each finger springs it back open.

Built-in safety: the robot pauses if your hand leaves the camera for 2 seconds, and the fingers ease off if a fist is held for more than 8 seconds to protect the servo.

---

## Activity format

- **Length:** 3 hours
- **Audience:** High school students
- **Team size:** Groups of 5, each building one hand
  - **Group A (3 people): Hardware.** Fingers, thumb, palm, tendons, and mounting the servos
  - **Group B (2 people): Electronics.** Arduino code, breadboard wiring, servo testing, and the webcam program

| Time | What happens |
|---|---|
| 0:00 | Both groups start building in parallel |
| ~1:30 | **Checkpoint 1:** Group B hands both servos to Group A, set to their start positions |
| ~2:30 | **Checkpoint 2:** Both groups join up to tie the strings to the servo, set up the robot, calibrate, and run webcam control |
| 3:00 | Every group demos its hand |

---

## Materials (per hand): WARNING: Please ensure the metal piece(the pin) of the Jumper cord does not stick out of the breadboard. This will cause a circuit to short-circuit. If this happens, you can either cut the metal pin with wire cutters. Or buy new Jumper cords with a shorter pin.

**Hand assembly (Group A)**
- 3D-printed pieces: 4 fingers (3 pieces each), thumb (2 pieces + opposable piece), palm, forearm, and servo block
- Elastic paracord, 1–1.5 mm: 4 × 40 cm + 1 × 35 cm
- Braided fishing line, 20–40 lb: 4 × 70 cm
- Superglue, screwdriver, scissors, needle-nose pliers, a pin or small drill bit, and a keyring or large washer

**Electronics (Group B)**
- MG996R servo (**180° version**, not 360°) with metal horn and screws
- Mini servo (SG90 or MG90S) with horn and screw
- Arduino Uno and USB cable
- Servo power: 4×AA battery holder, a 2 A+ power bank with a USB-to-wire adapter, or a 5 V 3 A adapter (**never a 9 V battery**)
- 1000 µF capacitor (10 V or higher)
- Breadboard and jumper wires (including male-to-female)
- Laptop with a webcam, with the Arduino IDE and VS Code installed

---

## Getting started

1. Upload `single_servo_hand.ino` to the Arduino Uno using the Arduino IDE.
2. Wire the servos: MG996R signal to **pin 9**, mini servo signal to **pin 10**, both powered from the external supply, with the Arduino's GND connected to the servo ground rail.
3. Open `hand_tracker.py` in VS Code and press **Run**. The first run installs what it needs and downloads the hand-tracking model.
4. Close the Arduino Serial Monitor before running the program, since it blocks the connection.
5. In the camera window:
   - press `t` to set the robot's open and closed positions
   - press `o` (open hand) and `f` (fist) to calibrate to your hand
   - show an open palm until the screen says **MIRRORING**

### Key cheat sheet

| Key | Does |
|---|---|
| `t` | Enter or exit robot setup |
| `1` / `2` | Pick fingers / thumb (setup) |
| `-` / `+` | Move the picked servo (setup) |
| `s` | Save robot OPEN (setup) |
| `c` | Save robot CLOSED (setup) |
| `o` | Save your open hand |
| `f` | Save your fist |
| `r` | Reset your hand settings |
| `q` | Quit (servos switch off) |

---

## About ANCHOR

ANCHOR is a student-led bioengineering service organization at North Carolina A&T State University. We bring health education and engineering innovation to Greensboro communities that have been overlooked and underserved, through hands-on programs, clear health education, and consistent outreach.

> "We don't wait for people to come to us. We go to them. And we stay."

Follow us on Instagram: [@anchor.gso](https://www.instagram.com/anchor.gso)
