# True Goal

Goal-line assistance for soccer (SFU ENSC 351). IR break-beams on the goal line
detect a possible goal and a YOLO camera checks for a soccer ball at that moment.
When both agree confidently the goal is awarded automatically; otherwise the
referee decides from a web dashboard with a replay and a rotary encoder.
This is sensor fusion, not proof that the whole ball crossed the line, and the
referee can overturn an automatic goal.

## How it works

```
 IR beams ─┐                                    ┌─ Windows laptop ─────────────────┐
 Encoder ──┤   BeagleY-AI                       │ laptop/server.js (Node.js)       │
 LEDs ─────┤   build/board/true_goal (C++)  ◄──►│  TCP 4000: board link            │
 Buzzer ───┘     │ starts and supervises        │  HTTP 3000: dashboard + camera   │
                 ▼                              │  relay at /camera/stream         │
 USB webcam ► /root/ball/goal_cam.py (YOLO)     └──────────────▲───────────────────┘
               MJPEG :8080, UDP trigger :5005,                 │ browser
               replays/*.avi                          http://localhost:3000
```

1. A broken IR beam that comes back on within 1 s opens an event (**Evaluating Evidence**),
   even if the ball then bounces back onto the beam. "Back on" means for at least 30 ms
   (`kClearMs` in `src/sensors.cpp`), so sensor flicker does not count. Each beam is watched
   on its own, so a keeper's leg on one beam cannot hide the ball crossing another; breaks
   within 1 s of each other on different beams are one ball.
   - A beam that stays broken for over 3 s (a ball stopped on the line, a player) is not a goal.
   - A beam broken for 1 to 3 s before clearing (a slow ball, or a player stepping away)
     opens an event that always goes to the referee.
2. `true_goal` sends `goal` to goal_cam.py over UDP; goal_cam.py saves a replay clip
   and reports what the model saw around the trigger.
3. The decision follows the table below. In **Awaiting Decision** the green and red LEDs
   flash together until the referee clicks **Confirm Goal** or **No Goal**, however long
   that takes.
4. The replay can be stepped through with the website controls or the encoder.
5. The system returns to monitoring and live video.

| IR trigger | Camera evidence | Result |
|---|---|---|
| Yes | A ball seen at ≥ 55 % confidence from 0.5 s before to 4 s after the beam break (decided the moment it is seen) | **Automatic Goal** |
| Yes | No confident ball by 4 s after the break, only a ball that was already lying there, camera unavailable | **Awaiting Decision** |
| No | Ball seen | Keeps monitoring |
| Yes, within 10 s after a goal | Anything | **Awaiting Decision** (it may be the same ball rolling back out) |
| Simulate Event | Anything | **Awaiting Decision** (never automatic) |

Only one event is reviewed at a time. An IR trigger during the red No Goal light opens a
new event at once (play goes on). A trigger while the referee is still reviewing another
event cannot open a second one, so it is flagged on the dashboard ("IR triggered again
during this review") and printed on the board.

A missing ball is never an automatic No Goal. goal_cam.py reports every model run (about 3 a
second) as it finishes, and the goal is awarded on the first run that sees the ball, so the
camera has up to 4 s after the break to see it, e.g. lying in the net. A ball that was already
at the same spot (within 40 px) before the beam broke, such as a spare ball, does not count.
These are starting values, not measured accuracy; they are constants at the top of
`src/goalcam.cpp`: `kAutoConfidence` (0.55: real goals scored 60-75 % on the board),
`kLookBeforeMs` (500), `kLookAfterMs` (4000),
`kParkedMs` (2000) and `kMinBallMovePx` (40).

| State | Green LED | Red LED | Buzzer |
|---|---|---|---|
| Startup, Monitoring, Evaluating Evidence | off | off | silent |
| Awaiting Decision (incl. Simulate Event) | **flashing** | **flashing** | silent |
| Goal (automatic or referee) | **on 3 s** | off | whistle once |
| No Goal (referee, or a corrected automatic goal) | off | **on 3 s** | silent |
| Shutdown | off | off | silent |

While awaiting a decision both LEDs turn on together for 500 ms and off together for
500 ms (`kFlashMs` in `src/controller.cpp`), with no time limit. A decision stops the
flashing at once. This is the only time both LEDs are on together. The dashboard still
shows Awaiting Decision in yellow.

After an automatic goal, the review card offers **Review Replay** (the goal's saved
clip, with the encoder) and **Correct to No Goal** (same history entry, one goal less,
red LED, no sound).

Only one `true_goal` can run at a time (`/tmp/true_goal.lock`), and it is the only
program that starts goal_cam.py, so only one process ever owns the webcam.

## Hardware

BeagleY-AI, USB webcam, three IR break-beam pairs, rotary encoder module with push
button (3.3 V), green and red LEDs (each through a 330 Ω resistor to its GPIO,
cathode to common ground), passive buzzer switched by an NPN transistor.
All signals are 3.3 V.

| Component | GPIO | Header pin |
|---|---|---|
| Encoder CLK / A | GPIO16 | 36 |
| Encoder DT / B | GPIO17 | 11 |
| Encoder SW | GPIO27 | 13 |
| Green LED | GPIO5 | 29 |
| Red LED | GPIO26 | 37 |
| Passive buzzer (via NPN) | GPIO25 | 22 |
| IR sensor 1 | GPIO18 | 12 |
| IR sensor 2 | GPIO23 | 16 |
| IR sensor 3 | GPIO24 | 18 |

Lines are found by name (`gpioinfo` shows them), so gpiochip numbers do not matter.
Pins are defined in `include/pins.h`. Inputs use the internal pull-ups.

## Software needed

- **BeagleY-AI**: CMake 3.16+, g++ with C++17, Python 3 with goal_cam.py and its model
  in `/root/ball` (not in this repository).
- **Laptop**: Node.js 22 or newer (`npm test` uses its built-in WebSocket).

## Find the IP addresses

- Laptop (Windows PowerShell): `ipconfig` - use the IPv4 address of the adapter on
  the same network as the board (Mobile Hotspot is usually `192.168.137.1`).
- BeagleY-AI: `hostname -I`

## Run it

**Laptop** (first time: `cd laptop` then `npm install`):

```powershell
cd laptop
npm start
```

Open http://localhost:3000. The camera address is detected automatically (the board
reports its own IP). To set it by hand, start the server with:

```powershell
$env:CAMERA_HOST = "192.168.137.76"   # the board's IP
npm start
```

**BeagleY-AI** (first time, or after pulling changes):

```bash
cd /root/ENSC-351-Goal-line-Detector
cmake -S . -B build/board -DTRUE_GOAL_MOCK_GPIO=OFF
cmake --build build/board -j4
```

Then, with `LAPTOP_IP` replaced by the laptop's address:

```bash
./build/board/true_goal --server LAPTOP_IP                  # normal use: all three IR sensors
./build/board/true_goal --server LAPTOP_IP --no-ir          # manual testing: Simulate Event only
./build/board/true_goal --server LAPTOP_IP --skip-ir 18     # troubleshooting: leave out a faulty sensor (list: 18,23)
```

`true_goal` starts goal_cam.py itself; do not start it separately. Stop with **Ctrl+C**
(or `kill $(cat /tmp/true_goal.lock)` from another terminal); this releases the GPIO
lines and stops goal_cam.py, which frees the webcam.

## Hardware tests (on the board, with true_goal stopped)

```bash
./build/board/true_goal --test-leds      # green 2 s, red 2 s, both flashing 4 s, then off
./build/board/true_goal --test-buzzer    # plays the goal whistle once
./build/board/true_goal --test-encoder   # prints CLOCKWISE / COUNTERCLOCKWISE / BUTTON PRESSED, Ctrl+C to stop
./build/board/true_goal --check-avi /root/ball/replays/FILE.avi   # a saved replay is readable
```

Camera on its own: `cd /root/ball && python3 -u goal_cam.py`, open
`http://BOARD_IP:8080/stream` in a browser, then Ctrl+C.

### Buzzer

The goal notification is a referee's full-time whistle: **PIP - PIP - PIIIIIP**
(200 ms on, 150 off, 200 on, 150 off, 600 on; about 1.3 s), all at one pitch.
Every setting is at the top of `src/buzzer.cpp`:

- Passive buzzer (default): `kFrequencyHz = 2000`, `kDutyPercent = 25`. Raise the duty
  cycle if it is too quiet; very low duty cycles make it go silent.
- Active buzzer: set `kActiveBuzzer = true`; the pin is just held high for each blast.

## Camera program (camera/goal_cam.py)

`camera/goal_cam.py` is the YOLO camera program. It runs on the board from `/root/ball`,
next to `detect_ball.py` and `best.onnx` (not in this repository), and `true_goal`
starts it. Pulling the repository does **not** update `/root/ball`; after a pull, copy it:

```bash
cd /root/ENSC-351-Goal-line-Detector
sha256sum /root/ball/goal_cam.py      # must be one of the versions camera/goal_cam.py came from:
                                      # eb54ab3fbf622ee51c88c2460ffcebe9873b06183fea97027987ecd69b2b6657 (original)
                                      # 189f2a4bbd42c75b1d3f67994aa96cf98e3482849bec70472afd31c32af04adc (previous)
cp -n /root/ball/goal_cam.py /root/ball/goal_cam.py.bak     # keeps an existing backup
cp camera/goal_cam.py /root/ball/goal_cam.py
sha256sum /root/ball/goal_cam.py      # now ddc773edba49aa09ecfe49c961e5f1edb74fda5d199c50a14e558a4af733b143
```

If the first checksum is neither, the board's goal_cam.py has changed since: do not
copy; merge the changes into it by hand (`diff` against `camera/goal_cam.py`).
To undo: `cp /root/ball/goal_cam.py.bak /root/ball/goal_cam.py`.

When `true_goal` runs it, every finished model run is printed straight away (not shown on
the board's console):

```
RUN 1764400000123 0.912 320 241      # frame time (ms since 1970), best ball score, ball centre
RUN 1764400000456 0.000              # a run that found no ball
```

`true_goal` compares the frame times with the moment the beam broke, so the IR check's 1 s
delay is accounted for, and decides as soon as a run qualifies. For each trigger it also
still prints an `EVIDENCE` line and `camera saw the ball: YES/NO`, which only an older
`true_goal` uses. With an older goal_cam.py (no RUN lines) the decision falls back to that
EVIDENCE line, or to "unverified" if it has none.

## Automated tests

These use simulated GPIO and a stand-in camera; they do not test real hardware.
Use a separate build folder so the real `build/board/true_goal` is never replaced.

```bash
cmake -S . -B build/mock -DTRUE_GOAL_MOCK_GPIO=ON
cmake --build build/mock -j4
ctest --test-dir build/mock --output-on-failure   # C++ tests and python3 tests/test_goal_cam.py
```

`tests/fake_detect_ball.py` can stand in for `detect_ball.py` to run the real
goal_cam.py on a video file without the model (test machines only).

```powershell
cd laptop
npm test
```

## Troubleshooting

| Problem | Fix |
|---|---|
| `True Goal is already running (PID n)` | Stop the other copy: `kill n`. |
| Dashboard says BeagleY-AI Disconnected | Check `--server` is the laptop's IP and Windows Firewall allows Node.js on port 4000. |
| Black camera panel | Check the server's `Camera stream:` line. If the address is wrong, set `CAMERA_HOST` to the board's IP and restart `npm start`. Test `http://BOARD_IP:8080/stream` directly. |
| `Camera not delivering frames` | Check the webcam (`ls /dev/video*`) and that nothing else uses it: `fuser -v /dev/video*`, `pgrep -af goal_cam.py`. |
| `UDP port 5005 is in use` | A goal_cam.py started by hand is still running: `pkill -f goal_cam.py`. |
| IR status Degraded | One sensor is missing or blocked for over 5 s; the board terminal names it. Fix it or use `--skip-ir`. |
| Every IR event says "unverified", or goals are not automatic | `/root/ball/goal_cam.py` is an older copy: copy `camera/goal_cam.py` (see above). |
| An LED never lights | Run `--test-leds`; check the LED, its resistor and polarity (green GPIO5 / pin 29, red GPIO26 / pin 37). |
| Encoder direction reversed | Swap `kEncoderA` and `kEncoderB` in `include/pins.h` and rebuild. |
| `GPIO line GPIOxx not found` | Run `gpioinfo` and check the line names; `include/pins.h` also accepts `"gpiochipN:line"`. |

## Known limitations

- An automatic goal means the IR beam broke and the model saw a soccer ball within 4 s
  (one that was not already lying at that spot). There is no calibrated goal-line region
  in the camera image, so it does not show that the whole ball crossed the line, or that
  the ball seen is the one that broke the beam: any other ball coming into view in those
  4 s also counts. The referee can correct it. The thresholds have not been validated
  against real play.
- The model runs about 3 times a second on the board. One run that sees the ball is
  enough, so a fast ball only needs to be in view for about 0.3 s.
- goal_cam.py ignores triggers within 3 s of the previous one; such an event has no replay.
- An IR receiver that is disconnected reads as "clear" (pull-up), so it cannot be
  detected automatically; use `--test-` commands and the board log when setting up.
- The buzzer uses software PWM, so its pitch can wobble slightly under heavy CPU load.
