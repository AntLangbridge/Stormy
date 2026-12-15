# Stormy

**One home for all Stormy (UBTECH Cruzr) development: robot apps, tools, docs and, in time, the conversational AI.**

Status: early development · Public repository · Contributions by arrangement with the UniSC Robotics Lab

## Project goal

The aim is an **autonomous library assistant** for the UniSC Moreton Bay Library. It should navigate designated library areas and give natural, accessible help with library services and academic questions.

The platform will gradually bring together speech recognition and synthesis, verified university information, robot perception, mapping, localisation and navigation, and hardware control, first teleoperated and later autonomous. Other planned features are operating profiles for events such as open days, multilingual interpretation and student-facing accessibility options.

This repo is meant to become the one-stop shop for everything Stormy-related. For now, the conversational AI still lives in its own repo and will be brought in here later:

| Repository | What it holds |
|---|---|
| [CruzrAI](https://github.com/AntLangbridge/CruzrAI) | The conversational AI: local LLM (Ollama), Whisper speech recognition, Orpheus TTS, profiles and verified campus knowledge. Runs on a development PC today. |
| **Stormy** (this repo) | Robot-side code: Android apps for the Cruzr head and the AX12 remote, a laptop drive script, and docs. The AI is planned to move here under `ai/`. |

The project currently targets two Cruzr robots, **Stormy** and **Shady**. Shady runs the same software as Stormy, so every change is tested on Stormy first.

## Hardware and software architecture

Stormy is a Cruzr B made of two computers linked by internal Ethernet:

```text
 ┌───────────────────────────────┐   100 Mb/s Ethernet   ┌────────────────────────────────┐
 │ Head: Android 5.1.1 (RK3288)  │ ───────────────────▶ │ Lower computer: Ubuntu 14.04   │
 │ 192.168.100.100               │                      │ ROS 1 Indigo, 192.168.100.10   │
 │ UI, UBTECH apps, our apps     │   (UBTECH bridge     │ ROS master :11311              │
 │ adb over Wi-Fi :5555          │    TCP 6868: BROKEN) │ base, LiDAR, joints, nav       │
 └───────────────────────────────┘                      └────────────────────────────────┘
        ▲ Wi-Fi                                          
        │ UDP 9750 drive · HTTP 8080 maps · HTTP 8081 video
 ┌──────┴────────────────┐
 │ AX12 handheld remote  │  StormyRemote app
 │ or laptop             │  tools/stormy_remote.py
 └───────────────────────┘
```

- UBTECH's own bridge between head and base (TCP 6868) sends messages the head cannot parse, so it drops about every 5 s. Because of this the stock voice, navigation and status features and the official Cruzr SDK calls that need the base all time out.
- **Workaround used here:** our apps skip the bridge and talk to the ROS 1 master directly (XML-RPC + raw TCPROS) from the head.
- Driving publishes `geometry_msgs/Twist` to `/joystick/cmd_vel`, so UBTECH's `/joystick_controller` safety stop (about 1.0 m) stays in the loop.
- ROS joints are HeadYaw, HeadPitch and the arm and hand joints. There is no waist joint, and only the wheels are continuous.

More detail (topics, message MD5s, confidence marks) is kept in the lab's project reference docs and will move into `docs/`.

## Repository layout

```text
apps/
  StormyLidar/        "Stormy Functions": main head app (au.edu.usc.stormylidar)
  StormyRemote/       AX12 remote-drive and video app (au.edu.usc.stormyremote)
  StormyServices/     "UbtechToggle": turns UBTECH packages on/off (au.edu.usc.stormyservices)
  SwivelTest/         "SwivelTest": reads and holds the waist swivel (au.edu.usc.stormyjointtest)
prototypes/
  LidarViewer/        First LiDAR viewer (sources only, no Gradle project)
tools/
  stormy_remote.py    Drive Stormy from a laptop with a gamepad or keyboard
ai/                   (planned) conversational AI, to be merged in from CruzrAI
docs/                 (planned) architecture, ROS reference, runbooks
```

## The apps

### Stormy Functions (`apps/StormyLidar`)
This runs on the head and is shown on the launcher as **StormyFunctions**.
- Live LiDAR view of `/scan`.
- Joystick teleop, capped at 0.20 m/s and 0.50 rad/s. It has a dead-man control, a STOP button and its own front-stop (±20° cone, 0.25/0.35/0.50 m).
- Accepts remote drive from StormyRemote or the laptop script over UDP 9750. A 4-digit pairing code is required and a 300 ms watchdog stops the robot.
- On-robot mapping to Nav2 format (`map.pgm` + `map.yaml`), served at `http://<head-ip>:8080/`.
- MJPEG video at `:8081` (`/snapshot`, `/stream`, which require `?code=NNNN`).
- Keeps the screen on, and can hide or show UBTECH's voice-assistant helper.
- Holds the waist swivel (the joint UBTECH calls `HeadYaw`) at its current angle when the app starts and on *Enable drive*, so the top half no longer swings when the base turns. *Free swivel* relaxes it so it can be turned by hand: it publishes `head` on `/cruiser_joint_relax` (std_msgs/String), which sets zero resistance on channels 13 and 14. `ALL` relaxes every joint, and other words are rejected with "can't found command". `/joint_power_off` does not release it.

### SwivelTest (`apps/SwivelTest`)
A one-screen test app: *Read angle* reads `HeadYaw` from `/joint_current`, *Hold at current angle* sends one `/cruiser_joint_control` command to that angle and logs the result, and Relax A/B/C try release commands. Debug hook: `am start -n au.edu.usc.stormyjointtest/.MainActivity --es relax_list "a,b,c"` publishes each word on `/cruiser_joint_relax`. The base's replies can be read on `/rosout_agg`.

Why the swivel needs this: after boot nothing commands the swivel servo, because UBTECH's head software normally does that over the broken head-to-base link. The servo reports its angle but gives no torque. `/cruiser_joint_control` positions are in **degrees**, even though the message comment says radians.

### Stormy Remote (`apps/StormyRemote`)
This runs on the AX12. It sends `STRMY1` drive packets at 20 Hz and shows the robot's camera feed.

Wire protocol: `STRMY1 <code> <seq> <lin> <ang> <deadman>`, with the reply `STRMY1 ACK <seq> <OK|BLOCKED|NOSCAN|IDLE>`.

### UbtechToggle (`apps/StormyServices`)
This hides and unhides UBTECH packages on the head **without root**. It runs `pm hide` through its own minimal ADB client connected to the head's adbd on `127.0.0.1:5555`. Packages are grouped into tiers (Voice/face/social, Optional, Cloud, Keep), and the Keep tier is never touched. Hidden packages stay hidden across reboots until you press *Enable all services*.

Notes:
- adbd serves **one connection at a time**, so the toggle only works while the laptop's adb is disconnected.
- On first run the app needs an adb key the head already trusts. The key is placed in the app's private storage on the robot. **It is never kept in this repo.**

### Laptop drive script (`tools/stormy_remote.py`)
```powershell
pip install pygame
python tools\stormy_remote.py <HEAD_IP> <CODE>              # gamepad if found
python tools\stormy_remote.py <HEAD_IP> <CODE> --keyboard   # W/S/A/D, Space stops
```

## Building

You need Android Studio, whose bundled JDK is used. Each app is its own Gradle project, so open `apps/<App>` in Android Studio, or build from PowerShell:

```powershell
$env:JAVA_HOME = "C:\Program Files\Android\Android Studio\jbr"
cd apps\StormyLidar
.\gradlew.bat assembleDebug
```

Before each install, bump `versionCode` and `versionName` in `app/build.gradle.kts`, and name the APK with its version, e.g. `StormyLidar-0.8.9.apk`. APKs are not committed.

The head runs Android 5.1.1, so `minSdk` is 22. StormyServices keeps `targetSdk 22` to get install-time permissions.

## Installing on Stormy

**Preferred: adb over Wi-Fi.** The head's USB port is broken, but network adb is enabled in the head's `build.prop` and survives reboots. The laptop and Stormy must be on the same network, and you can read the head's IP from the Stormy Functions app.

```powershell
$adb = "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe"
& $adb connect <HEAD_IP>:5555
& $adb install -r StormyLidar-0.8.9.apk
& $adb disconnect      # free the single adbd slot for UbtechToggle
```

The first `connect` after a disconnect may say "failed to authenticate" and then succeed.

**Fallback: UBTECH CBIS portal.** Go to Remote Configuration → Application → (app) → Update, then assign it to **Stormy only**. Never tick the whole robot group. CBIS caches uploads by file name, so every upload needs a new file name, or the robot fails with an MD5 mismatch.

## Known issues

| Issue | Status | Note |
|---|---|---|
| UBTECH 6868 head↔base bridge | Open (bypassed) | Message-format mismatch, so stock voice, nav and SDK calls time out |
| Head micro-USB port | Broken off the PCB | Use adb over Wi-Fi or CBIS |
| Video from chest camera | Not working | Base camera driver is dead, and the head camera is held by UBTECH face software |
| Battery shows 255% | Open | Power board doesn't answer over CAN |
| Power off from app | Hangs | `PowerManager.shutdown()` waits on the dead link, so use the master switch |
| Upper body swivels freely | Investigating | Joints report position with ~0 current (not holding torque) |
| ~1.0 m front stop | By design (UBTECH) | `/laser_boundary_limit` on the lower computer |
| Lower-computer admin access | Not available yet | Needed to fix the camera driver and power/CAN link |
| Stock "random phrase" speech | Understood | Vision Wakeup speaks wake-reply phrases when it sees a face |
| CBIS MQTT | Failing | Server TLS certificate expired 2026-12-12 |
| AX12 physical sticks | Not reaching Android | Needs the radio's USB gamepad mode, so use the touch joystick for now |

## Security

- **Never commit adb keys, keystores, APKs, firmware images or the Cruzr SDK zip.** `.gitignore` blocks these. Check `git status` before every commit.
- This repo is public. Don't put robot serials, account details, network names or details of how the robot is secured in commits, issues or docs. Keep those in the lab's private SharePoint.
- Network adb on the head is a development convenience. Close or restrict it before the robot joins a shared or public network such as the library's.
- Remote drive (UDP 9750) and video (8081) are gated by a random 4-digit pairing code. Only use them on a trusted network.

## Disclaimer

This is an experimental research project at the UniSC Robotics Lab. It is not validated for unsupervised operation or safety-critical navigation. UBTECH Cruzr is a product of UBTECH Robotics, and this is not an official UBTECH release. No open-source licence has been chosen yet, so all rights are reserved until one is added.
