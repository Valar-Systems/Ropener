# Ropener Curtain Controller — User Guide

*Firmware 2.6.4*

---

Ropener is a Wi-Fi connected curtain/cover controller. It pulls a poly rope with a small stepper motor to open and close your curtains. You can control it from any web browser on your network — no Home Assistant or cloud account required — or pair it with Home Assistant if you use one. It supports a daily open/close schedule (by fixed clock times or sunrise/sunset), automatic position calibration, and several tuning options.

---

## Contents

1. [At a Glance](#1-at-a-glance)
2. [First-Time Setup: Connect to Wi-Fi](#2-first-time-setup-connect-to-wi-fi)
3. [Open the Web Control Panel](#3-open-the-web-control-panel)
4. [Everyday Use](#4-everyday-use)
5. [Homing (Calibrating the Closed Position)](#5-homing-calibrating-the-closed-position)
6. [Set Up the Daily Schedule](#6-set-up-the-daily-schedule)
7. [Setting Your Timezone](#7-setting-your-timezone)
8. [Timezone POSIX Strings](#8-timezone-posix-strings)
9. [Resetting Wi-Fi or Security](#9-resetting-wi-fi-or-security)
10. [Adjusting How It Moves (Advanced)](#10-adjusting-how-it-moves-advanced)
11. [Home Assistant and Security](#11-home-assistant-and-security)
12. [Troubleshooting](#12-troubleshooting)
13. [Quick Reference](#13-quick-reference)

---

## 1. At a Glance

- **Control from a browser:** open the device's web page on your phone or computer.
- **Three ways to operate:** the web page, the physical buttons on the device, or Home Assistant.
- **Open / close / partial:** drive the curtain fully open, fully closed, or to any position in between.
- **Daily schedule:** open and close automatically every day — at fixed clock times, or following sunrise and sunset.
- **Self-calibrating:** the device finds the fully-closed position by itself (“homing”).

---

## 2. First-Time Setup: Connect to Wi-Fi

The device ships without any saved Wi-Fi network, so the first thing to do is tell it which network to join. There are two ways to do this.

### Option A — The setup hotspot (recommended)

- Power on the device and wait about a minute.
- On your phone or laptop, open the Wi-Fi network list. You will see a network named **“ropener-XXXXXX”**, where XXXXXX is a unique code for your device.
- Write down or take a photo of this full name now — you will need the same “ropener-XXXXXX” to open the device in your browser later (see Section 3). The hotspot disappears once setup is done, so note it before continuing.
- Connect to it. A setup page should open automatically (this is the “captive portal”). If it does not, open a browser and go to `http://192.168.4.1`.
- Choose your home Wi-Fi network from the list, enter its password, and save.
- The device will reboot and join your network. The setup hotspot disappears once it connects successfully.

> **Remember:** the “ropener-XXXXXX” code is also your device's web address — you'll type `http://ropener-XXXXXX.local` into a browser to control it. Keep the code handy.

### Option B — Over USB (Improv)

If the device is plugged into a computer over USB, you can provision it from a web tool that supports “Improv” (for example, [web.esphome.io](https://web.esphome.io)). Open the tool, connect to the device's serial port, and enter your Wi-Fi details when prompted.

> **Note:** Your Wi-Fi details are stored on the device and kept across reboots and firmware updates. You only need to do this once (unless you reset Wi-Fi — see Section 9).

---

## 3. Open the Web Control Panel

Once the device is on your network, open a web browser on the same network and go to:

```
http://ropener-XXXXXX.local
```

Replace XXXXXX with your device's code (the same code shown in the setup hotspot name). The page lists every control and reading described in this guide. Bookmark it for easy access.

> **Tip:** If the `.local` address does not load, your network may not support it. In that case, find the device's IP address in your router and use `http://<that-ip>` instead.

---

## 4. Everyday Use

### From the web page or Home Assistant

- **Open:** raises the cover to the fully-open position.
- **Close:** lowers the cover to the fully-closed position.
- **Set a position:** drag the cover slider to any point from 0% (closed) to 100% (open).
- **Stop:** halts movement immediately and leaves the cover where it is.

> **On the device's web page,** use the **Open**, **Stop** and **Close** buttons at the top of the Control section; **Position** shows how far open the curtain is. The page has no position slider — that is only in Home Assistant. (The “Ropener” row under Diagnostics is the Home Assistant curtain control; on the web page its ↑ arrow greys out whenever the curtain is partly open, so use the buttons instead.)

### Using the physical buttons

The device has three buttons. While the cover is moving, a press of Button 1 or Button 2 stops it immediately. You can also press and hold a button to move the cover only while you hold it — it stops the moment you let go, and stops on its own at the fully open or closed end. This keeps it safe around children and the elderly: the cover never keeps moving on its own.

| Button | Action | What it does |
| --- | --- | --- |
| Button 1 | Tap | Closes the cover (or stops it if moving). |
| Button 1 | Press and hold | Closes only while held; stops on release and at the closed end. |
| Button 1 | Seven quick taps | Starts homing / calibration (see Section 5). |
| Button 2 | Tap | Opens the cover (or stops it if moving). |
| Button 2 | Press and hold | Opens only while held; stops on release and at the open end. |
| Button 1 + Button 2 | Hold both 3 sec | Sets the current position as home / 0% (see Section 5). |
| Button 3 | Long press (3–10 sec) | Clears saved Wi-Fi and reboots into setup (see Section 9). |
| Button 3 | Hold 15–30 sec (buzz at 15 sec) | Security reset: clears the Home Assistant key, web login and Wi-Fi (see Section 9). |

---

## 5. Homing (Calibrating the Closed Position)

> ⚠️ **Important — you must stop homing manually (automatic stop is disabled)**
>
> The sensor that normally detects the closed end (called “StallGuard”) is not working in this version of the firmware. During homing the motor will **NOT** stop by itself. You must watch the curtain and press Stop the moment it reaches the fully-closed position. If you do not stop it, the motor will keep running and strain against the stop. Always stay with the device while homing.

“Homing” teaches the device where the fully-closed position is. The motor drives the curtain toward the closed end; when it arrives, you stop it, and the device marks that spot as 0% (closed). Everything else — the open position, percentages, and the schedule — is measured from there.

Run homing when:

- You first install the device.
- The reported position no longer matches reality (for example after the rope slipped or was pulled by hand).

### How to home (stop it yourself)

1. Start homing: tap Button 1 **seven times quickly**, or click the “Start-Stop Homing” button on the web page.
2. Watch the curtain drive toward the closed end.
3. The instant it reaches the fully-closed position, press Stop — press **either button** once, click **Stop** on the web page, or click “Start-Stop Homing” again. This marks that spot as 0% (closed) and ends homing.

The “State” reading on the web page shows **HOMING** while homing is running and returns to **IDLE** once you press Stop.

**Setting home without driving into the end:** hold both buttons together for 3 seconds to mark the curtain's current spot as home (0%). You can use press-and-hold first to inch the curtain to where you want it — but press-and-hold stops at the spot the device *already* thinks is closed, so this can only move the closed position toward open.

> **If the curtain stops short of closed** (the position has drifted), press-and-hold can't get it the rest of the way. Use homing (the steps above) instead: it keeps driving until you stop it.

---

## 6. Set Up the Daily Schedule

The device can open and close the curtain automatically every day. There are **two scheduling modes** — pick the one you prefer:

- **Fixed times** — open and close at clock times you choose (e.g. 07:00 and 21:00).
- **Sunrise / sunset** — open at sunrise and close at sunset, so the curtain follows the daylight as it shifts through the seasons.

“Schedule Enabled” is the master on/off for whichever mode is active. The “Sun Schedule” switch chooses between the two: OFF uses the fixed times, ON uses sunrise/sunset. Both modes run on local time, so set your Timezone first (Section 7).

### Fixed times (default)

| Control | What to set |
| --- | --- |
| Open Time | The time of day to open the cover (e.g. 07:00). |
| Close Time | The time of day to close the cover (e.g. 21:00). |
| Sun Schedule | Leave this **OFF** to use fixed times. |
| Schedule Enabled | Turn this ON to run the schedule, OFF to pause it. |
| Timezone | Your local timezone, so the times mean what you expect (see Section 7). |

**Steps:**

1. Set your Timezone first (Section 7) — the open/close times are in local time.
2. Set Open Time and Close Time.
3. Make sure Sun Schedule is OFF.
4. Turn Schedule Enabled ON.

### Sunrise / sunset (Sun Schedule)

Turn “Sun Schedule” ON to follow the sun instead of the clock. The curtain opens at sunrise and closes at sunset for your location, recalculated every day so it tracks the changing seasons automatically — no need to adjust times by hand.

For this to be accurate, the device needs to know where it is. Enter your **Latitude** and **Longitude** in decimal degrees (north and east are positive; south and west are negative). You can copy these from any maps app — for example, New York is about Latitude `40.71`, Longitude `-74.01`.

| Control | What to set |
| --- | --- |
| Sun Schedule | Turn this **ON** to use sunrise/sunset. |
| Latitude | Your location's latitude in decimal degrees (e.g. 40.71). |
| Longitude | Your location's longitude in decimal degrees (e.g. -74.01). |
| Sun Open Offset | Minutes to shift the morning open relative to sunrise (see below). |
| Sun Close Offset | Minutes to shift the evening close relative to sunset (see below). |
| Schedule Enabled | Turn this ON to run the schedule. |
| Timezone | Your local timezone (see Section 7). |

**Offsets** let you open or close a little before or after the sun, in minutes:

- A **positive** offset is *after* the event; a **negative** offset is *before* it.
- To open 30 minutes **after** sunrise, set Sun Open Offset to `30`.
- To close 30 minutes **before** sunset, set Sun Close Offset to `-30`.
- Leave both at `0` to open exactly at sunrise and close exactly at sunset.

**Steps:**

1. Set your Timezone (Section 7).
2. Enter your Latitude and Longitude.
3. Optionally set the open/close offsets.
4. Turn Sun Schedule ON.
5. Turn Schedule Enabled ON.

> **Notes:** Both schedules need an internet connection to keep accurate time. Scheduled moves are skipped while the device is homing, and every schedule setting is remembered across reboots. With Sun Schedule ON the fixed Open Time / Close Time are ignored. If you leave Latitude and Longitude at 0, sunrise/sunset will not match your location — set them before relying on the sun schedule.

---

## 7. Setting Your Timezone

The device keeps time using the internet, which provides time in UTC. To make the schedule fire at the correct local time, enter your timezone in the “Timezone” box using a POSIX timezone string. Copy the value for your region from the table in Section 8 and paste it into the Timezone box, then save.

**Example:** for U.S. Eastern time with daylight saving, enter `EST5EDT,M3.2.0,M11.1.0`.

> **Important about the number sign:** In a POSIX timezone string the number is the hours WEST of UTC, so it looks “backwards” compared to the usual UTC offset. U.S. Eastern (UTC−5) is written as 5, Pacific (UTC−8) as 8, and so on. The table in Section 8 already has this right — just copy it exactly, including capitalization and punctuation.

The trailing parts (for example “,M3.2.0,M11.1.0”) are the daylight-saving rules. The U.S. switches on the 2nd Sunday of March and the 1st Sunday of November; the European Union switches on the last Sunday of March and the last Sunday of October. The tables in Section 8 already encode the correct rule for each region — just copy the value exactly. If your area does not observe daylight saving time, use the “without DST” value, which has no trailing rules.

---

## 8. Timezone POSIX Strings

Find your region below and copy the matching string into the Timezone box. Use the “With DST” column if your area changes its clocks twice a year; use “Without DST (standard all year)” if it does not.

### United States

| Zone | Where it's used | With DST | Without DST (standard all year) |
| --- | --- | --- | --- |
| Eastern | New York, Florida, Ohio, most of the East Coast | `EST5EDT,M3.2.0,M11.1.0` | `EST5` |
| Central | Texas, Illinois, Tennessee (western), most of the Midwest | `CST6CDT,M3.2.0,M11.1.0` | `CST6` |
| Mountain | Colorado, Utah, Montana, New Mexico | `MST7MDT,M3.2.0,M11.1.0` | `MST7` |
| Mountain (Arizona) | Most of Arizona — no daylight saving | *(not used)* | `MST7` |
| Pacific | California, Washington, Oregon, Nevada | `PST8PDT,M3.2.0,M11.1.0` | `PST8` |
| Alaska | Most of Alaska | `AKST9AKDT,M3.2.0,M11.1.0` | `AKST9` |
| Hawaii–Aleutian (Aleutian Is.) | Western Aleutian Islands, AK — observes DST | `HST10HDT,M3.2.0,M11.1.0` | `HST10` |
| Hawaii | State of Hawaii — no daylight saving | *(not used)* | `HST10` |
| Atlantic | Puerto Rico, U.S. Virgin Islands — no daylight saving | *(not used)* | `AST4` |
| Samoa | American Samoa — no daylight saving | *(not used)* | `SST11` |
| Chamorro | Guam, Northern Mariana Islands — no daylight saving | *(not used)* | `ChST-10` |
| Wake Island | Wake Island — no daylight saving | *(not used)* | `<+12>-12` |

*Zones marked “(not used)” under With DST do not observe daylight saving time, so only the standard-time string applies. Daylight-saving rules shown reflect current U.S. law (spring forward 2nd Sunday of March, fall back 1st Sunday of November).*

### Europe

Most of Europe observes EU daylight saving (forward on the last Sunday of March, back on the last Sunday of October). Countries that do not change their clocks are listed with a single standard-time value.

| Zone | Where it's used | With DST | Without DST (standard all year) |
| --- | --- | --- | --- |
| Western European | Portugal (mainland), Canary Islands | `WET0WEST,M3.5.0/1,M10.5.0` | `WET0` |
| UK / Ireland | United Kingdom, Ireland | `GMT0BST,M3.5.0/1,M10.5.0` | `GMT0` |
| Central European | France, Germany, Spain, Italy, Netherlands, Belgium, Poland, Sweden, Norway, Denmark, Switzerland, Austria, Czechia — most of central Europe | `CET-1CEST,M3.5.0,M10.5.0/3` | `CET-1` |
| Eastern European | Greece, Finland, Romania, Bulgaria, Estonia, Latvia, Lithuania, Ukraine | `EET-2EEST,M3.5.0/3,M10.5.0/4` | `EET-2` |
| Azores | Azores (Portugal) | `<-01>1<+00>,M3.5.0/0,M10.5.0/1` | `<-01>1` |
| Iceland | Iceland — no daylight saving | *(not used)* | `GMT0` |
| Kaliningrad | Kaliningrad, Russia — no daylight saving | *(not used)* | `EET-2` |
| Moscow | Moscow / western Russia — no daylight saving | *(not used)* | `MSK-3` |
| Belarus | Minsk, Belarus — no daylight saving | *(not used)* | `<+03>-3` |
| Turkey | Türkiye — no daylight saving | *(not used)* | `<+03>-3` |

*Zones marked “(not used)” under With DST do not change their clocks. POSIX values are taken directly from the IANA time zone database.*

---

## 9. Resetting Wi-Fi or Security

Button 3 has two long holds. Neither one moves the curtain or changes its position, calibration, schedule, timezone, MQTT or tuning settings.

**Wi-Fi reset (hold 3–10 seconds).** Use this to move the device to a new network:

- Press and hold Button 3 for 3 to 10 seconds, then let go.
- The device erases its saved network and reboots.
- After rebooting it broadcasts the “ropener-XXXXXX” setup hotspot again. Follow Section 2 to connect it to a network.

**Security reset (hold 15–30 seconds).** Use this if you forgot the web page login, or to start over with Home Assistant (for example before giving the device to someone else):

- Press and hold Button 3. At **15 seconds** the motor gives a short buzz (the curtain doesn't move). Let go before 30 seconds.
- The device erases the Home Assistant encryption key, the web page login and the saved Wi-Fi, then reboots into the setup hotspot. Follow Section 2 to connect it to a network.
- **In Home Assistant**, a card for the device appears under **Settings → Devices & services**. It says the device “disabled transport encryption” and asks you to confirm removing the encryption key. **Click it and confirm** (nothing to type). Home Assistant then sets up a new encrypted connection by itself.

If you let go between 10 and 15 seconds, or after 30 seconds, nothing happens.

---

## 10. Adjusting How It Moves (Advanced)

These settings are optional. The defaults work for a typical installation; change them only if needed. All values are remembered across reboots.

| Setting | What it controls | Notes |
| --- | --- | --- |
| Centimeters | Total travel distance of the curtain, in cm. | Set this to your curtain's open-to-closed travel. Default 30 cm. |
| Close Overtravel | How far past closed a full close keeps pushing, in cm. | Fixes a gap that grows with every close. Default 0 (off). See below. |
| Speed | How fast the motor runs (steps/second). | Higher is faster but louder. Effective max is 2000. |
| Acceleration | How quickly the motor speeds up / slows down. | Higher is snappier; too high can skip or be noisy. |
| Motor Direction | Which way the motor winds the rope (**Normal** / **Reversed ↺**). | Set to **Reversed** if Open and Close are backwards for your install. Your choice is saved and survives a power loss. |
| IRUN value | Motor running current / torque (1–31). | Raise for more pulling force; lower if the driver runs hot. Default 20. Too high makes the driver overheat and cut out — watch Driver Temperature (Diagnostics). |
| SGTHRS value | Sensitivity of the stall detection used for homing (0–255). | See tuning note below. |
| TCOOLTHRS value | Speed threshold above which stall detection is active. | See tuning note below. |

### Close Overtravel (fixing a gap that grows every cycle)

The device tracks the curtain by counting motor steps; it cannot see where the curtain actually is. If the rope slips a little on each close — common with heavy or grommet curtains — the curtain stops slightly short, and the gap grows with every open/close cycle.

Close Overtravel fixes this. Every full close (Close button, the schedule, or 0% on the slider) keeps pushing this many centimeters past the closed position, then sets wherever the curtain stopped as the new closed position. Any travel lost on the way is made up at the end of the same close.

- **Use it only if your curtain closes against something solid** — the two carriages meeting in the middle, or the curtain reaching the end of the rod. Without a stop, each close moves the closed position a little further until it reaches one.
- **Choosing a value:** start at 2 cm. If the gap still builds up, raise it in small steps. It needs to be larger than the gap the curtain loses in one cycle.
- A short motor buzz or rope slip at the very end of a close is normal with this on — that is the curtain being pushed firmly closed.
- Pressing Stop during the overtravel stops the curtain without changing the closed position.

### Tuning stall-based homing (optional)

> **Note:** automatic stall detection is not working in the current firmware, so the SGTHRS / TCOOLTHRS settings have no effect yet — home manually by pressing Stop at the closed position (see Section 5). The guidance below applies once automatic detection is restored.

Homing is meant to detect when the motor meets resistance at the closed end. Two readings on the web page help you tune it:

- **SG_RESULT Sensor:** a live load reading that drops as the motor works harder.
- **TSTEP Sensor:** a measure of motor speed (smaller means faster).

To tune: run the cover under normal load while watching SG_RESULT, note the value it settles at, then set SGTHRS to roughly half of that. If homing stops too early (false stalls), lower SGTHRS; if it does not detect the stop, raise it. Leave these at their defaults unless homing is unreliable.

---

## 11. Home Assistant and Security

If you use Home Assistant, the device is discovered automatically over the local network and appears as a cover plus all the controls and readings in this guide. You do not need Home Assistant to use any feature — the web page offers the same controls.

### Encrypted connection (automatic)

The first time Home Assistant connects (version 2025.8 or newer), it creates an encryption key, stores it on the device and uses it from then on. There's nothing to set up, and from then on only your Home Assistant can talk to the device this way. **API Encryption** under **Security** on the web page shows **Key set** once this has happened. The key itself is never shown.

- **After a security reset** (Section 9), Home Assistant shows a card for the device. Click it and confirm; it re-secures the device by itself.
- **Older Home Assistant versions** keep working without encryption.
- **Other programs** that talk to the device the way Home Assistant does (the ESPHome API) need the key once Home Assistant has set it. MQTT and the web page are not affected.

### Web page login (optional)

By default anyone on your network can open the web page, and use it to change settings or install firmware. The Home Assistant encryption doesn't change that; a login does. To require a login:

1. Under **Security**, enter a **Web Login Username** and **Web Login Password**. The password is never displayed afterwards.
2. Press **Restart** under **Diagnostics**. **Web Login** under **Security** shows **On** after the restart.
3. Your browser now asks for the username and password when you open the page.

The same password protects network firmware uploads from a computer. “Update Firmware (GitHub)” still works once you're logged in. To turn the login off, clear the username and press **Restart**. If you forget the login, use the security reset (Section 9).

### MQTT (for other home automation systems)

If you use something other than Home Assistant (Node-RED, openHAB, Homey, and so on), the device can connect to your MQTT broker. Everything is set on the web page, in the **MQTT** section; no firmware changes are needed.

1. Enter your broker's address in **MQTT Broker** (for example `192.168.1.10` or `mqtt.local`).
2. Set **MQTT Port** if it isn't the standard 1883.
3. If your broker needs a login, enter **MQTT Username** and **MQTT Password**. Once saved, the password shows only as “(saved)” — it can't be read back from the device.
4. Turn on **MQTT Enabled**.

**MQTT Status** shows **Connected** and the topic prefix, for example `ropener-a1b2c3/`. Each device uses its own prefix, so several Ropeners can share one broker. The main topics are:

| Topic | Use |
| --- | --- |
| `<prefix>/cover/ropener/command` | Send `OPEN`, `CLOSE` or `STOP`. |
| `<prefix>/cover/ropener/position/command` | Send a position from `0` (closed) to `100` (open). |
| `<prefix>/cover/ropener/state` | The curtain's state. |
| `<prefix>/cover/ropener/position/state` | The current position, 0–100. |
| `<prefix>/status` | `online` / `offline` (offline is sent automatically if the device drops off). |

Every other reading and setting on the web page has its own topic under the same prefix. Notes:

- Fill in the settings first, then turn on **MQTT Enabled** — it connects straight away. If you change a setting after that (or turn MQTT off), MQTT Status says **press Restart to Apply**: press the **Restart to Apply** button in the MQTT section. The device never restarts by itself for this. Settings are kept across restarts and firmware updates.
- Plain MQTT only (no TLS).
- MQTT runs alongside the web page and Home Assistant; it doesn't replace them. Home Assistant auto-discovery over MQTT is off, so Home Assistant users won't see the device twice.

---

## 12. Troubleshooting

| Symptom | What to try |
| --- | --- |
| Can't find the web page | Make sure your phone/PC is on the same Wi-Fi as the device. Try the device's IP address instead of the `.local` name. Confirm it joined Wi-Fi (the setup hotspot should be gone). |
| No setup hotspot appears | Wait a full minute after power-on. If it already joined a network, hold Button 3 for 3–10 seconds to reset Wi-Fi and try again. |
| Open/Close are reversed | Set the “Motor Direction” setting to **Reversed**. |
| Position is wrong / drifted | Run homing (Section 5) to recalibrate. |
| Position Status shows “Position uncertain - re-home” | The device restarted while the curtain was moving (power cut, crash, or a restart or update mid-move), so it may not know where the curtain is. Run homing (Section 5), or hold both buttons for 3 seconds with the curtain fully closed. The message stays until home is set. **Reset Reason** under Diagnostics says why it restarted. |
| “Update Firmware (GitHub)” didn't update | While it updates, **Firmware Update** shows “Updating… the unit will restart when done”; there's no progress bar, and the device restarts by itself, usually within a minute. If it didn't update, check **Firmware Update** under Diagnostics: it says why the update failed (for example no internet, or GitHub's security certificate couldn't be verified). A failed update never changes the firmware the device is running — fix the cause and press the button again. |
| Curtain closes a little shorter every cycle | First check **Driver Temperature** and **Driver Shutdowns** under Diagnostics. If Driver Temperature ever shows Hot or Overheated, or Driver Shutdowns is above 0, the motor driver is cutting out on long runs: **lower** the Motor Current (IRUN) and keep Speed at Medium. Otherwise the rope may be slipping. In either case, Close Overtravel (Section 10) makes up the difference on every close. |
| Forgot the web page login | Use the security reset: hold Button 3 for 15–30 seconds (Section 9). |
| Home Assistant shows a card saying the device “disabled transport encryption” | Expected after a security reset. Click it and confirm; Home Assistant re-secures the device by itself (Section 11). |
| Schedule fires at the wrong time | Check the Timezone value (Section 7/8) and that the device has internet for time sync. |
| Schedule doesn't run | Confirm “Schedule Enabled” is ON and that Open/Close times are set. |
| Sun schedule opens/closes at the wrong time | Set Latitude and Longitude for your location and check the Timezone (Section 7/8). With Sun Schedule ON, the fixed Open/Close times are ignored. |
| Homing motor doesn't stop on its own | Expected in this version — automatic stop (StallGuard) is disabled. Press Stop when the curtain reaches the closed position (Section 5). |
| Motor driver gets hot / Driver Temperature shows Hot or Overheated | Lower the IRUN value (Motor Current). When the driver overheats it switches the motor off until it cools, which loses position — re-home afterwards. |

---

## 13. Quick Reference

**Web page controls**

| Control (web page) | Purpose |
| --- | --- |
| Ropener (cover) | Open, close, set position, or stop. |
| Open / Stop / Close | Control the curtain from the web page — always available, at any position. Stop while homing sets the closed position. |
| State | Shows IDLE / OPENING / CLOSING / HOMING. |
| Position | How far open the curtain is (0% = closed, 100% = fully open). |
| Start-Stop Homing | Start or cancel calibration. |
| Open Time / Close Time | Daily schedule times (fixed-time mode). |
| Schedule Enabled | Turn the daily schedule on/off. |
| Sun Schedule | Switch between fixed-time and sunrise/sunset scheduling. |
| Latitude / Longitude | Your location used to compute sunrise/sunset. |
| Sun Open Offset / Sun Close Offset | Minutes to shift open/close relative to sunrise/sunset. |
| Timezone | Your local timezone (POSIX string). |
| Centimeters | Curtain travel distance. |
| Close Overtravel | Extra push past closed on every full close, to stop a gap building up. |
| Speed / Acceleration | Motion tuning. |
| Motor Direction | Reverse open/close direction. |
| IRUN value | Motor torque / current. |
| SGTHRS / TCOOLTHRS | Stall-detection tuning for homing. |
| SG_RESULT / TSTEP | Live readings used when tuning homing. |
| Driver Temperature | Motor driver health: OK, Hot, Overheated, or “Overheated earlier – re-home” (Diagnostics). |
| Driver Shutdowns | How many times the motor driver has shut off since the last restart (Diagnostics). Each one loses position. |
| Position Status | OK, or “Position uncertain - re-home” if the device restarted while the curtain was moving (Diagnostics). Clears when home is set. |
| Reset Reason | Why the device last restarted: power on, restart or update, crash, watchdog, or a power supply dip (Diagnostics). |
| Firmware Update | “Updating… the unit will restart when done” after you press “Update Firmware (GitHub)”, or why the update failed (Diagnostics). |
| Web Login Username / Password | Optional web page login (Security). Applies after Restart. |
| Web Login | Off, On, or whether a change applies after the next restart (Security). |
| API Encryption | “Key set” once Home Assistant has secured the connection, otherwise “No key yet” (Security). |
| MQTT Broker / Port / Username / Password / Enabled | Connect to an MQTT broker (Section 11). |
| MQTT Status | Off, Connecting…, Connected with the topic prefix, or “press Restart to Apply” after a change. |
| Restart to Apply | Restarts the device so changed MQTT settings take effect. |

**Physical buttons**

| Physical button | Action |
| --- | --- |
| Button 1 – tap | Close (or stop if moving). |
| Button 1 – hold | Close while held (stops on release and at the closed end). |
| Button 1 – seven quick taps | Start homing. |
| Button 2 – tap | Open (or stop if moving). |
| Button 2 – hold | Open while held (stops on release and at the open end). |
| Both buttons – hold 3 sec | Set current position as home (0%). |
| Button 3 – hold 3–10 sec | Reset Wi-Fi and reboot to setup. |
| Button 3 – hold 15–30 sec | Security reset: clears the Home Assistant key, web login and Wi-Fi (buzz at 15 sec). |

---

*Valar Systems • [valarsystems.com](https://valarsystems.com)*
