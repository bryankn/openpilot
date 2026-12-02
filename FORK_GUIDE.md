# bryankn/openpilot (sunnypilot fork) — changelog and quick guide

Branch: `vtb-sla-sunnylink-jetlink-bsm` in [bryankn/openpilot](https://github.com/bryankn/openpilot), with opendbc from [bryankn/opendbc](https://github.com/bryankn/opendbc).
Based on bfayers `vtb-sla-sunnylink-jetlink` (`b6daee1`, 30 Nov 2026; sunnypilot 2026.003.000).
Tested on: Tesla Model 3 (2019, HW2.5) with a comma four.

## Installing

> Made and tested for a **Tesla Model 3 with HW2.5**. It includes bfayers' Tesla safety changes. For other cars, use regular [sunnypilot](https://github.com/sunnypilot/sunnypilot).

1. Make a settings backup via sunnylink first: installing other software wipes the current install.
2. On the comma: uninstall / reset until the setup screen, choose **Custom Software** and enter:
   `installer.comma.ai/bryankn/vtb-sla-sunnylink-jetlink-bsm`
3. The first start takes a long time (about 10–20 minutes): everything is built on the device.
4. All settings added by this fork are **off or unchanged by default**; see the guide below.

Updating later: the device follows this branch like any custom install. Rolling back: install `installer.comma.ai/bfayers/vtb-sla-sunnylink-jetlink`.

Use at your own risk. Always pay attention and be ready to take over.

---

## Changelog

### 2026-12-03: second-cancel MADS option removed
- The "Second Cancel Disables Steering" option from `7df99cd` has been removed again; MADS works as in bfayers.
  - Reason: on Tesla HW2.5 it never triggered, because the Tesla only sends a "cancel" while cruise is active. Once gas/brake control is off, a second stalk push is not visible to the comma.
  - To turn MADS steering off: brake, or use the pedal gesture.

### 2026-12-02 (`4548033`): lane change alerts
- **New: short alerts that explain why a lane change is held back** by one of the options below.
  - **Steer Left / Narrow Lane** (or Right): the automatic lane change waits because the adjacent lane looks too narrow. A steering nudge still starts it.
  - **Lane Change Unavailable: Release Signal**: one lane change has already been done with this turn signal.
  - Both are silent and display only. Blind spot and road edge alerts take priority.
  - They only appear when the matching option is on.

### 2026-12-02 (`0007db3`): optional StarPilot features
Four features ported from StarPilot 7.0.3 (MIT). Each is a separate setting and **off by default**. Off means exactly the previous behaviour.
- **Auto Lane Change: Minimum Lane Width** (Steering → Lane Change; Off / 2.5 / 2.75 / 3.0 / 3.25 m).
  - An automatic (nudgeless) lane change only starts when the model sees an adjacent lane at least this wide and no road edge closer than that lane.
  - A steering nudge still works.
  - Checks lane geometry only, not traffic. A wide hard shoulder can count as a lane.
- **One Lane Change per Signal** (Steering → Lane Change; on/off).
  - Only one assisted lane change until you release the turn signal, including with a nudge.
- **Highway Smoothing** (Steering → Highway Smoothing; Off / 1–10).
  - Reduces small steering corrections on near-straight roads above about 64 km/h.
  - Fades out in curves, when signaling, when you steer and during lane changes. Large corrections always pass through.
  - **Affects steering.** Higher levels react more slowly to drift and crosswind.
- **Lead Approach Buffer** (Cruise; on/off).
  - Gradually adds following distance (up to about +0.2 s) when closing in on a slower or braking lead vehicle, so braking starts earlier and smoother.
  - Only ever increases distance. **Affects gas/brake** (only towards more distance). Needs alpha longitudinal.

### 2026-12-02 (`7df99cd`)
- **New: "Lane Change when Blind Spot Unavailable"** (sunnylink → Steering → Lane Change).
  - Controls lane changes when the Tesla reports the blind spot as *not available* (SNA).
  - Options:
    - *Block*: default, same as before.
    - *Nudge*: lane change only with a steering nudge.
    - *As Configured*: follows "Auto Lane Change by Blinker", may be nudgeless.
  - A real blind spot warning always blocks.
  - The "lane change blocked" alert only appears when the lane change is actually blocked.
- ~~Second "cancel" turns MADS steering off~~: removed on 2026-12-03 (did not work on HW2.5, see above).

### 2026-12-01 (`67823bc`)
- **New: "Minimum Alert Volume"** (sunnylink → Device).
  - Options: *Automatic* / *Medium* (≥20%) / *Loud* (≥45%) / *Max*.
  - Only ever makes alerts louder, never quieter.
- **Fix: speed limit "none" showed as 155 km/h.** The Tesla NONE value is now read as "no limit".
- **Fix: screen stuck on the comma logo** after tapping *sunnylink → sensitive parameters*.
  - Cause: a removed icon crashed the UI.
  - Added a test that checks every referenced icon exists.
- **Fix: false orange blind spot icons.**
  - Tesla HW2.5 usually reports the blind spot as "not available" (SNA), which was shown as "vehicle present".
  - The icon now only lights up for a real warning.
  - Lane change logic unchanged here; see 2026-12-02 for the setting.

### Inherited from bfayers (unchanged)
- "vtb" angle-based Cooperative Steering, MADS without Tesla restrictions, MADS off via pedal gesture.
- SCC-V, Jetlink, sunnylink off by default.
- Panda safety changes: disengage at 5 Nm, gas detection, latch on stock DAS steering.

---

## Quick guide

### Driving
| Action | Result |
|---|---|
| Stalk down once | sunnypilot on: steering + gas/brake (alpha longitudinal) |
| Stalk up once | gas/brake off, **MADS steering stays on** |
| Brake | everything off ("Steering Mode on Brake: Disengage") |
| Hold gas + tap brake (or the reverse) | MADS steering off (pedal gesture) |
| Turn signal | lane change per your settings; always check mirrors and blind spot yourself |

The driving model controls speed, including at traffic lights; comma removed the old "chill" mode. Your set speed is the upper limit. Always be ready to take over. With alpha longitudinal on, Tesla's own AEB may be disabled.

### Key settings (via sunnylink.ai or the comma)
| Setting | Where | Advice |
|---|---|---|
| Lane Change when Blind Spot Unavailable | Steering → Lane Change | *Block* = safest; *As Configured* = nudgeless, check carefully yourself |
| Auto Lane Change by Blinker | Steering → Lane Change | Nudge or a short timer |
| Minimum Alert Volume | Device | Medium or Loud |
| Show Blind Spot Warnings | Visuals | on (now only shows real warnings) |
| Speed Limit Assist Mode | Cruise | *Warning* first, then *Assist* if you want |
| Green Light / Lead Departure Alert | Visuals | on (sound only on comma four) |
| Auto Lane Change: Minimum Lane Width | Steering → Lane Change | optional; start with 3.0 m |
| One Lane Change per Signal | Steering → Lane Change | optional |
| Lead Approach Buffer | Cruise | optional |
| Highway Smoothing | Steering | optional; start at 2–3, increase in small steps |

**Trying the StarPilot options:** turn on **one at a time** and drive at least once with it before the next. Suggested order (least to most effect on driving): One Lane Change per Signal → Minimum Lane Width → Lead Approach Buffer → Highway Smoothing. Not happy? Set it back to Off; the previous behaviour returns immediately.

### Lane change alerts
| Alert | Meaning | What to do |
|---|---|---|
| Steer Left / Confirm Lane Change | waiting for a nudge | check, then nudge the wheel |
| Car in Blindspot | blind spot warning (or "not available" with *Block*) | wait; the lane change is blocked |
| Lane Change Unavailable: Road Edge | road edge on that side | nudge to override, if safe |
| Steer Left / Narrow Lane | adjacent lane too narrow for an automatic change | nudge if you still want to change |
| Lane Change Unavailable: Release Signal | already changed lanes with this signal | release and signal again |

**Leave alone:** *sunnylink → sensitive parameters* (fixed now, but not needed), GitHub Runner, copyparty.

### Updates
- Every morning [bryankn/sunnypilot-update-checker](https://github.com/bryankn/sunnypilot-update-checker) checks whether bfayers released a new version. If so, it opens an issue.
- **Nothing is installed automatically.** A new bfayers version is only merged after review.
- The comma follows this fork's branch, which only changes after review.

### Rolling back
**One step back:** every version is a commit on the branch. Over SSH, check out an earlier one, e.g. `0007db3` (without the alerts) or `7df99cd` (without the StarPilot options), then reboot. Usually turning the option off is enough.

**Fully back to bfayers**, via SSH:
1. Check out `bfayers` / `vtb-sla-sunnylink-jetlink` (commit `b6daee1`) with opendbc `fc6b17aa`.
2. Reboot.

Settings are kept. **Never use "Uninstall"**: it wipes everything.

### Backups
- Make a settings backup via sunnylink.ai before installing or rolling back.

### Known limitations
- Blind spot (HW2.5): almost always "not available". When it does work is unknown.
- 2 existing sunnypilot tests fail because of a deliberate bfayers change (MADS restriction for Tesla removed). All tests for this fork's changes pass on the comma.
- Settings added by this fork (blind spot unavailable, Minimum Alert Volume, the StarPilot options) can only be changed via sunnylink.ai for now, not on the comma screen.
