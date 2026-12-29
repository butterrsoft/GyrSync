# 📺 GyrSync 

<img width="2000" height="340" alt="Gyr5" src="https://github.com/user-attachments/assets/af9bb90f-d9c1-43df-99e5-139352f99b71" />

CRT TV/monitor protection and diagnostic dongle for 240p/15kHz, 25kHz and/or 480p/31kHz. With EDID, h-pos, v-pos, field-offset, and selectable sync pass/combine/polarity methods. Takes VGA/RGBHV input. Outputs C-sync on VGA pin 13 (or separate sync, if desired) when safe. Otherwise the Red led comes on and sync output is blocked. RGB still passes through, which is harmless on screen.

Powered via your VGA port, or any USB-C cable. Updates/reprograms via a single Gitbash Make command through an $8USD UPDI friend.

<img width="3515" height="1622" alt="Gyrsync_x2" src="https://github.com/user-attachments/assets/982a7636-8f78-4470-845a-da0acb74eb7d" />

## Primary features
* Monitor sync protection at 15kHz and/or 25kHz and/or 31kHz.
* Vsync works at 45-65Hz input. But also when not present, so you can work only with H-sync if desired.
* Great for proving you're outputting the right video mode - comes in handy during system setup!
* VGA (TTL) RGBHV input only (Windows, Linux, MiSTer, HDMI-to-VGA) via DB15 3-row male plug, output via female socket.
* EDID can be turned on/off, and adjusted for H-size and H-pos. Or reprogrammed completely.
* H-pos, V-pos and field-offset direct adjustment.
* C-sync output with or without serration, separate H- and V-sync, sync polarity pass/flip.
* Three user profiles can hold different settings. 
* Lockout mode swallows stray button presses.
* Headless UI operation possible, for the most part.
* Diagnostic tools beyond the simple pass/fail sync rate indication, which by itself is nothing to sneeze at!

<img width="3000" height="730" alt="Plan+test" src="https://github.com/user-attachments/assets/9b727867-fdf2-4eab-9090-752d94e9608e" />

### Read me first
Use a single power source wherever possible - try your VGA port first. If neither LED lights up, use a USB-C cable. *Don't* try to power other devices from the USB-C port on the Gyrsync. The Gyrsync has protection, but if something shorts you don't want to hurt anything.

There is one 1.27mm jumper inside the Gyrsync - allowing UPDI programming via VGA Pin 11 on the female VGA output side. This pin is no longer used by any display, but many/most cables tie it to ground. Leave the jumper off during normal use or the dongle mightn't boot if left in your setup (both red and green LED's will light dimly).

### Acknowledgments/Confessions:
I wanted to update Gambaman’s game-changing [Ultimate VGA to Scart Adapter](https://hackaday.io/project/165634-the-ultimate-vga-to-scart-adapter) and got carried away. Code by Claude, and, yes, I am embarrassed by that. All free and open-source, but who doesn't like seeing their name in print? 😆

## UI Navigation
UI is one button and one LED. Single button-presses change basic modes and adjust settings. Button-holds are timed to move between secondary modes, activating on release. Set the dongle as you want, then lock it so you can’t bump anything.

Dongle starts at Factory Reset – Mode 1, Profile 1, button locked out, Csync output, EDID off, all adjustments at default.

[Introduction and UI Navigation video](https://www.youtube.com/watch?v=2u9bSRtD6DU) Use the timestamps in the video if you need to. Keep the flowcharts below handy during use and remember that when holding the button down to move through the UI, the LED always gives some indication as you move to the next step.

UI full topology:
<img width="1107" height="925" alt="flowchart_Zeb_grey" src="https://github.com/user-attachments/assets/484ebd63-aced-46db-b42e-a8ba3c132aad" />


UI simple topology:
```text
Lockout ──▶ Factory Reset
   │
   ▼
Modes 1-5 ──▶ Profile 1/2/3 ──▶ Mode S ──▶ Mode CS ──▶ Mode ED ──▶ Lockout ──▶ Factory Reset
                                    │
                                    ▼
                                 Mode H ──▶ Mode V ──▶ Mode FO
```

### Lockout Mode UI tables:
| Short press | No change |
|:---|:---|
| UI LED | Blinks mode, profile number |

| Hold, release | 3s | 10s |
|:---|:---|:---|
| UI LED | Blinking | Dark |
| Goes to | Mode 1-5, lockout removed | Factory reset |

### Mode 1-5 UI tables:
| Short press | Changes mode |
|:---|:---|
| UI LED | Blinks new mode, profile number |

| Hold, release | 2s | 4s | 6s | 8s | 11s | 13s | 16s | 25s |
|:---|:---|:---|:---|:---|:---|:---|:---|:---|
| UI LED | 1 blnk | 2 blnks | 3 blnks | 2+2 blnks | Solid | Dark | Blinking | Dark |
| Goes to | Profile 1 | Profile 2 | Profile 3 | Mode S | Mode CS | Mode ED | Lockout (at current settings) | Factory reset |

### Mode S UI tables:
| Short press | Goes to Mode 1 |
|:---|:---|
| UI LED | Blinks Mode 1, profile number |

| Double press | Toggle EDID on/off |
|:---|:---|
| UI LED | Accel./decel. pulses, respectively |

| Hold, release | 2s | 4s | 6s |
|:---|:---|:---|:---|
| UI LED | Solid | Dark | Blinking |
| Goes to | Mode H | Mode V | Mode FO |

### Adjustment Mode UI tables:
| Mode | H, V | ED, FO | CS |
|:---|:---|:---|:---|
| Short press | Step adj. | Step adj. | Sync pass/combine to next method |
| UI LED | Long blink middle and ends of adj. range only | Blink rate slower in middle, faster at ends. Long blink middle and ends. | Pulses method number |

| Hold | 2s | 4s | 6s | 8s (Mode ED only) |
|:---|:---|:---|:---|:---|
| UI LED | Solid | Dark | Solid | Pulsing |
| Action on release | Change adj. direction | Save adj. | Reset to default | Switch between pos/width (ED only) |


## Mode descriptions
Mode 1-5, Mode S information table:
| Mode |🔸Mode 1 | 🔸Mode 2 | 🔸Mode 3 | 🔸Mode 4 | 🔸Mode 5 | 🔸Mode S |
|:---|:---|:---|:---|:---|:---|:---|
| Passes | 15kHz | 31kHz | 15/31kHz | 25kHz | 15/25/31kHz | 15kHz + |
| EDID name | Mode1 - 15kHz | Mode 2 - 31kHz | Mode 3 - dualsyn | Mode 4 - 25kHz | Mode 5 - Trisync | Mode S - special |
| DTD 1 | 640x240p | 640x480p | 640x240p | 496x384p | 1280x240p | 640x240p |
| DTD 2 | 1280x240p | — | 1280x240p | — | 496x384p | 1280x240p |
| DTD 3 | 720x480i | — | 720x480i | — | 720x480i | 720x480i |

* DTD’s are timings/resolutions reported to Windows/Linux if you turn EDID on. Plug and play, baby! (In theory, at least, because Windows can be finicky and I'm waiting for more results from my testers. My RTX 5070, 980ti, old NV Quadro, and Radeon 5450's worked for 640x240p by simply plugging in the GyrSync after turning on EDID. AMD cards don't seem to work, but i will keep looking into this.)
* Windows gets shitty about delivering interlaced video at low res in almost all cases.
* If your video mode pushes right up to the edges of any acceptable sync range, pass/fail detection is inconsistent and the output, along with your picture, will not be usable. Back off and move your modeline a notch or two inside the safe zone.
* Vsync (FPS) must be 45-65Hz, or absent entirely, or all output is blocked!

### 🔸 Mode S - special
Mode S passes 15kHz as normal, but takes 31kHz and halves it to make it 15kHz also - side-by-side images but at true 15kHz. This lets you use Safe Mode, or get out of trouble if Windows keeps grabbing 480p and pissing you off.

If there is no user activity, Mode S diagnoses sync status each 5s (but still blocks sync out of range). Will tell you if your cable is broken or wrong, or just that your system has gone to sleep.

Mode S sync report table:
| UI LED | 1 blink | 2 blinks | 3 blinks | Does nothing |
|:---|:---|:---|:---|:---|
| Means | No V-sync | No H-sync | No sync (both) | Sync ok |

### Adjustment modes
Adjustments are possible without a picture – power the dongle from any USB-C cable. The UI blinks SOS/cannot-adjust in only three scenarios: Mode FO if no interlaced mode is detected (progressive, or just missing vsync), Mode ED if EDID is off, Mode V if the source FPS is unstable. It is easiest to watch the screen while making most adjustments.

Adj. modes fall back to the mode you came from after 20s inactivity, or 30s for Mode ED. Same happens on reboot. Unsaved changes are discarded. After the long-blink at the end of an adjustment range, further presses move back in the other direction. The LED also long blinks at the default position.

Adj. mode h-sync pass table: (Prev. mode = if you were in Mode 4, 25kHz, then Mode ED is still at 25kHz.)
| Mode | Mode CS | Mode ED | Mode H | Mode V | Mode FO |
|:---|:---|:---|:---|:---|:---|
| Passes | Per prev. mode | Per prev. mode | 15/25/31kHz | 15/25/31kHz | 15/25/31kHz |

🔸 **Mode CS** - sync output method table: (On female DB15 output. Flip refers to the input sync polarity. Sync must be in range, still)
| Method | Mthd1 (default) | Mthd2 | Mthd3 | Mthd4 | Mthd5 | Mthd6 | Mthd7 |
|:---|:---|:---|:---|:---|:---|:---|:---|
| Pin13 (H-/C-sync)| Csync | Csync | Csync (no serr.) | pass | flip | pass | flip |
| Pin14 (V-sync)| block | pass | pass | pass | pass | flip | flip |

🔸 **Mode ED** - moves the h-pos and h-size in the EDID. Control defaults to h-pos/left, and when you hold for 8s goes to h-width/narrower. Changes affect *all* DTD’s over the current profile, across all modes. Different profiles can have different Mode ED settings. Changes do not show on the CRT as you make them - you must hit “Detect” under Windows Display Settings to see any changes, or, better, hot plug the dongle while USB-powered.

🔸 **Mode H** - moves h-pos. May *shimmy* very slightly, as the AVR32EB14 is only granular to 50ns. This is more a last-ditch option. If you can, adjust the source, the CRT, or use Mode ED.

🔸 **Mode V** - moves v-pos.
 
🔸 **Mode FO** - field-offset! Interlaced only. Moves the odd field up and down vs the even field, to adjust flicker. I really wanted to try this, and it works, though YMMV.

## EDID
Extended Display Identification Data. Your OS reads it from any monitor and then sends the video timing mode the monitor asked for. The GyrSync transmits 15kHz, 25kHz and 31kHz timings based on how you set it. Modern OS’s are finicky, won’t do interlaced, but *should* grab the base 240p mode from the 15kHz timings and simply display it. Or 384p/480p depending on what you set. Wait for the green LED on the Gyrsync before plugging in your CRT.

NVidia cards seem to work ok, but AMD cards are a WIP.

**Troubleshooting EDID**
* [Go into Mode S](https://www.youtube.com/watch?v=2u9bSRtD6DU&t=462s) and [turn on EDID](https://www.youtube.com/watch?v=2u9bSRtD6DU&t=543s)
* Windows Display Settings > Advanced Display Settings for Desktop Resolution vs Active Signal Resolution. [Turn off scaling in your GPU settings](https://www.youtube.com/watch?v=IokpZT4ZYq4)
* Some older GPU's, OSes, or HDMI-to-VGA adapters may need a monitor plugged in, but not necessarily turned on, for the GyrSync to be detected. 
* Some HDMI-to-VGA dongles may mux-in EDID, which is ok, or simply provide their own, which is not.
* The EDID's allow audio over HDMI - change sound output in Windows if you need to.
* Something like crt_emudriver, CRU, or setting a cmdline.txt EDID in Linux, can override any physical EDID, and you won't see the GyrSync or its modelines listed anywhere. (Sync-protection and other features will still work as normal)

HDMI-to-VGA adapters can be great, but most cheap ones are now complete shit. At time of writing, [this cheap one](https://www.aliexpress.com/item/32976152001.html?spm=a2g0o.order_list.order_list_main.30.49cd1802Jc2KAH) works with the GyrSync, and probably with 240p in general :) (You need the flat cable version with audio). To use this particular converter you need a monitor plugged in, as above.


## Reprogramming:
The GyrSync targets an AVR32EB14, and is intended to be a simple as possible to reprogram. On Windows it needs [ZakKemble's latest AVR build](https://github.com/ZakKemble/avr-gcc-build) along with the install exe's, not zips, for [Git](https://git-scm.com/install/windows) and [Make](https://gnuwin32.sourceforge.net/packages/make.htm). Install git and make, then copy `make.exe`, `libintl3.dll` and `libiconv2.dll` into C:\Program Files\Git\usr\bin (or wherever you installed) or set your paths.

Programming is via UPDI 3-wire serial protocol. Unplug from your GPU or VGA source. Get a low-voltage UPDI friend/clone from aliexpress. Or even cheaper a USB-to-serial adapter set up as this:

<img width="600" height="285" alt="UPDI" src="https://github.com/user-attachments/assets/4fc254f3-601a-4799-928e-6fe3038ee7a7" />

On the Gyrsync, stick pins into the VGA female end – pin 9 is 5V, pin 6, 7 or 8 for GND, and pin 11 for UPDI. Remember the 1.27mm UPDI jumper, or bridge the pins in a reversible fashion. Then open a gitbash (in any right-click context-menu) where you have the project files and type `make clean` then `make TOOLDIR="C:/path/to/avr-gcc-16.1.0-x64-windows/bin/" AVRDUDE="C:/path/to/avr-gcc-16.1.0-x64-windows/bin/avrdude.exe" flash PORT=COM6` remembering to check those paths and com port.

Most USB-to-serial adapters should work, like a CP2102, or even those CH341 eeprom programmers like below (just flip the jumper to TTL and use the pins as marked on the reverse). I did have trouble with a CH340-based cable though.

<img width="300" height="230" alt="CH341" src="https://github.com/user-attachments/assets/8f8ad10a-edc0-4bf3-a797-b003165cab01" />

I wish i could have used USB or something, but the price and size goes up, and microcontrollers with CCL and/xor gates don't use USB :/

### Editing EDID files (for programming)
Edit the project EDID files using a free program like Deltacast, or substitute your own EDID's, but keep the project filenames. The build needs all 6 EDID files named the same as the originals, at either 128 or 256 bytes. The intent is to allow you to adjust the picture a bit or add your own DTD timings, monitor names, etc. There is no protection from bad EDID files in the code, though it will still allow/block sync ranges as normal. If you do not add a CEA extension block or pad the EDID, the code will add an extension block making HDMI audio possible. If you get into trouble, restore the original EDID's.

Linux needs separate EDID's as it interprets the interlaced descriptor differently. 480i on Windows = 240i@60Hz, on Linux = 480i@30Hz. If you don't use interlaced modes you won't notice.







