# SCPI extensions for desktop clients

These commands work over USBTMC and the virtual COM port. The existing
`WAV:PRE?` and `WAV:DATA?` commands retain their per-channel interface.

## Capabilities

`SYST:CAP?` returns a CSV line of `KEY=value` fields. The fields identify the board
(`MODEL`), firmware version (`FW`), number of scope inputs (`CHAN`), maximum record
depth (`REC`), generator driver (`GEN`), DMM count class (`DMM`), and interleave
mode (`INTL`, `SEL` for selectable CH1 interleave or `AUTO` for timebase-driven
interleave). `PAR=1` indicates parallel measurements. `UPL=1` and `INST=1`
indicate firmware upload and installation over USB. Those commands require a USB
session even when the capability query is sent over Wi-Fi.

`DATA` and `CAL` are semicolon-separated lists. Data kinds include `WAVE`,
`ENV`, `VIEW`, `MEAS`, `SPEC`, `BODE`, and `DEC`. `CONT`, `MENU`, `LOOKS`,
and `BODECTL` advertise the menu, action, appearance, and Bode control commands.
Both models list `INT` for interleave offset calibration alongside `ZERO` and `GAIN`.
Clients should ignore keys and kinds they do not recognize.

## Menu controls

| Command | Result |
| --- | --- |
| `<menu>:CONT? <row>` | A choice replies with `index,"name"`. A number replies with its current integer value. |
| `<menu>:CONT:OPT? <row>[,<start>]` | One page of choice names as `total,count,"name",...`. The index starts at zero. For another page, add `count` to the previous `start`. |
| `<menu>:CONT <row>,<value>` | Commits an index or a number using the menu's limits and apply path. |
| `ANAL:ACT <action>` | Runs `CENTERCHANNELS`, `RESETPAN`, `TRIGGERMIDPOINT`, `ARMSINGLE`, `SAVECSV`, or `SAVERAW`. |
| `BODE:ACT <action>` | Runs `OPEN`, `RUN`, `STOP`, `SETUP`, `PLOT`, `RESULTS`, `SAVECSV`, or `EXIT`. |

Use `DISP` for the Display menu, `CHAN1` and `CHAN2` for the Channel menu,
`ACQ` for Acquisition, `MEAS` for Measurements, and `SYST:DMM` for the DMM.
Bode Setup uses `BODE:CONT`. Layouts and colors use `ANAL:LAY`, `SOUR:LAY`,
`SYST:DMM:LAY` and `ANAL:COL` in place of `<menu>:CONT` in the commands above.

Unavailable rows in the active SCPI profile and writes blocked by an active
instrument operation queue `-221`. A menu from an inactive profile queues
`-113`. For example, `SYST:DMM:CONT? RANGE` requires DMM mode or parallel
measurements.
A device that started without a working display refuses menu writes,
`ANAL:ACT` and `BODE:ACT` with `-221`. Menu queries remain available.
A capture-changing write gives back the issuing session's waveform lease before
applying the change. Other sessions retain their own leases.

Before a Bode sweep captures its first point, USBTMC and the current CDC or
Wireless Module session give back their waveform record leases. An interrupted
waveform block keeps its announced length and queues `-230`.

### Settings paths

| Command | Result |
| --- | --- |
| `SYST:SET? "path"` | The current setting as a JSON number, Boolean, or string. |
| `SYST:SET "path",value` | Applies one setting using the menu and `settings.json` validation. |
| `SYST:SET:KEYS? "path"[,start]` | `total,count` followed by the paths under a group or the choices for a setting. Start at zero and advance by `count`. Pass `""` to list all supported paths. |

For example, `SYST:SET "display.brightness",65` adjusts the backlight and
`SYST:SET:KEYS? "display.language"` lists languages supported by this build.

**Settings → Device → Power → 1 kHz reference** controls the automatic probe compensation signal
while the scope is active and the manual generator output is off. The default is enabled, including
for settings saved before this option was added. The instrument saves the choice during a normal
shutdown or restart. Set `SYST:SET "generator.reference_output",OFF` to disable it. `OUTP ON` still
drives the waveform selected in the generator.

Changing `display.language` is available from the measurement screen or
Settings. It returns `-221` while an instrument panel such as Channel is open.
Changes to capture settings also return `-221` while a field is being edited
in Channel or Acquisition. In browse mode, the panel uses the new capture
settings for subsequent edits. Settings queries remain available when a device
started without a working display, and writes return `-221`.

## FFT and Bode data

| Command | Result |
| --- | --- |
| `WAV:SPEC?` | The spectrum shown by the scope's FFT or FFT overlay view. The payload begins with `revision,CHANn,bins,binHz,peakHz,voltsPerCode,window,averaged` and LF, followed by `bins` float32 magnitudes in ADC codes, starting at DC. |
| `BODE:STAT?` | `state,points,measured,sweep`. States are `IDLE`, `RUN`, `DONE`, `STOPPED`, and `FAILED`. The sweep ID starts at zero and changes when a sweep starts, including sweeps started at the instrument. |
| `BODE:DATA?` | The same status fields and LF, followed by `measured` rows. Each row contains frequency in Hz, gain in dB, and phase in degrees as float32, then the point flags as uint32. |

Both data queries return IEEE 488.2 definite-length blocks. All numbers after the
ASCII header are little-endian. The trailing LF is outside the declared block.
The data queries share the waveform preview and measurement workspace. A busy
workspace returns `NAN` and queues `-200`. The snapshots remain stable while the
next acquisition or Bode point is processed and require no waveform record lease.

`WAV:SPEC?` returns `NAN` and queues `-221` until a usable FFT is displayed.
`CHANn` identifies the physical input. `binHz` is the frequency spacing,
`peakHz` is `NAN` when no peak was found, and `voltsPerCode` is zero when the
input has no calibration. The window is `RECT`, `HANN`, `HAMMING`, or
`BLACKMAN`. `averaged` counts the frames contributing to the displayed power mean,
up to the selected averaging count. Choose Off, 4, 16 or 64 in **Analyze → Display →
FFT → FFT averages**, or use `DISP:CONT FFTAVERAGE`. The selected count is stored
as `plot.fft.averages` in the theme when averaging is on. Changes to the FFT input
or view restart the mean. Repainting a held frame leaves the count unchanged.

Enable **Analyze → Display → FFT → THD**, or send `DISP:CONT FFTTHD,1` to show
the harmonic distortion of a resolved tone in **FFT** and **Y-T+FFT**. The
readout gives the percentage and the measured range, from H2 through at most
H5. It shows `THD --` when the displayed spectrum cannot support a reliable
estimate. The option defaults to Off and is stored as `plot.fft.thd` in the
theme when enabled. The readout follows the FFT window and averaging settings.
With the Rectangular window, THD requires the fundamental to fall on an FFT bin.

The Bode flags use the same bits as the CSV.
The gain is valid when `flags & 0x3F7` is zero. Phase additionally requires
`flags & 0x08` to be zero. Bit `0x400` marks an average with fewer valid records
than requested.

## Scope calibration

These commands run the procedures from Settings > Device > Scope calibration. The client asks the
user to prepare the inputs before starting. The instrument shows the regular calibration progress and
outcome. Use `SYST:CAL:ABOR` to cancel from the client. The gain progress panel also has a Cancel row.
See [Calibration](https://github.com/bve/OpenOSC/wiki/Calibration).

Start from the oscilloscope measurement screen. A start returns `-221` if a menu or panel is open, a
`SYST:KEY` press is in progress, or the instrument is calibrating, running Auto Setup or a Bode sweep,
in USB Remote, shutting down, or entering Recovery. Scope settings are refused during zero or gain
calibration. `*OPC?` waits for zero and interleave calibration. When gain calibration reaches `WAIT`,
`REVIEW`, or `RETRY`, `*OPC?` can complete while the instrument waits for the client.

| Command | Result |
| --- | --- |
| `SYST:CAL:ZERO HARD\|SOFT` | Hardware zero (both inputs grounded) or software zero (both disconnected). About 15 to 60 s. |
| `SYST:CAL:GAIN <ch>,<V/div>,<V>` | Gain of one range: channel 1 or 2, the V/div at the input (20 mV to 10 V, the probe not included) and the reference at the probe tip (up to 400 V; units such as `mV` accepted). `-221` without a factory calibration. The span must be 40 to 110 codes (`-222`). It measures the grounded tip first, then waits (`WAIT`). |
| `SYST:CAL:GAIN:PROC` | `WAIT`: the reference is on the tip, measure it (then `REVIEW` with the proposed gain). `RETRY`: the ground reading was refused, measure the ground again. `-221` in any other step. |
| `SYST:CAL:GAIN:SAVE` | Keep the reviewed gain (`REVIEW` only, else `-221`). `SYST:CAL:ABOR` drops it. |
| `SYST:CAL:INT` | Measure interleave offset with CH1 grounded and interleaving in RUN, CH2 off, and Auto trigger. ZT706S measures at 280 MHz and saves a single service offset. ZT703S saves an offset for the current timing. |
| `SYST:CAL:ABOR` | Cancels a running calibration; nothing running, or only its restore of the settings left: no effect. |
| `SYST:CAL:STAT?` | `kind,state,result,percent,run[,a,b,c]` for the last calibration started, also from the menu (`NONE` since power-on). `run` counts the calibrations begun since power-on (also a zero the meter refused itself, which then shows its reason): a client compares it with the value before its start to tell its run from the last one. `kind`: `NONE`, `HZERO`, `SZERO`, `GAIN`, `INT`. `state`: `IDLE`, `RUN`, or for a gain `WAIT`, `REVIEW` and `RETRY`. `result` while running: `RUN`; for zero and gain then `COMPLETE`, `BUSY` (refused: another operation), `CANCELLED`, `INPUT` (the input was not as asked), `UNCALIBRATED`, `TIMEOUT`, `IO`, `HARDWARE`, `RESTORE`, `SHADOWED` (hardware zero in force: software zero refused); for `INT` `MEASURED`, `NOTQUIET`, `RANGE`, `TIMEOUT`, `INTERRUPTED`, `CANCELLED`, `SAVE`, `CLIPPED`. Gain in `REVIEW` or `COMPLETE` adds the proposed gain, the gain in force before and the span in codes; `INT` `MEASURED` or `NOTQUIET` adds the offset and spread in codes and the core clock in MHz. |

## Waveform transfer

| Command | Result |
| --- | --- |
| `WAV:FRAM?` | Fetch the enabled, calibrated channels from one acquisition. Uses the session's `WAV:STAR`, `WAV:STOP`, `WAV:POIN` and `WAV:POIN:MODE` settings. |
| `WAV:VIEW? [buckets]` | Fetch a min/max preview of the window selected by `WAV:STAR` and `WAV:STOP`. The default is 320 buckets. The range is 100 to 1024. |
| `WAV:POIN:MODE STR` | Send every stride-th sample when `WAV:POIN` is nonzero. This is the default. |
| `WAV:POIN:MODE PEAK` | Send the minimum and maximum of each bucket when `WAV:POIN` is nonzero. The bucket size is the stride used by `STR`. A narrow pulse within a bucket contributes to its extrema. |
| `WAV:ENV? [buckets]` | Fetch min/max pairs for the entire acquisition. The default is 1500 buckets. The valid range is 100 to 524288. Leaves the session's waveform settings unchanged. |

`WAV:FRAM?`, `WAV:VIEW?` and `WAV:ENV?` return an IEEE 488.2 definite-length block
with a nine-digit size field. The payload begins with an ASCII line
`sequence,channel_count`. The next line for each included channel is
`CHANn,<preamble>`, where the preamble describes that channel's payload.
All these lines end in LF. The channel data follows in the same order as
the preambles. A final LF terminates the block and is outside its payload.

Preamble type 0 sends one unsigned byte per point. Type 1 sends two bytes
per bucket, minimum followed by maximum. The preamble's point count is
the number of buckets in type 1. The bytes use the same vertical scaling
and offset as the existing `WAV:DATA?` byte format. The last bucket may
contain fewer samples.

In RUN, each frame, preview or envelope query waits for a fresh acquisition.
The instrument allows one second plus the configured record duration and the
larger of one second or a quarter of that duration. Set the host read timeout
above this limit, which can reach 251 seconds at the slowest timebase.
If no new record arrives in time, the reply is `NAN` and the error queue reports `-230`.
In HOLD or after a completed Single, each query returns the held record.

`WAV:VIEW?` prepares the min/max pairs in a small buffer and releases the source record
before the client finishes reading the block. This lets the scope continue acquiring over
a slow connection. The preview has its own bucket count and leaves the session's other
waveform settings in place. The record is released after staging, so use `WAV:FRAM?` to
read measurements or raw samples tied to the frame just received. A preview uses the
workspace shared with `WAV:MEAS?`, and a busy workspace yields `NAN` with `-200`.

## Wireless Module commands

`SYST:WIRE:STAT?` reports the GPIO link to the Wireless Module. The comma-separated fields
are baud (0 when the link is off), transactions, accepted replies,
missing replies, interrupted transactions, DMA faults, stream requests, stream output
bytes, legacy exchange output bytes, SCPI input bytes, speed fallbacks, full request
retries, aborted SCPI sessions, requests missing from the module's reply cache,
streams saved for retry after a rate change, and confirmations requested at 500 kbaud before replay.
Counters accumulate since the instrument started.

`SYST:WIRE:BUZZ <frequency_hz>,<duration_ms>[,<frequency_hz>,<duration_ms>...]` queues a melody on GPIO1 of a supported Wireless Module. An active link is required. Each melody contains up to 16 notes or rests. Frequencies are integers from 100 to 8000 Hz, with `0` for a rest. Durations are integers from 10 to 5000 ms. A new melody replaces the current one, and `SYST:WIRE:BUZZ:STOP` stops it.

`SYST:WIRE:BUZZ?` returns `available,playing` as two `0` or `1` values from the latest link status. A rest and a held diode-test tone both count as playback. Automatic playback can resume after `SYST:WIRE:BUZZ:STOP` while the probes stay shorted. The instrument returns `0,0` when the link is off or the module firmware lacks buzzer support.

```text
SYST:WIRE:BUZZ 440,180,0,60,659,220,880,380
```

`SYST:WIRE:RSSI?` returns the latest Wi-Fi and BLE receive levels in dBm, then the number of
clients associated with the module in Access Point mode. In Station mode the Wi-Fi level is
from the joined access point. In Access Point mode it is the weakest measured client.
An unavailable level reads `NAN`. With the Wireless Module link off or unavailable,
the reply is `NAN,NAN,0`. The client count is `0` outside Access Point mode.

## Grouped scope queries

`ACQ:STAT?` and `ACQ:SETT?` return the following individual query replies in one line,
separated by `|`. Commas within a field retain their original meaning. A field that is
currently unavailable reads `NAN` without adding an error to the queue.

| Query | Fields in reply order |
|---|---|
| `ACQ:STAT?` | `TRIG:STAT?`, `TRIG:SWE?`, `ACQ:SRAT?`, `ACQ:INT:STAT?`, `ACQ:PROG?`, `CHAN1:FCNT?`, `CHAN2:FCNT?`, `MEAS:FCNT:QUAL?`, `SYST:REM?` |
| `ACQ:SETT?` | `TIM:SCAL?`, `TIM:OFFS?`, `TRIG:EDGE:SOUR?`, `TRIG:EDGE:SLOP?`, `TRIG:EDGE:LEV?`, `TRIG:EDGE:NREJ?`, `TRIG:POS?`, `ACQ:MDEP?`, `ACQ:ROLL?`, `ACQ:INT?`, then `DISP?`, `COUP?`, `PROB?`, `SCAL?`, `OFFS?` for CHAN1 and again for CHAN2, then `TRIG:MODE?`, `TRIG:WHEN?`, `TRIG:TIME:LOW?`, `TRIG:TIME:UPP?`, `TRIG:LEV:LOW?`, `TRIG:LEV:HIGH?` |

Read video settings separately with `TRIG:VID:STAN?`, `TRIG:VID:SYNC?` and `TRIG:VID:LINE?`.

## Scope, DMM and generator together

`SYST:PAR ON` serves the scope, the DMM and the generator in one session. The mode is off
by default and turns off again with `SYST:PAR OFF`. `SYST:PAR?` reads `1` or `0`. A device
that cannot take the change answers `-221` and keeps its state. Turning it off while it is
already off is always accepted.

| Commands | Off | On |
| --- | --- | --- |
| Scope commands (`TIM:`, `TRIG:`, `CHAN<n>:`, `ACQ:`, `WAV:`, `RUN`, `STOP`, `SING`, ...) | Scope profile only | Either profile |
| `SYST:DMM:...` | DMM profile only | Either profile |
| `DMM:<command>`, for example `DMM:CONF:VOLT:DC`, `DMM:MEAS?`, `DMM:READ?`, `DMM:FUNC?`, `DMM:AUTO`, `DMM:RANG 2` | DMM profile only | Either profile |
| Unprefixed DMM profile commands (`CONF:...`, `MEAS?`, `READ?`, `FUNC?`, `AUTO`, `RANG`, ...) | DMM profile only | DMM profile only |
| Generator, files, decoder and other `SYST:` commands | Either profile | Either profile |

`DMM:` takes every DMM profile command except `SYST:DMM:...`, which needs no prefix.
An unknown `DMM:` command answers `-113`. Use `DMM:AUTO` for the DMM's automatic range and
`AUToscale` for the scope's Auto Setup. In the scope profile `AUTO` is the short form of
`AUToscale`. In the DMM profile it selects the DMM's automatic range, as it always has.

By default, scope Auto Setup can move each channel's vertical 0 V reference to centre its waveform.
`SYST:SET "scope.keys.keep_offset",ON` keeps the vertical 0 V position set for each channel while Auto Setup
chooses V/div and time/div. This is **Keep 0 V** under **Settings → Display → Scope shortcuts →
AUTO vertical offset**. Use `OFF` to restore the default **Auto** behaviour.
With 0 V at or beyond a grid edge, part of a waveform may stay outside the visible plot.

The profile is the one in force when parallel mode turns on. `*IDN?` keeps that identity
(`DS1052` or `XDM1041`), and the unprefixed commands keep following it. A new session on
the same device gets the same profile. While parallel mode is on, `SYST:MODE` changes only
the screen and keeps the session. After `SYST:PAR OFF` the profile follows the selected
measurement again. If that measurement differs from the profile, USB reconnects as it does
after `SYST:MODE`. Wi-Fi and Bluetooth LE SCPI keep their sessions through both commands.
On the ZT703S, activating parallel mode from the DMM profile can also
cause USB to re-enumerate as the scope powers up. After reconnecting, check `SYST:PAR?`
before sending the command again.

Set the generator with `SOUR:FUNC` and `SOUR:FREQ`. Use `OUTP ON` and `OUTP OFF` to
control its output independently of the measurement modes.

A DMM command that starts an operation (a function, `AUTO` or a range) holds the next
command of its session until the operation ends, up to 8 seconds. `*OPC?`, `*OPC` and
`*WAI` wait for any operation in progress, a generator command and a running `SING`. Each
of these waits holds only the session that issued it. Acquisition and the other session
continue. To read frames while the DMM changes function, use USBTMC for the scope and the
virtual COM port for the DMM and the generator. You can also poll instead of waiting:
`TRIG:STAT?` or `ACQ:FRAM?` for the scope, and the sequence field of `SYST:DMM:RES?` for
the DMM.

## Measurements

`WAV:MEAS? SCR` computes measurements for the sample window selected by
`WAV:STAR` and `WAV:STOP`, using the scope's screen-resolution algorithm.
This is also the default for `WAV:MEAS?`. Set both indices to match the
desired view. `WAV:MEAS? REC` computes across the entire record. The
selected channel is `WAV:SOUR`. Both modes use the session's leased frame.
Use `WAV:SNAP` before a standalone measurement query to request a new
acquisition in RUN.

The reply contains these comma-separated fields in order.

```text
frequency_Hz,peak_to_peak_V,rms_V,period_s,mean_V,min_V,max_V,ac_rms_V,duty_pct,
rising_edges,reserved,counter_Hz,amplitude_V,top_V,bottom_V,clipped,frequency_source
```

Unavailable numeric values, including the reserved field, are `NAN`.
`clipped` is 0 or 1. `frequency_source` is `NONE`, `EDGE`, `SPEC`, `CNT` or `CNT?`.
`counter_Hz` is the latest settled hardware counter value.

`CNT` and `CNT?` appear only with **Analyze → Measurements → Short window f/T** set to
**From the counter**. With it, a measurement window that holds fewer than four periods of the
settled count takes `frequency_Hz` and `period_s` from that count, when the record has no
frequency of its own. The count must be of the record's moment: it may end up to 3 s before the
record and must not begin more than 0.5 s after it, so a held record of an earlier moment stays
`NAN`. `CNT?` marks a count that is not Clean (Filtered or Unverified) or that ended more than
0.5 s before the record. `duty_pct` never comes from the count. With the setting Off, the reply
never contains `CNT`.

## Multimeter voltage warning

| Command | Units and choices |
| --- | --- |
| `SYST:DMM:CONT[?] WARNING` | `0` Off, `1` On |
| `SYST:DMM:CONT[?] WARNDC` | DC threshold in V, 10 to 250 |
| `SYST:DMM:CONT[?] WARNAC` | AC threshold in V, 10 to 250 |
| `SYST:DMM:CONT[?] WARNCOLOR` | `0` Default, then the 16 named colors (`SYST:DMM:CONT:OPT? WARNCOLOR`) |

These set the same values as **Measurement → Voltage warning**. The warning is enabled by
default at 60 V DC and 30 V AC. In V DC or V AC, the yellow triangle appears when the magnitude
reaches the threshold and clears below 95% of that threshold. OpenOSC HOLD and REL still use
the live, absolute reading for the warning. An overload or the meter's own HOLD also shows the
triangle in V and mV, as does the meter's own REL in V. A blank reading in the same function or
a stale link retains the previous warning. The triangle keeps its colors in every theme. **Reading
color** also changes the digits and their unit while the warning is active. **Default** uses the
colors from the current appearance.

The warning depends on the selected measurement function and data reported by the meter. Use a
suitable measurement procedure to verify the absence of voltage.

## Multimeter temperature

| Command | Units and choices |
| --- | --- |
| `SYST:DMM:TEMP:TYPE[?]` | Thermocouple type: `B`, `E`, `J`, `K`, `N`, `R`, `S` or `T` |
| `SYST:DMM:TEMP:CJUN[?]` | Manual cold junction in °C, -50 to 100 in steps of 0.1, or `NONE` |
| `SYST:DMM:TEMP:UNIT[?]` | `C` or `F` on the screen; readings over SCPI are always in °C |

These set the same values as **Measurement → Thermocouple type**, **Manual
junction** and **Temp units** in the multimeter menu; a `CJUN` value or
`NONE` also sets **Junction source** to Manual. The type selects the curve
the temperature reading uses, so a client reading temperature should query
it. `CJUN` accepts the whole -50 to 100 range for every type. A junction
outside the window of the selected type (type K -270 to 1372 °C, so any
`CJUN` value; type B 0 to 100 °C; the others -40 to 100 °C) gives no
temperature until it is back inside: `MEAS?`, `READ?` and `FETC?` reply `NAN`
and the error queue reports `-230`. Without a manual junction, `CJUN?` replies `NAN`
and the error queue reports `-230`.

The measuring junction has its own range. Type B covers approximately 250 to 1820 °C,
and the type N and T curves start at approximately -250 °C. Inputs beyond the fitted
voltage range report overload. Firmware releases with only type K use the K curve
when loading a settings file from a newer release.

## Files

`MMEM:CAT? "FOLDER"[,start]` returns `total,count` followed by `count`
pairs of `"filename",size_in_bytes`. Start at offset 0. Add the page's
count to the offset for the next page. If a name is too large for a reply,
the page returns zero entries and queues `-223`. Advance the offset by
one to skip that entry.

`MMEM:DATA? "FOLDER/FILENAME"` returns a definite-length binary block
ending in LF. The block length is the file length in bytes.
`MMEM:DEL "FOLDER/FILENAME"` deletes a file. Read `SYST:ERR?` after a
delete to check whether it succeeded.

Supported folders are `SCREENSHOTS`, `LOGS`, `CAPTURES`, `DECODE` and
`FRA` under `/openosc`. Files still being written are hidden until the
writer commits them. File transfers hold a reader until the transfer ends
or is canceled. Deletion while a file is in use returns `-221`.

Compressed waveform exports use `CAPnnnnn.CSV.GZ` and `CAPnnnnn.RAW.GZ`. Take the filename
from `MMEM:CAT? "CAPTURES"` and download the gzip bytes with `MMEM:DATA?`. Decompress them on
the host to recover the original CSV or RAW file. Save waveforms from the instrument's
**Analyze** menu in either gzip format. Plain `CAPnnnnn.CSV` and `CAPnnnnn.RAW` files from
earlier firmware stay listed and downloadable.

While **Settings → Files & USB → Waveforms** is open on the instrument, including its delete
confirmation and **Clear waveforms**, `MMEM:DEL` of a `CAPTURES` file returns `-221`. While
**Clear waveforms** runs, `MMEM:DATA?` of a waveform file also returns `-221`.

The instrument saves screenshots as PNG. Use the filename from
`MMEM:CAT? "SCREENSHOTS"` to download a stored PNG or an earlier BMP.
`DISP:DATA?` and `HCOP:DATA?` return the live screen as a 320×240 BMP.

### Firmware updates over USB

The firmware upload and install commands are available over USBTMC and USB CDC. Wi-Fi and Bluetooth
SCPI sessions receive `-203` for these operations.

`MMEM:UPL:DATA "FILENAME",offset,#<block>` writes a block of 1–512
bytes to `/openosc/UPDATE/FILENAME.TMP`. The updater reserves `FILENAME.TMP` and `FILENAME.OLD`
beside each image. Use a plain `.OSC` or `.BIN` name of up to 47 characters. An invalid name
returns `-257`. A longer block returns `-223`, and a
malformed or interrupted one `-161`, as for `SOUR:ARB:DATA` (see
[Limits and errors](AWG.md#limits-and-errors)). Offset 0 starts the upload and
replaces an old `.TMP`. Every other offset must equal the bytes written so
far, or the upload is canceled with `-222`. While another session's upload
is open, offset 0 returns `-221`. A block that finds both file transfer
buffers busy returns `-200`. `MMEM:UPL:END?` closes the file and checks it
as Recovery does before flashing (extension `.OSC` or `.BIN`, header, board,
size, vectors, firmware CRC and CRCs of any bundled resources). A valid image replaces
`FILENAME`, and the reply is `bytes,crc32` for the data received, with the
CRC-32 in decimal. Anything else returns `-230`, removes the `.TMP` and
keeps the old `FILENAME`. If the replacement itself fails (`-200`), the old
`FILENAME` is restored, or kept as `FILENAME.OLD` if restoration fails. While a file
reader is active, `MMEM:UPL:END?` returns `-221` and leaves the upload open.
Retry once the reader finishes. An upload is canceled when its
session ends or the device shuts down.

Probe `SYST:REC:INST?` before sending the first block. It returns two comma-separated
flags. The first indicates a USB session, and the second indicates that the installed Recovery supports
automatic installation. Both must be `1` for an automatic update. Firmware without these commands
answers `NAN`.
`SYST:REC:INST "FILENAME"` verifies the staged file and restarts into Recovery, which installs
`/openosc/UPDATE/FILENAME` and starts the new firmware without a key press. The command
returns `-221` if the installed Recovery lacks support or the instrument is busy, `-256` if the
file is missing and `-230` if it is not a valid image for this model. If the installation fails,
Recovery shows the reason and keeps the previously installed firmware unless the failure happened
after erasing it. `SYST:REC` still opens the Recovery menu.

## Serial decoder results

Select **UART (TTL)**, **RS-232**, **RS-485** or **DMX512** on the instrument under
**Analyze → Decoder** or with `DEC:PROT`. [Protocol decoder setup](#protocol-decoder-setup)

`DEC:PROT?` and `DEC:RES?` report `UART`, `RS232`, `RS485` or `DMX512` for these protocols.
The CSV returned by `DEC:DATA?` uses the protocol names `uart`, `rs232`,
`rs485` and `dmx512`. The first three use the UART event kinds `uart_data`,
`uart_break` and `uart_fragment`. DMX512 uses `dmx_packet`, `dmx_break` and
`dmx_fragment` in a v3 file with four more columns; see
[DECODER_RS485_DMX512.md](DECODER_RS485_DMX512.md).

1-Wire reports `ONEWIRE`, the CSV
protocol name `onewire` and the event kinds `onewire_transaction` and
`onewire_fragment`: the ROM command is in `id_hex`, a ROM code's CRC in the
`crc_*` columns and the presence pulse in `ack`. After Search ROM (`F0`) or
Alarm Search (`EC`), the data bytes pack the raw search triplets, LSB first.

Modbus RTU reports `MODBUS`, the
CSV protocol name `modbus` and the event kinds `modbus_frame` and
`modbus_fragment`: the address is in `id_hex`, the function code and its data
in `data_hex` and the CRC-16 in the `crc_*` columns.

WS2812 reports `WS2812`, the CSV
protocol name `ws2812` and the event kinds `ws2812_led` and `ws2812_fragment`:
the LED number is in `id_hex` (hexadecimal) and green, red and blue in `data_hex`.
The decoder uses the original WS2812B timings and starts a new cycle at a
50 µs low pulse. On WS2812B-V5 strips, a low pulse between 50 and 280 µs
can restart the decoder's LED count while the strip is still shifting data.
Use at least 20 MS/s to distinguish valid high pulses at any sampling phase.

The IR remote decoder reports `IR`,
the CSV protocol name `ir` and the event kinds `ir_nec_frame`, `ir_nec_repeat`,
`ir_rc5_frame`, `ir_rc6_frame` and `ir_fragment`. The full NEC address is in `id_hex`, its width is in `id_bits`,
and the four bytes as sent are in `data_hex`. An RC-5 frame has its address in
`id_hex` and its address and command in `data_hex`, and so has an RC-6 frame of mode 0.
An RC-6 frame of another mode stores its data as bytes in `data_hex` and its
bit count in the seven low bits of `aux_hex`. The RC-6 Detail view shows the
toggle from the frame header. Microsoft MCE remotes put their toggle in the
data instead.
Capture the idle-high output of an IR receiver module at 10 kS/s or more; RC-6 has the
shortest bursts (444 us) and is read more reliably at 20 kS/s or more.

MDIO reports `MDIO`, the CSV
protocol name `mdio` and the event kinds `mdio_frame` and `mdio_fragment`: the PHY
address is in `id_hex`, read or write in `rw`, the data word in `data_hex`, and for a
read `ack` or `no_response` in `ack`. `DEC:UART:SOUR` chooses MDC's channel.
MDIO uses the other channel. Frames carry `?` until the decoder sees a full
32-bit preamble. Clause 45 fields are displayed by position.

The single-ended serial and motor-signal decoders report these CSV events.

| Protocol | Event kinds | Frame fields |
| --- | --- | --- |
| MAVLink v1/v2 | `mavlink_frame`, `mavlink_fragment` | Message ID in `id_hex`, payload bytes in `data_hex`. The CRC is checked for messages with a known CRC seed. |
| SBUS | `sbus_frame`, `sbus_fragment` | Up to 16 channel values in `data_hex`, each written as four hexadecimal digits. |
| CRSF | `crsf_frame`, `crsf_fragment` | Frame type in `id_hex`, payload bytes in `data_hex`, CRC-8 result in `crc_state`. |
| DShot | `dshot_frame`, `dshot_fragment`, `dshot_telemetry` | The 11-bit command value or 12-bit telemetry value in `id_hex`. |
| USB PD | `usb_pd_message`, `usb_pd_reset`, `usb_pd_fragment` | A message: the ordered set (0 SOP, 1 SOP', 2 SOP'', 3 SOP'_Debug, 4 SOP''_Debug) followed by the 16-bit message header in `id_hex` (19 bits); the bytes before the CRC in `data_hex` (more than 255: the rest in a `CONT` row of the same group, which also holds the CRC); CRC-32 in `crc_received`, `crc_calculated` and `crc_state`. A reset: 1 (Hard Reset) or 2 (Cable Reset) in `id_hex`. |

MAVLink uses the shared UART baud rate and polarity with fixed 8N1 framing.
CRSF uses 420 kbaud, fixed 8N1 framing and the shared UART polarity.
SBUS uses 100 kbaud and 8E2. Use `DEC:SBUS:POL` to choose the signal's idle level.
DShot detects the bit rate from the capture. Select bidirectional mode to
decode the ESC's telemetry replies.

USB PD reads the BMC signal on one CC wire (CC1 or CC2, whichever carries the
messages). Set that channel's threshold to about 0.55 V: the transmitter drives
between 0 V and about 1.1 V. Between messages CC rests at the level its pull-up and
pull-down give it: about 0.4 V with a Default USB Rp (below the threshold), about
0.9 V or 1.7 V with a 1.5 A or 3.0 A Rp (above it). Either is fine: the decoder
does not depend on the signal's polarity, and it ignores the edge where the
transmitter lets CC return to that level. It follows the bit rate within the
specification's 270 to 330 kbit/s, recognises SOP, SOP', SOP'', the two debug
ordered sets, Hard Reset and Cable Reset (three of four K-codes suffice), and
tolerates a preamble bit received wrong. The table names each message and shows
the power offers of Source, Sink and EPR Capabilities and the offer a Request or
EPR_Request selects (`?` when those capabilities are not in the capture, or came
before a Hard Reset). Use at least 3 MS/s; fewer than ten points a bit set
`FS_LOW`, and below 1.2 MS/s nothing is decoded.

A `DEC:RES?` status of `ac_coupled` means a required DC-coupled input for RS-485,
DMX512 or Modbus RTU is AC coupled.

## Protocol decoder setup

The `DEC` commands set up the protocol decoder on the ZT703S and ZT706S. They
change the same settings as **Analyze → Decoder**, and the instrument saves them
in the same way. An open decoder menu shows the new values at once. If a value
was being edited on the instrument at that moment, the edit is discarded.

**Switching the decoder on and off**

| Command | Result |
| --- | --- |
| `DEC:PROT <name>` | Select a protocol and switch the decoder on. The names are `UART`, `I2C`, `SPI`, `LIN`, `CAN`, `CANFD`, `RS232`, `RS485`, `DMX512`, `ONEWIRE`, `MODBUS`, `WS2812`, `IR`, `MDIO`, `MAVLINK`, `SBUS`, `CRSF`, `DSHOT`, `USBPD`. |
| `DEC:PROT OFF` | Switch the decoder off. The protocol and all of its settings are kept. |
| `DEC:STAT ON\|OFF` | Switch the decoder on with the protocol it last used, or off. `1` and `0` also work. |
| `DEC:STAT?` | `1` while the decoder is on, `0` while it is off. |
| `DEC:PROT?` | The protocol name while the decoder is on, `OFF` while it is off. |

- `CANFD` selects the CAN decoder, which reads Classical CAN and CAN FD frames.
  `DEC:PROT?` then answers `CAN`.
- When no protocol has ever been selected, `DEC:STAT ON` is refused with error
  -221. Select a protocol with `DEC:PROT` first.
- The decoder starts off, with no protocol selected.

**Decoder settings**

Every setting can be changed at any time, also while the decoder is off. Each
protocol keeps its own settings, and some settings are shared between protocols,
as on the instrument. A query answers with the value in the units shown. Names
and keywords are case-insensitive, in their short or long form.

| Command | Range | Default | Used by |
| --- | --- | --- | --- |
| `DEC:UART:BAUD <n>` | 50 to 20000000 baud | 115200 | UART, RS-232, RS-485, Modbus RTU, MAVLink |
| `DEC:UART:BITS <n>` | 5 to 9 data bits | 8 | UART, RS-232, RS-485 |
| `DEC:UART:PAR NONE\|EVEN\|ODD\|MARK\|SPAC` | | `NONE` | UART, RS-232, RS-485, Modbus RTU |
| `DEC:UART:STOP 1\|1.5\|2` | stop bits | `1` | UART, RS-232, RS-485, Modbus RTU |
| `DEC:UART:BITO LSBF\|MSBF` | bit order | `LSBF` | UART, RS-232, RS-485 |
| `DEC:UART:POL NORM\|INV` | idle high, idle low | `NORM` | UART, MAVLink, CRSF |
| `DEC:UART:SOUR CHAN1\|CHAN2` | shared single-ended input channel | `CHAN1` | UART, RS-232, LIN, 1-Wire, WS2812, IR remote (NEC, RC-5, RC-6), RS-485, DMX512 and Modbus RTU receiver mode; MDIO (MDC channel); MAVLink, SBUS, CRSF, DShot, USB PD (CC) |
| `DEC:SBUS:POL NORM\|INV` | idle high, idle low | `INV` | SBUS |
| `DEC:DSHOT:MODE NORM\|BID` | unidirectional, bidirectional | `NORM` | DShot |
| `DEC:RS232:THR <V>` | −25 to 25 V | 0 V | RS-232 |
| `DEC:RS485:SOUR DIFF\|CHAN1\|CHAN2` | CH1 − CH2, or a receiver's RO output on one channel | `DIFF` | RS-485, DMX512, Modbus RTU |
| `DEC:RS485:POL NORM\|INV` | idle high, idle low | `NORM` | RS-485, DMX512, Modbus RTU |
| `DEC:RS485:THR <V>` | −400 to 400 V on CH1 − CH2 | 0 V | RS-485, DMX512, Modbus RTU |
| `DEC:I2C:SDA CHAN1\|CHAN2` | SDA channel, with SCL on the other channel | `CHAN1` | I2C |
| `DEC:SPI:SCLK CHAN1\|CHAN2` | clock channel, with data on the other channel | `CHAN2` | SPI |
| `DEC:SPI:MODE <n>` | 0 to 3 | 0 | SPI |
| `DEC:SPI:BITS <n>` | 4 to 16 bits a word | 8 | SPI |
| `DEC:SPI:BITO LSBF\|MSBF` | bit order | `MSBF` | SPI |
| `DEC:SPI:WORD PAUS\|MAN` | a word starts after a pause, or at a set point | `PAUS` | SPI |
| `DEC:SPI:PAUS <s>` | 1 ns to 100 ms | 10 µs | SPI, `PAUS` mode |
| `DEC:SPI:POIN <n>` | 0 to 2147483647, the record point of the first word | 0 | SPI, `MAN` mode |
| `DEC:LIN:BAUD <n>` | 50 to 20000000 baud | 19200 | LIN |
| `DEC:LIN:CHEC CLAS\|ENH` | checksum | `ENH` | LIN |
| `DEC:LIN:SOUR CHAN1\|CHAN2` | input channel, the same setting as `DEC:UART:SOUR` | `CHAN1` | LIN |
| `DEC:LIN:LENG <id>,<bytes>` | ID 0 to 63, 0 to 8 data bytes, 0 for unknown | 8 for IDs 60 and 61, else 0 | LIN |
| `DEC:LIN:LENG? <id>` | the data bytes of that ID | | LIN |
| `DEC:CAN:SOUR CHAN1\|CHAN2\|DIFF` | a transceiver's RXD on one channel, or CANH CH1 − CANL CH2 | `CHAN1` | CAN |
| `DEC:CAN:BITR <n>` | 5000 to 1000000 bit/s, nominal rate | 500000 | CAN |
| `DEC:CAN:SAMP <%>` | 10 to 90 % in 0.1 % steps | 75.0 | CAN |
| `DEC:CAN:FD:BITR <n>` | the nominal rate to 10000000 bit/s, CAN FD data phase | 2000000 | CAN |
| `DEC:CAN:FD:SAMP <%>` | 10 to 90 % in 0.1 % steps | 75.0 | CAN |
| `DEC:CAN:THR <V>` | −400 to 400 V on CANH − CANL | 0.7 V | CAN, `DIFF` source |
| `DEC:THR:CHAN1 <V>`, `DEC:THR:CHAN2 <V>` | −400 to 400 V at the probe tip | 1.65 V | Single-ended lines of every protocol except RS-232 |
| `DEC:HYST:MODE AUTO\|MAN` | Auto uses the signal swing in each record | `AUTO` | All protocols |
| `DEC:HYST <V>` | 0 to 100 V, total width of the band around the threshold | 0.2 V | `MAN` mode |

- Whole numbers accept the `K`, `M` and `G` suffixes, for example `DEC:UART:BAUD 38.4K`.
  Voltages accept `V`, `MV` and `UV`, times `S`, `MS`, `US` and `NS`, and
  percentages `%`.
- Voltages are set to 1 mV, times to 1 ns and sample points to 0.1 %. A value
  between two steps is refused.
- Queries answer with keywords in short form, for example `NORM` or `CHAN2`.
  Voltages are in volts with three decimals, times in seconds with nine
  decimals, sample points with one decimal and stop bits as `1`, `1.5` or `2`.
- DMX512 is fixed at 250 kbaud, 8 data bits, no parity and 2 stop bits. Its
  source, polarity and differential threshold use the `DEC:RS485` commands.
- RS-422 is decoded with `RS485`, one direction of the link at a time.
- RS-232 always decodes with inverted polarity, as the standard defines it.
- The menu's view, update mode and minimum pulse are not part of these commands.

**Errors**

A refused command changes nothing, and the error goes to the error queue.

| Error | Cause |
| --- | --- |
| -104 | The number is malformed or has an unsupported unit. |
| -108 | A query was sent with a value. Only `DEC:LIN:LENG?` takes one. |
| -109 | The value is missing. |
| -113 | The command is unknown. |
| -221 | Each value is in range but the combination is not, such as a CAN FD data rate below the nominal rate. Also `DEC:STAT ON` with no protocol selected. |
| -222 | The value is outside its range or between two steps. |
| -224 | The keyword is unknown. |

For CAN, the CAN FD data rate can never be below the nominal rate. To raise both
rates, set `DEC:CAN:FD:BITR` first. To lower both, set `DEC:CAN:BITR` first.

**Results after a change**

A change to the active settings hash drops the previous result. On a held
record, the same record is decoded with the new settings. Until the new result
is ready, `DEC:RES?` and `DEC:DATA?` answer `NAN` with error -230. `DEC:RES?`
reports the hash used to decode the record.

An export already in progress keeps its original result and settings during
framing changes. Turning the decoder off cancels active exports. An in-progress
`DEC:DATA?` completes the announced block length with zero bytes and queues -230.

RS-422 deck control at 38400 baud, 8 data bits, odd parity and 1 stop bit

```text
DEC:PROT RS485
DEC:RS485:SOUR DIFF;POL NORM;THR 0
DEC:UART:BAUD 38400;BITS 8;PAR ODD;STOP 1
DEC:RES?
```

## Arbitrary waveform

`SOUR:ARB:DATA` loads codes from 0 to 4095 as a binary block of little-endian int16 values: 2 to 1024 on the ZT703S, 20 to 255 on the ZT706S. `SOUR:ARB:DATA?` reads them back as loaded. On the ZT706S, commands that send a frame to the generator module complete when the module confirms it. [Arbitrary waveform generator](AWG.md) lists the commands, limits and errors.

## Idle settings

| Command | Units and choices |
| --- | --- |
| `SYST:POW:TIM[?]` | Minutes, 0 (off), 15, 30 or 60 |
| `SYST:DISP:TIM[?]` | Seconds, 0 (off), 30, 60 or 120 |
| `SYST:DISP:DIM[?]` | Percent of full brightness, 0, 5, 10, 15, 20 or 25 |

These set the same values as the local settings menu. A USB host keeps
idle dimming and automatic power-off suspended.
