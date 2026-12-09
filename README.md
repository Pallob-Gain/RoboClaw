# roboclaw

A Node.js library for BasicMicro RoboClaw motor controllers. It talks the RoboClaw *packet serial* protocol over a USB or UART serial port, or over a TCP-to-serial bridge (for example a USR-M0 module).

- Read encoders, speeds, currents, duty cycles, voltages, temperatures, status flags, PID settings and the firmware version.
- Drive motors by duty cycle, speed, speed with acceleration, distance or position.
- Every request goes through one queue: replies are checked with the CRC, late replies to earlier requests are skipped, failed requests are retried, and stop commands go to the front.
- `ExactMotorDriver` binds one controller address, so you don't repeat it on every call, and can keep a motor running only while your program is alive.

This is an independent library; it is not made by BasicMicro. The RoboClaw datasheet and user manual are in [`info/`](info/).

## Contents

- [Install](#install)
- [Quick start](#quick-start)
- [Connecting](#connecting)
- [One controller: ExactMotorDriver](#one-controller-exactmotordriver)
- [API reference](#api-reference)
- [How requests are sent](#how-requests-are-sent)
- [Errors and troubleshooting](#errors-and-troubleshooting)
- [Firmware notes](#firmware-notes)
- [Control page and examples](#control-page-and-examples)
- [Development](#development)

## Install

```sh
npm install roboclaw
```

Node.js 18 or newer. The controller must be in **packet serial** mode, and you need its address (128–135) and, for UART, its baud rate. Both are set in BasicMicro Motion Studio.

## Quick start

```js
const { uartSerialDevice, roboClaw, ExactMotorDriver } = require('roboclaw');

const port = new uartSerialDevice('COM3', 38400); // serial port and the baud rate set on the controller
const roboclaw = new roboClaw(port);
const motor = new ExactMotorDriver(roboclaw);
motor.setAddress(128); // packet serial address, 128..135

async function main() {
    await roboclaw.open();

    console.log(await motor.readVersion()); // eg. "USB Roboclaw 2x30A v4.4.8"
    console.log('Battery:', await motor.readMainBatteryVoltage(), 'V');

    await motor.speedAccelM1(1000, 500); // M1 to 1000 counts/s, accelerating at 500 counts/s per second
    await new Promise((resolve) => setTimeout(resolve, 3000));
    console.log('Encoders:', await motor.readEncoders());

    await motor.stopM1();
    roboclaw.close();
}

main().catch((err) => console.error('RoboClaw:', err));
```

Speeds are in encoder counts per second (QPPS), accelerations in counts per second per second, and positions and distances in encoder counts. Commands that use them need encoders and tuned PID settings.

## Connecting

The library talks to the controller through a *transport*. Pick one of the two built-in transports, or write your own.

### USB or UART serial port

```js
const { uartSerialDevice } = require('roboclaw');

const port = new uartSerialDevice('/dev/ttyACM0', 38400, { timeout: 3000 });
```

- `path`: the serial port (`COM3` on Windows, `/dev/ttyACM0` or `/dev/ttyUSB0` on Linux).
- `baudRate`: must match the controller's packet serial baud rate.
- `options.timeout`: how long to wait for the port to open, in ms (default 3000).

`port.getList()` resolves to the serial ports on the machine.

### TCP-to-serial bridge

```js
const { tcpSerialDevice } = require('roboclaw');

const bridge = new tcpSerialDevice('192.168.0.30', 20129, { timeout: 3000, keepAliveDelay: 1000 });
```

- `ip`, `port`: the bridge's address and TCP port. The bridge must pass bytes through unchanged, at the controller's baud rate.
- `options.timeout`: how long to wait for the TCP connection, in ms (default 3000).
- `options.keepAliveDelay`: TCP keep-alive delay, in ms (default 1000), so a bridge that loses power is noticed.

Connect only one program to the bridge at a time. A USR-M0 sends each reply to the client that sent data last, so a second client (for example Motion Studio through a virtual COM port) takes replies meant for the first.

### Your own transport

Any link works if you give `serialSystem` three functions and pass it the bytes you receive:

```js
const net = require('net');
const { serialSystem, roboClaw } = require('roboclaw');

const link = new serialSystem();
const socket = new net.Socket();

link.onOpen(() => new Promise((resolve, reject) => {
    socket.once('error', reject);
    socket.connect(20129, '192.168.0.30', () => resolve(true));
    socket.on('data', (data) => link.dataUpdate(data)); // hand every received chunk to the library
    socket.on('error', (err) => link.error(err));
    socket.on('close', () => link.close());
}));
link.onWrite((data, done) => socket.write(data, (err) => done(err || null)));
link.onClose(() => socket.destroy());

const roboclaw = new roboClaw(link);
```

### Opening and events

```js
const roboclaw = new roboClaw(transport, false); // true prints every packet (very verbose)

roboclaw.onConnect(async () => { /* runs inside open(); open() waits for it */ });
roboclaw.onClose(() => { /* link closed; queued requests were rejected */ });
roboclaw.onError((err) => { /* transport error */ });

await roboclaw.open();
roboclaw.isConnected(); // true
roboclaw.close();
```

`onConnect` is a good place to send settings, because they are lost when the controller powers off (see [Settings](#settings)).

## One controller: ExactMotorDriver

`ExactMotorDriver` wraps a `roboClaw` and fixes the address, so the methods take the same arguments without the first one:

```js
const motor = new ExactMotorDriver(roboclaw);
motor.setAddress(128);

await motor.readEncM1();           // same as roboclaw.readEncM1(128)
await motor.setM1Speed(1500);      // same as roboclaw.setM1Speed(128, 1500)
```

For several controllers on one link, create one `ExactMotorDriver` per address on the same `roboClaw`. The wrapper methods always return a promise, so errors arrive as rejections.

### Keep running only while the program is alive

```js
await motor.setM1SpeedAccelAuto(1000, 500);      // speed (counts/s), accel, refresh timeout in ms (default 5000)
await motor.setM2SpeedAccelAuto(-800, 500, 3000);
```

These commands run the motor for a limited distance and send the command again every `timeout / 2` ms. If your program stops, or the refreshes fail for `timeout` ms, the motor stops on its own once the last distance runs out (a few seconds). Any other drive command for that channel on the same `ExactMotorDriver`, such as `stopM1()` or `setM1Speed()`, cancels the auto action. A speed of 0 stops the motor. If a stop comes before the first auto command was sent, that command is cancelled and the `setM1SpeedAccelAuto()` promise rejects with `Task got cancelled`.

You can also let the controller stop the motors itself when the serial link goes quiet: `setSerialTimeout(ms)`.

## API reference

The methods below are on `roboClaw` and take the controller address first, for example `roboclaw.readEncM1(128)`. On `ExactMotorDriver`, leave the address out.

### Reading

| Method | Returns | Command |
|---|---|---|
| `readVersion()` | Firmware version string, eg. `"USB Roboclaw 2x30A v4.4.8"` | 21 |
| `readEncM1(details)`, `readEncM2(details)` | Encoder count; with `details = true`, `[count, statusByte]` | 16, 17 |
| `readEncoders()` | `[m1Count, m2Count]` in one request | 78 |
| `readSpeedM1(details)`, `readSpeedM2(details)` | Speed in counts/s, negative when reversing; with `details = true`, `[speed, direction]` (0 forward, 1 backward) | 18, 19 |
| `readCurrents()` | `[m1Amps, m2Amps]`, numbers, without sign | 49 |
| `readPWMs()` | `[m1Percent, m2Percent]`: duty cycle being applied, -100..100 | 48 |
| `readMainBatteryVoltage()` | Volts, as a string with 2 decimals, eg. `"24.10"` | 24 |
| `readLogicBatteryVoltage()` | Volts on LB+/LB−, as a string with 2 decimals | 25 |
| `readTemp()`, `readTemp2()` | °C, as a string with 2 decimals. Sensor 2 is only on some models | 82, 83 |
| `readDriverStatus(details)` | 32-bit status word; with `details = true`, the decoded flags (see [Status](#status)) | 90 |
| `readBufferLengths()` | `[m1, m2]`: 128 = buffer empty, 0 = last command running, n = n commands waiting | 47 |
| `readSerialTimeout()` | Serial timeout in ms (0 = off) | 15 |
| `getM1MaxCurrent()`, `getM2MaxCurrent()` | Current limit in amps, as a string | 135, 136 |
| `getM1MinCurrent()`, `getM2MinCurrent()` | Minimum current in amps, as a string | 135, 136 |
| `readM1VelocityPID()`, `readM2VelocityPID()` | `{ kp, ki, kd, qpps }` | 55, 56 |
| `readM1PositionPID()`, `readM2PositionPID()` | `{ kp, ki, kd, kiMax, deadzone, min, max }` | 63, 64 |

The PID reads return the same shape the PID setters take, so you can compare what you sent with what the controller holds.

### Driving

Every drive command resolves to `true` when the controller acknowledges it.

| Method | What it does | Command |
|---|---|---|
| `forwardM1(percent)`, `backwardM1(percent)`, `forwardM2(percent)`, `backwardM2(percent)` | Open loop, 0..100 %. `forwardM1(0)` stops M1 | 0, 1, 4, 5 |
| `setM1DutyCycle(percent)`, `setM2DutyCycle(percent)` | Open loop, -100..100 % (negative = reverse) | 32, 33 |
| `setM1Speed(speed)`, `setM2Speed(speed)` | Closed-loop speed in counts/s, signed | 35, 36 |
| `speedAccelM1(speed, accel = 5000)`, `speedAccelM2(...)` | Ramp to `speed` at `accel` counts/s per second | 38, 39 |
| `setM1SpeedDistance(speed = 12000, distance = 12000, instant = true)`, `setM2SpeedDistance(...)` | Run at `speed` for `distance` counts, then stop | 41, 42 |
| `setM1SpeedDistanceAccel(speed = 1000, distance = 12000, accel = 500, instant = true)`, `setM2SpeedDistanceAccel(...)` | Same, with a ramp | 44, 45 |
| `setM1SpeedTimeout(speed, timeoutMs = 2000, instant = true)`, `setM2SpeedTimeout(...)` | Runs for about `timeoutMs`: the distance is speed × time | 41, 42 |
| `setM1SpeedAccelTimeout(speed, accel = 500, timeoutMs = 3000, instant = true)`, `setM2SpeedAccelTimeout(...)` | Ramps up, then runs for about `timeoutMs` (at least 2 s at full speed) | 44, 45 |
| `setM1Position(position, { accel, speed, decel, instant })`, `setM2Position(...)` | Move to an encoder position. `accel`, `speed` and `decel` default to 12000 | 65, 66 |
| `stopM1()`, `stopM2()` | Speed 0, sent ahead of queued requests; cancels the unsent drive commands for that motor (and mixed-mode ones), which reject with `Task got cancelled`, so drive calls you don't await need a `.catch` | 35, 36 |
| `stopBothMotors()` | Cancels every queued request, then stops both motors, ahead of anything else | 0, 4 |
| `setEncM1(count)`, `setEncM2(count)` | Set an encoder counter | 22, 23 |
| `resetEncoders()` | Set both encoder counters to 0 | 20 |

`instant = true` replaces whatever the channel is doing. `instant = false` adds the move to the channel's buffer, to run after the moves already there; see `readBufferLengths()`.

Values are checked before they are sent: `NaN` throws a `TypeError` and a number too large for the command throws a `RangeError`, instead of reaching the motor. Percentages are limited to their range.

### Settings

| Method | What it sets | Command |
|---|---|---|
| `setM1VelocityPID({ kp, ki, kd, qpps })`, `setM2VelocityPID(...)` | Velocity PID gains and the motor's top speed in counts/s | 28, 29 |
| `setM1PositionPID({ kp, ki, kd, kiMax, deadzone, min, max })`, `setM2PositionPID(...)` | Position PID gains, integral limit, deadzone, and the position range | 61, 62 |
| `setM1MaxCurrent(amps)`, `setM2MaxCurrent(amps)` | Current limit | 133, 134 |
| `setSerialTimeout(ms)` | Stop both motors if no serial byte arrives for `ms` (100 ms steps, 0 = off, at most 25 500) | 14 |
| `setPinModes(s3, s4, s5)` | Functions of the S3, S4 and S5 pins (see [Pin modes](#pin-modes)) | 74 |

Pass every key of the PID objects: missing keys fall back to fixed default gains. `min` and `max` are the travel range for position moves, not error limits.

These settings take effect immediately but are not saved to the controller's EEPROM, so they are lost at power-off. Save them with **Write Settings** in Motion Studio, or send them again after every connection, for example in `onConnect`.

```js
roboclaw.onConnect(async () => {
    await motor.setM1VelocityPID({ kp: 11.963, ki: 0.886, kd: 0, qpps: 2600 });
    await motor.setM1PositionPID({ kp: 110, ki: 4, kd: 4000, kiMax: 33, deadzone: 10, min: 0, max: 38880 });
});
```

### Status

`readDriverStatus()` returns the status word as a number. With `true`, it returns the flags that are set:

```js
const { roboClaw, StatusFlags } = require('roboclaw');

const word = await motor.readDriverStatus();          // eg. 524288 (0x00080000)
const flags = await motor.readDriverStatus(true);     // [{ flag: 524288, data: 'Main Battery Low Warning', type: 'warning' }]

if (word & StatusFlags.STATUS_ESTOP_MASK) console.log('E-Stop is active');
roboClaw.getStatus(word);                             // decode a word you already have
```

`type` is `'error'`, `'warning'`, `'info'` (S4/S5 signals) or `'success'` (`'System Normal'`, when no bit is set).

| `StatusFlags` key | Mask | Meaning |
|---|---|---|
| `STATUS_ESTOP_MASK` | `0x00000001` | E-Stop |
| `STATUS_TEMPERATURE_ERROR_MASK` | `0x00000002` | Temperature error |
| `STATUS_TEMPERATURE2_ERROR_MASK` | `0x00000004` | Temperature 2 error |
| `STATUS_MAIN_BATT_HIGH_ERROR_MASK` | `0x00000008` | Main battery high error |
| `STATUS_LOGIC_BATT_HIGH_ERROR_MASK` | `0x00000010` | Logic battery high error |
| `STATUS_LOGIC_BATT_LOW_ERROR_MASK` | `0x00000020` | Logic battery low error |
| `STATUS_M1_DRIVER_FAULT_MASK` | `0x00000040` | M1 driver fault |
| `STATUS_M2_DRIVER_FAULT_MASK` | `0x00000080` | M2 driver fault |
| `STATUS_M1_SPEED_ERROR_MASK` | `0x00000100` | M1 speed error |
| `STATUS_M2_SPEED_ERROR_MASK` | `0x00000200` | M2 speed error |
| `STATUS_M1_POSITION_ERROR_MASK` | `0x00000400` | M1 position error |
| `STATUS_M2_POSITION_ERROR_MASK` | `0x00000800` | M2 position error |
| `STATUS_M1_CURRENT_ERROR_MASK` | `0x00001000` | M1 current error |
| `STATUS_M2_CURRENT_ERROR_MASK` | `0x00002000` | M2 current error |
| `STATUS_M1_OVERCURRENT_MASK` | `0x00010000` | M1 over-current warning |
| `STATUS_M2_OVERCURRENT_MASK` | `0x00020000` | M2 over-current warning |
| `STATUS_MAIN_BATT_HIGH_WARN_MASK` | `0x00040000` | Main battery high warning |
| `STATUS_MAIN_BATT_LOW_WARN_MASK` | `0x00080000` | Main battery low warning |
| `STATUS_TEMPERATURE_WARN_MASK` | `0x00100000` | Temperature warning |
| `STATUS_TEMPERATURE2_WARN_MASK` | `0x00200000` | Temperature 2 warning |
| `STATUS_S4_TRIGGERED_MASK` | `0x00400000` | S4 signal triggered (M1 home) |
| `STATUS_S5_TRIGGERED_MASK` | `0x00800000` | S5 signal triggered (M2 home) |
| `STATUS_SPEED_ERROR_LIMIT_WARN_MASK` | `0x01000000` | Speed error limit warning |
| `STATUS_POSITION_ERROR_LIMIT_WARN_MASK` | `0x02000000` | Position error limit warning |

`STATUS_M1_HOME_MASK` and `STATUS_M2_HOME_MASK` are older names for the S4 and S5 masks.

### Pin modes

```js
const { PinModesFlags } = require('roboclaw');

await motor.setPinModes(PinModesFlags.ESTOP_LATCH, PinModesFlags.HOME_AUTO, PinModesFlags.DEFAULT); // S3, S4, S5
```

`PinModesFlags`: `DEFAULT`, `ESTOP`, `ESTOP_LATCH`, `VCLAMP`, `RS485_EN`, `ENC_TOGGLE`, `BRAKE`, `HOME_AUTO`, `HOME_USER`, `HOME_AUTO_LIMIT_FWD`, `HOME_USER_LIMIT_FWD`, `LIMIT_FWD`, `LIMIT_REV`, `LIMIT_BOTH`. Not every mode is available on every pin; see the user manual. `LIMIT_FWD_AUTO` and `LIMIT_REV_USER` are older names for `HOME_AUTO_LIMIT_FWD` and `HOME_USER_LIMIT_FWD`.

### Other commands

`readData` and `command` send any packet serial command, through the same queue:

```js
// read: address, command, reply length in bytes (without the CRC), options
const modes = await roboclaw.readData(128, 91, 2, { raw: true }); // command 91: encoder modes, as a Buffer

// write: address, command, data bytes, options; resolves to true when acknowledged
await roboclaw.command(128, 35, [0, 0, 0x03, 0xE8]); // command 35: M1 speed 1000
```

| Option | Default | Meaning |
|---|---|---|
| `raw` | `false` | `readData`: resolve to the reply bytes (a `Buffer`) instead of a big-endian number |
| `terminate` | none | `readData`: a byte that ends a reply shorter than `length`, eg. `0` for the version string |
| `timeout` | `roboclaw.reply_timeout` (100) | ms to wait for the reply |
| `retry` | `true` | `false`: try only once |
| `priority` | `false` | `true`: go ahead of queued requests that aren't priority |
| `crc` | `true` | `readData`: check the reply's CRC |
| `send_crc` | writes only | add a CRC to the packet |
| `write_timeout` | `1000` | ms to wait for the transport to accept the bytes |

`roboClaw.crc16(...byteArrays)` computes the packet CRC, and `roboClaw.getCommandName(number)` gives a command's name, eg. `'GETM1ENC'` for 16.

## How requests are sent

- **One at a time.** Requests wait in a queue and go out one by one, so you can call methods from anywhere without the replies mixing.
- **Timeouts.** Each request waits up to `roboclaw.reply_timeout` ms for its reply (default 100; at least 200 for the status). If the reply is late, the request keeps listening while the line settles: at least 15 ms, then until 20 ms pass without a byte, at most 300 ms. A late reply to that same request still completes it, so it isn't sent twice; a late acknowledgement counts only if nothing but replies and acknowledgements came before it. On a link that can take longer than 100 ms to answer, such as a serial bridge over Wi-Fi, raise `reply_timeout`: a reply that arrives after the next request was sent can't be told apart from that request's reply, because the protocol has no sequence numbers.
- **Late replies are dropped.** RoboClaw answers requests in order, so the reply to a request is the last thing it sends. A read takes the frame whose CRC matches its address and command, and skips anything in front of it, such as replies to earlier requests that timed out. When other bytes came first, it waits until the line has been quiet for 20 ms (at most 60 ms) and takes the last such frame. More than 51 unrecognized bytes in front of a reply are noise, and a CRC match behind them is not trusted. A write takes a lone 0xFF at once. With other bytes around it, or for a second after a timeout, it waits until the line has been quiet for 15 ms (30 ms after a timeout) and takes the last 0xFF that isn't part of a complete reply, if that is the last byte received or only replies came before it. A stop's acknowledgement must be the last byte, with only complete replies and acknowledgements in front of it; otherwise the stop is sent again. Bytes that arrive while no reply is expected are dropped: the next request waits until the line has been quiet for 20 ms. It waits at most 300 ms while late replies keep coming, 35 ms if only noise arrives, and 15 ms for a stop or while a stop is queued. The first request after `open()` also waits 30 ms for bytes a serial bridge may still deliver from before the connection.
- **Retries.** A request that fails is tried up to 3 times, with at least 15 ms in between, so the controller can drop a partial packet. Moves added to the buffer (`instant = false`) are tried only once: if just the acknowledgement was lost, a retry would queue the move twice.
- **Stops first.** `stopM1()`, `stopM2()` and `stopBothMotors()` go ahead of queued requests, including one that is still waiting for a quiet line. `stopM1()` and `stopM2()` also cancel the unsent drive commands for that motor, and `stopBothMotors()` cancels every queued request, so nothing drives the motor again after the stop. A stop still waits for the request already on the wire: up to that request's timeout (`reply_timeout`, at least 200 ms for `readDriverStatus()`, or its `timeout` option) + 15 ms. If that request fails, the stop goes before its retry, and a drive command for the stopped motor isn't retried at all.
- **Counting failures.** `roboclaw.failed_attempts` counts every failed try, including ones a retry then fixed, and `roboclaw.last_failed_attempt` holds `{ error, at }` for the latest. `roboclaw.discarded_bytes` counts received bytes that were dropped as late replies or noise, and `roboclaw.late_replies` counts replies that came after the timeout but still completed their request. Counts that keep rising point at noise on the wires, a link that delays replies past the timeout (a serial bridge, Wi-Fi), or a second program on the link.
- **Pausing the queue.** `roboclaw.stop()` rejects every queued request and stops accepting new ones, and `roboclaw.start()` accepts them again. Neither moves or stops a motor.

## Errors and troubleshooting

Failed requests reject with an `Error` or a string, so log `err.message || err`.

| Message | Meaning |
|---|---|
| `GETVERSION is not responding within 100ms (no reply at all: …)` | Nothing came back. Check the address, the baud rate, that the controller is in packet serial mode, and the S1/S2 wiring (your TX to S1, your RX to S2, and a shared ground). |
| `… (reply cut short: N byte(s) arrived)` | Part of a reply arrived. Usually timing or noise; on old firmware, see [Firmware notes](#firmware-notes). |
| `X is not responding within 100ms (only replies to other packets arrived). Received […], which holds late replies to …` | Replies to earlier requests arrived, but none to this one. The link delays replies past the timeout (a serial bridge, Wi-Fi), or a second program shares it. |
| `CRC mismatch for X! Received […], which is a valid reply to Y: a late or misdirected reply.` | The bytes were a reply to a different command: a late reply, or a second program on the same link. |
| `CRC mismatch for X! Received […], which is a reply to X with N data byte(s) instead of M.` | The controller answered with a different reply length than this library expects: check [Firmware notes](#firmware-notes). |
| `CRC mismatch for X! Received […], which is not a valid reply to any command: corrupted or mixed bytes.` | The bytes were damaged: usually electrical noise. Use short or twisted serial wires, kept away from the motor wires. |
| `X is not responding within 100ms (no acknowledgement). Received […]` | A write command got bytes back, but no 0xFF acknowledgement. |
| `Motor driver is not listening.` / `Motor driver is not defined.` | The link isn't open: call `open()` first, or open it again after a close. |
| `Pending task canceled` | The link closed while the request was queued. |
| `Communication has not been established yet.` | The link closed before or while the request waited to be sent. |
| `The link was closed or reopened before X was sent.` | The link closed and opened again while the request waited for a quiet line. It isn't sent on the new link. |
| `Task got cancelled` | `stopBothMotors()` cleared the queue, or `stopM1()` / `stopM2()` removed a queued drive command for that motor. |
| `Driver ID is not defined or motor driver is not placed` | `ExactMotorDriver` was used before `setAddress()`. |

To check a TCP bridge without moving anything, run the read-only probe from a clone of this repository. It asks every address (128–135) for its firmware version and prints what comes back:

```sh
node test/probe.js 192.168.0.30 20129
```

## Firmware notes

- `readDriverStatus()` reads the 4-byte status word of firmware 4.1.34 and newer (user manual rev 5.7). With firmware that sends a shorter status word, the read fails.
- The reads were checked against a USB Roboclaw 2x30A on firmware 4.4.8. On that firmware, commands 135 and 136 report the minimum current equal to the maximum, so `getM1MinCurrent()` and `getM2MinCurrent()` return the current limit.

## Control page and examples

The repository has a browser page that shows everything the controller reports. It isn't part of the npm package, so clone the repository:

```sh
git clone https://github.com/Pallob-Gain/RoboClaw.git
cd RoboClaw
npm install
npm start
```

Then open http://localhost:3021. `npm start` runs [`test/index.js`](test/index.js), which connects through a TCP bridge. Set it up with environment variables:

| Variable | Default | Meaning |
|---|---|---|
| `ROBOCLAW_HOST` | `192.168.0.30` | Bridge IP address |
| `ROBOCLAW_PORT` | `20129` | Bridge TCP port |
| `ROBOCLAW_ADDRESS` | `129` | Controller address |
| `CONTROL_PORT` | `3021` | Port of the web page |

The page shows the link health and failed attempts, the firmware, battery and logic voltages, temperatures, encoders, speeds, currents, duty cycles, buffers, current limits, every status flag, and the PID values sent next to the ones on the controller. Its switch and slider drive M1, at -100..100 % of the velocity `qpps`.

**Before connecting it to a motor:** on every connection, the script sends M1 velocity and position PID values from `motor_settings` in `test/index.js`. Change them to your motor's values first.

Other examples, with the bridge address written in the script:

- `npm run motor-timeout` ([`test/motor-timeout.js`](test/motor-timeout.js)) drives M1 with `setM1SpeedAccelTimeout`, sent again on a timer.
- `npm run motor-timeout-smart` ([`test/motor-timeout-smart.js`](test/motor-timeout-smart.js)) does the same with `setM1SpeedAccelAuto`.

## Development

```sh
npm test
```

The tests run against a simulated controller, so they need no hardware.

## License

ISC © Pallob K. Gain
