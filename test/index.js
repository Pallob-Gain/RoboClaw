const path = require('path')
const express = require('express');
const app = express();
const http = require('http').Server(app);
const io = require('socket.io')(http);
const net = require('net');

const { serialSystem, roboClaw, ExactMotorDriver } = require('../lib/index.js');

const SERVER_PORT = Number(process.env.CONTROL_PORT) || 3021;

const MOTOR_ID = Number(process.env.ROBOCLAW_ADDRESS) || 129;

//true prints every packet; very noisy while the page is polling
const DEBUG_LINK = false;

const serial_system = new serialSystem();

const motor_driver = new roboClaw(serial_system, DEBUG_LINK);

const exact_motor_driver = new ExactMotorDriver(motor_driver);
exact_motor_driver.setAddress(MOTOR_ID);


// Replace with your server details: software used to config: USR-M0 V2.2.6.1.exe
// (or start with ROBOCLAW_HOST / ROBOCLAW_PORT / ROBOCLAW_ADDRESS set)
const motorDriverHost = process.env.ROBOCLAW_HOST || '192.168.0.30'; // Replace with server IP or hostname
const motorDriverPort = Number(process.env.ROBOCLAW_PORT) || 20129; // Replace with the server's port


// Create a new TCP socket
const client = new net.Socket();

serial_system.onOpen(() => {
    return new Promise((accept, reject) => {

        // Connect to the server
        client.connect(motorDriverPort, motorDriverHost, () => {
            accept(true);
        });

        // Listening for data from the server
        client.on('data', (data) => {
            serial_system.dataUpdate(data);
        });

        // Handle connection close
        client.on('close', () => {
            serial_system.close();
        });

        client.on('error', (err) => {
            reject(err);
            serial_system.error(err);
        });

    });
});


serial_system.onWrite((data, cb) => {
    client.write(data, (err) => cb(err || null));
});

serial_system.onClose(() => {
    client.destroy(); //net.Socket has no close()
}); //close serial

let motor_settings = {
    velocity: {
        kp: 11.96301,
        ki: 0.88614,
        kd: 0.0000,
        qpps: 2600 //max speed in qpps
    },
    position: {
        kp: 110.00,
        ki: 4.0000,
        kd: 4000.0000,
        kiMax: 33,
        deadzone: 10,
        min: 0,
        max: 38880,
        accel: 5000,
        decel: 5000,
        speed: 2600
    }
};


/* ---------- everything the page shows (null = not read yet) ---------- */

const blankMotor = () => ({
    encoder: null, speed: null, current: null, duty: null, buffer: null,
    max_current: null, velocity_pid: null, position_pid: null
});

const telemetry = {
    link: {
        host: motorDriverHost, port: motorDriverPort, address: MOTOR_ID,
        bridge: 'connecting', answering: false, last_ok: null, last_error: null, error_count: 0
    },
    controller: { version: null, serial_timeout: null },
    power: { main_battery: null, logic_battery: null, temp1: null, temp2: null },
    status: { raw: null },
    m1: blankMotor(),
    m2: blankMotor(),
    setup: {
        velocity_pid: { sent: motor_settings.velocity, result: 'pending' },
        position_pid: { sent: motor_settings.position, result: 'pending' }
    },
    control: { running: false, percent: 0, last_error: null },
    now: null
};

//every status bit the library knows (user manual rev 5.7), so the page can list all of them
const status_catalog = [];
for (let bit = 0; bit < 32; bit++) {
    const flag = (1 << bit) >>> 0;
    for (const { data, type } of roboClaw.getStatus(flag)) status_catalog.push({ flag, data, type });
}

const errorText = (err) => String(err && err.message ? err.message : err);

const sendTelemetry = (target = io) => {
    telemetry.now = Date.now();
    //attempts that failed, including those a retry then fixed: a rising count points at noise or a second client on the bridge
    telemetry.link.failed_attempts = motor_driver.failed_attempts;
    telemetry.link.last_failed_attempt = motor_driver.last_failed_attempt;
    target.emit('driver-telemetry', telemetry);
};

//log a link problem once, not on every poll
let logged_error = null;

const linkOk = () => {
    if (logged_error) console.log('RoboClaw is answering again');
    logged_error = null;
    telemetry.link.answering = true;
    telemetry.link.last_ok = Date.now();
};

const linkError = (err) => {
    const text = errorText(err);
    if (text != logged_error) console.log('RoboClaw:', text);
    logged_error = text;
    telemetry.link.answering = false;
    telemetry.link.last_error = { text, at: Date.now() };
    telemetry.link.error_count++;
};


/* ---------- polling ---------- */

const POLL_INTERVAL = 100; //ms: encoders, speeds, currents and duty cycles
const SLOW_EVERY = 5; //polls: batteries, temperatures, status and buffers every 500ms

let poll_count = 0;
let poll_busy = false;
let settings_needed = true; //version, limits and PID values: read once, and again on request
let has_temp2 = true; //temperature sensor 2 is only on some models

const readFast = async () => {
    const d = exact_motor_driver;
    const [encoder1, encoder2] = await d.readEncoders();
    const speed1 = await d.readSpeedM1();
    const speed2 = await d.readSpeedM2();
    const [current1, current2] = await d.readCurrents();
    const [duty1, duty2] = await d.readPWMs();

    Object.assign(telemetry.m1, { encoder: encoder1, speed: speed1, current: current1, duty: duty1 });
    Object.assign(telemetry.m2, { encoder: encoder2, speed: speed2, current: current2, duty: duty2 });
};

const readSlow = async () => {
    const d = exact_motor_driver;
    const power = telemetry.power;
    power.main_battery = Number(await d.readMainBatteryVoltage());
    power.logic_battery = Number(await d.readLogicBatteryVoltage());
    power.temp1 = Number(await d.readTemp());
    telemetry.status.raw = await d.readDriverStatus();
    [telemetry.m1.buffer, telemetry.m2.buffer] = await d.readBufferLengths();

    if (has_temp2) {
        try {
            power.temp2 = Number(await d.readTemp2());
        }
        catch (err) {
            has_temp2 = false;
            power.temp2 = null;
            console.log('Temperature 2 is not available on this controller:', errorText(err));
        }
    }
};

const readSettings = async () => {
    const d = exact_motor_driver;
    telemetry.controller.version = await d.readVersion();
    telemetry.controller.serial_timeout = await d.readSerialTimeout();
    telemetry.m1.max_current = Number(await d.getM1MaxCurrent());
    telemetry.m2.max_current = Number(await d.getM2MaxCurrent());
    telemetry.m1.velocity_pid = await d.readM1VelocityPID();
    telemetry.m2.velocity_pid = await d.readM2VelocityPID();
    telemetry.m1.position_pid = await d.readM1PositionPID();
    telemetry.m2.position_pid = await d.readM2PositionPID();
};

const poll = async () => {
    if (poll_busy || !motor_driver.isConnected()) return;
    poll_busy = true;

    try {
        await readFast();
        if (poll_count % SLOW_EVERY == 0) await readSlow();
        if (settings_needed) {
            await readSettings();
            settings_needed = false;
        }
        linkOk();
    }
    catch (err) {
        linkError(err);
    }
    finally {
        poll_count++;
        poll_busy = false;
        sendTelemetry();
    }
};


/* ---------- connection ---------- */

const applySetting = async (send) => {
    try {
        await send();
        return 'acknowledged';
    }
    catch (err) {
        console.log('error:', err);
        return `failed: ${errorText(err)}`;
    }
};

motor_driver.onConnect(async () => {
    telemetry.link.bridge = 'connected';

    //console.log(exact_motor_driver);
    telemetry.setup.position_pid.result = await applySetting(() => exact_motor_driver.setM1PositionPID(motor_settings.position));
    telemetry.setup.velocity_pid.result = await applySetting(() => exact_motor_driver.setM1VelocityPID(motor_settings.velocity));
    settings_needed = true; //read back what the controller now holds

    console.log('Motor Driver Connected');
});

motor_driver.onClose(() => {
    console.error('Motor Driver Closed');
    telemetry.link.bridge = 'closed';
    telemetry.link.answering = false;
    sendTelemetry();
});

motor_driver.onError((err) => {
    console.error('Motor Driver Error:', err);
    telemetry.link.bridge = `error: ${errorText(err)}`;
    if (motor_driver.isConnected() == true) {
        motor_driver.stop();
        motor_driver.close();
    }
});


/* ---------- motor control from the page ---------- */

//browser input is untrusted: keep the speed within -100..100 % (negative = reverse) and the state a real boolean
const toPercent = (value) => Math.min(100, Math.max(-100, Number(value) || 0));

const controlResult = (err) => {
    if (err) console.log('error:', err);
    telemetry.control.last_error = err ? errorText(err) : null;
    sendTelemetry();
};

const setMotorState = async (state) => {
    state = state === true;
    telemetry.control.running = state;
    try {
        if (state) await exact_motor_driver.speedAccelM1(motor_settings.velocity.qpps * (telemetry.control.percent / 100), motor_settings.position.accel);
        else {
            await exact_motor_driver.forwardM1(0);
            await exact_motor_driver.forwardM1(0);
        }
        controlResult(null);
    }
    catch (err) {
        controlResult(err);
    }
}

const setMotorSpeed = async (speed) => {
    telemetry.control.percent = toPercent(speed);
    try {
        if (telemetry.control.running) await exact_motor_driver.speedAccelM1(motor_settings.velocity.qpps * (telemetry.control.percent / 100), motor_settings.position.accel);
        controlResult(null);
    }
    catch (err) {
        controlResult(err);
    }
}


app.get('/', (req, res) => {
    res.sendFile(path.join(__dirname, '../public/index-control.html'));
});

io.on('connection', io_client => {

    //a page that opens later gets the full picture straight away
    io_client.emit('status-catalog', status_catalog);
    sendTelemetry(io_client);

    io_client.on('motor-speed-value', async (data) => {
        console.log('motor-speed-value', data);
        await setMotorSpeed(data);
    });

    io_client.on('motor-state-controller', async (data) => {
        console.log('motor-state-controller', data);
        await setMotorState(data);
    });

    //"Read again" on the page: version, current limits and PID values
    io_client.on('refresh-settings', () => {
        settings_needed = true;
        has_temp2 = true;
    });

    io_client.on('disconnect', () => {

    });

});


const main = async () => {
    console.log(`Control page: http://localhost:${SERVER_PORT}`);

    try {
        await motor_driver.open();
    }
    catch (err) {
        //keep the page up so it can show why; restart the script to try again
        console.log('Error:', err);
        telemetry.link.bridge = `failed: ${errorText(err)}`;
        sendTelemetry();
        return;
    }

    setInterval(poll, POLL_INTERVAL);
}


http.listen(SERVER_PORT, main);
