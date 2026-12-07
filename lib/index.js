/*
Library is developed by: PALLOB KUMAR GAIN
Date: 4 Jan, 2023
Last Modified: 14 Jan,2023
Mercury10

ABOUT: it is the library for controlling Roboclaw motor controller. 
datasheet: https://downloads.basicmicro.com/docs/roboclaw_user_manual.pdf
//Reference: https://github.com/basicmicro/roboclaw_arduino_library


*/
/*
this hold the all commands in a chain and execute one by one
*/

const serialSystem = require('./serialSystem.js');
const tcpSerialDevice = require('./tcpSerialDevice.js');
const uartSerialDevice = require('./uartSerialDevice.js');

const M1FORWARD = 0; //Drive Forward Motor 1
//Send: [Address, 0, Value, CRC(2 bytes)]
//Receive: [0xFF]
//Note: info get from user_manual.pdf
const M1BACKWARD = 1; //Drive Backwards Motor 1
// Send: [Address, 1, Value, CRC(2 bytes)]
// Receive: [0xFF]

const SETMINMB = 2;
const SETMAXMB = 3;

const M2FORWARD = 4; //Drive Forward Motor 2
const M2BACKWARD = 5; //Drive Backwards Motor 2

const M17BIT = 6;
const M27BIT = 7;

const MIXEDFORWARD = 8;
const MIXEDBACKWARD = 9;
const MIXEDRIGHT = 10;
const MIXEDLEFT = 11;
const MIXEDFB = 12;
const MIXEDLR = 13;

const SETSERIALTIMEOUT = 14; //motors stop if no serial byte arrives within the timeout (100ms units)
const GETSERIALTIMEOUT = 15;

const GETM1ENC = 16;
const GETM2ENC = 17;

const GETM1SPEED = 18;
const GETM2SPEED = 19;
//Send: [Address, 19 | 18]
//Receive: [Value(2 bytes), CRC(2 bytes)]
const RESETENC = 20; //reset encoder
const GETVERSION = 21;
const SETM1ENCCOUNT = 22;
const SETM2ENCCOUNT = 23;

const GETMBATT = 24;
const GETLBATT = 25;
const SETMINLB = 26;
const SETMAXLB = 27;
const SETM1PID = 28;
const SETM2PID = 29;
const GETM1ISPEED = 30;
const GETM2ISPEED = 31;
const M1DUTY = 32;
const M2DUTY = 33;
const MIXEDDUTY = 34;
const M1SPEED = 35;
const M2SPEED = 36;
const MIXEDSPEED = 37;
const M1SPEEDACCEL = 38;
const M2SPEEDACCEL = 39;
const MIXEDSPEEDACCEL = 40;
const M1SPEEDDIST = 41;
const M2SPEEDDIST = 42;
const MIXEDSPEEDDIST = 43;

const M1SPEEDACCELDIST = 44;
const M2SPEEDACCELDIST = 45;
const MIXEDSPEEDACCELDIST = 46;
const GETBUFFERS = 47;
const GETPWMS = 48;

const GETCURRENTS = 49;
//Send: [Address, 49]
//Receive: [M1 Current(2 bytes), M2 Currrent(2 bytes), CRC(2 bytes)]
//10ma increments.
//dividing the value by 100.

const MIXEDSPEED2ACCEL = 50;
const MIXEDSPEED2ACCELDIST = 51;
const M1DUTYACCEL = 52;
const M2DUTYACCEL = 53;
const MIXEDDUTYACCEL = 54;
const READM1PID = 55;
const READM2PID = 56;
const SETMAINVOLTAGES = 57;
const SETLOGICVOLTAGES = 58;
const GETMINMAXMAINVOLTAGES = 59;
const GETMINMAXLOGICVOLTAGES = 60;
const SETM1POSPID = 61;
const SETM2POSPID = 62;
const READM1POSPID = 63;
const READM2POSPID = 64;

const DRIVEM1POSITION = 65;
const DRIVEM2POSITION = 66;
/*
Send: [Address, 65, Accel(4 bytes), Speed(4 Bytes), Deccel(4 bytes),
Position(4 Bytes), Buffer, CRC(2 bytes)]
Receive: [0xFF]
Note: The acceleration is measured in speed increase per second. An acceleration value of 12,000
QPPS with a speed of 12,000 QPPS would accelerate a motor from 0 to 12,000 QPPS in 1
second. Another example would be an acceleration value of 24,000 QPPS and a speed value of
12,000 QPPS would accelerate the motor to 12,000 QPPS in 0.5 seconds.
*/

const MIXEDSPEEDACCELDECCELPOS = 67;
const SETM1DEFAULTACCEL = 68;
const SETM2DEFAULTACCEL = 69;
const SETPINFUNCTIONS = 74;
const GETPINFUNCTIONS = 75;
const SETDEADBAND = 76;
const GETDEADBAND = 77;
const GETENCODERS = 78;
const GETISPEEDS = 79;
const RESTOREDEFAULTS = 80;


const GETTEMP = 82;
//Send: [Address, 82]
//Receive: [Temperature(2 bytes), CRC(2 bytes)]
//Value returned is in 10ths of degrees.
//need to divided by 10 to get the real value.

const GETTEMP2 = 83;	//Only valid on some models

const READSTATUS = 90;
/*
Send: [Address, 90]
Receive: [Status(2 bytes), CRC(2 bytes)]
table: refer to roboclaw_user_manual.pdf [page:74]
*/

const GETENCODERMODE = 91;
const SETM1ENCODERMODE = 92;
const SETM2ENCODERMODE = 93;
const WRITENVM = 94;
const READNVM = 95;	//Reloads values from Flash into Ram
const SETCONFIG = 98;
const GETCONFIG = 99;

const SETM1MAXCURRENT = 133;
const SETM2MAXCURRENT = 134;
/*
Send: [Address, 134, MaxCurrent(4 bytes), 0, 0, 0, 0, CRC(2 bytes)]
Receive: [0xFF]
*/


const GETM1MAXCURRENT = 135;
const GETM2MAXCURRENT = 136;
/*
Send: [Address, 135]
Receive: [MaxCurrent(4 bytes), MinCurrent(4 bytes), CRC(2 bytes)]
*/

const SETPWMMODE = 148;
const GETPWMMODE = 149;
const FLAGBOOTLOADER = 255;


const command_ids_name = {
    [M1FORWARD]: "M1FORWARD",
    [M1BACKWARD]: "M1BACKWARD",
    [SETMINMB]: "SETMINMB",
    [SETMAXMB]: "SETMAXMB",
    [M2FORWARD]: "M2FORWARD",
    [M2BACKWARD]: "M2BACKWARD",
    [M17BIT]: "M17BIT",
    [M27BIT]: "M27BIT",
    [MIXEDFORWARD]: "MIXEDFORWARD",
    [MIXEDBACKWARD]: "MIXEDBACKWARD",
    [MIXEDRIGHT]: "MIXEDRIGHT",
    [MIXEDLEFT]: "MIXEDLEFT",
    [MIXEDFB]: "MIXEDFB",
    [MIXEDLR]: "MIXEDLR",
    [SETSERIALTIMEOUT]: "SETSERIALTIMEOUT",
    [GETSERIALTIMEOUT]: "GETSERIALTIMEOUT",
    [GETM1ENC]: "GETM1ENC",
    [GETM2ENC]: "GETM2ENC",
    [GETM1SPEED]: "GETM1SPEED",
    [GETM2SPEED]: "GETM2SPEED",
    [RESETENC]: "RESETENC",
    [GETVERSION]: "GETVERSION",
    [SETM1ENCCOUNT]: "SETM1ENCCOUNT",
    [SETM2ENCCOUNT]: "SETM2ENCCOUNT",
    [GETMBATT]: "GETMBATT",
    [GETLBATT]: "GETLBATT",
    [SETMINLB]: "SETMINLB",
    [SETMAXLB]: "SETMAXLB",
    [SETM1PID]: "SETM1PID",
    [SETM2PID]: "SETM2PID",
    [GETM1ISPEED]: "GETM1ISPEED",
    [GETM2ISPEED]: "GETM2ISPEED",
    [M1DUTY]: "M1DUTY",
    [M2DUTY]: "M2DUTY",
    [MIXEDDUTY]: "MIXEDDUTY",
    [M1SPEED]: "M1SPEED",
    [M2SPEED]: "M2SPEED",
    [MIXEDSPEED]: "MIXEDSPEED",
    [M1SPEEDACCEL]: "M1SPEEDACCEL",
    [M2SPEEDACCEL]: "M2SPEEDACCEL",
    [MIXEDSPEEDACCEL]: "MIXEDSPEEDACCEL",
    [M1SPEEDDIST]: "M1SPEEDDIST",
    [M2SPEEDDIST]: "M2SPEEDDIST",
    [MIXEDSPEEDDIST]: "MIXEDSPEEDDIST",
    [M1SPEEDACCELDIST]: "M1SPEEDACCELDIST",
    [M2SPEEDACCELDIST]: "M2SPEEDACCELDIST",
    [MIXEDSPEEDACCELDIST]: "MIXEDSPEEDACCELDIST",
    [GETBUFFERS]: "GETBUFFERS",
    [GETPWMS]: "GETPWMS",
    [GETCURRENTS]: "GETCURRENTS",
    [MIXEDSPEED2ACCEL]: "MIXEDSPEED2ACCEL",
    [MIXEDSPEED2ACCELDIST]: "MIXEDSPEED2ACCELDIST",
    [M1DUTYACCEL]: "M1DUTYACCEL",
    [M2DUTYACCEL]: "M2DUTYACCEL",
    [MIXEDDUTYACCEL]: "MIXEDDUTYACCEL",
    [READM1PID]: "READM1PID",
    [READM2PID]: "READM2PID",
    [SETMAINVOLTAGES]: "SETMAINVOLTAGES",
    [SETLOGICVOLTAGES]: "SETLOGICVOLTAGES",
    [GETMINMAXMAINVOLTAGES]: "GETMINMAXMAINVOLTAGES",
    [GETMINMAXLOGICVOLTAGES]: "GETMINMAXLOGICVOLTAGES",
    [SETM1POSPID]: "SETM1POSPID",
    [SETM2POSPID]: "SETM2POSPID",
    [READM1POSPID]: "READM1POSPID",
    [READM2POSPID]: "READM2POSPID",
    [DRIVEM1POSITION]: "DRIVEM1POSITION",
    [DRIVEM2POSITION]: "DRIVEM2POSITION",
    [MIXEDSPEEDACCELDECCELPOS]: "MIXEDSPEEDACCELDECCELPOS",
    [SETM1DEFAULTACCEL]: "SETM1DEFAULTACCEL",
    [SETM2DEFAULTACCEL]: "SETM2DEFAULTACCEL",
    [SETPINFUNCTIONS]: "SETPINFUNCTIONS",
    [GETPINFUNCTIONS]: "GETPINFUNCTIONS",
    [SETDEADBAND]: "SETDEADBAND",
    [GETDEADBAND]: "GETDEADBAND",
    [GETENCODERS]: "GETENCODERS",
    [GETISPEEDS]: "GETISPEEDS",
    [RESTOREDEFAULTS]: "RESTOREDEFAULTS",
    [GETTEMP]: "GETTEMP",
    [GETTEMP2]: "GETTEMP2",
    [READSTATUS]: "READSTATUS",
    [GETENCODERMODE]: "GETENCODERMODE",
    [SETM1ENCODERMODE]: "SETM1ENCODERMODE",
    [SETM2ENCODERMODE]: "SETM2ENCODERMODE",
    [WRITENVM]: "WRITENVM",
    [READNVM]: "READNVM",
    [SETCONFIG]: "SETCONFIG",
    [GETCONFIG]: "GETCONFIG",
    [SETM1MAXCURRENT]: "SETM1MAXCURRENT",
    [SETM2MAXCURRENT]: "SETM2MAXCURRENT",
    [GETM1MAXCURRENT]: "GETM1MAXCURRENT",
    [GETM2MAXCURRENT]: "GETM2MAXCURRENT",
    [SETPWMMODE]: "SETPWMMODE",
    [GETPWMMODE]: "GETPWMMODE",
    [FLAGBOOTLOADER]: "FLAGBOOTLOADER"
};


const COMM_TIMEOUT = 100; //timeout for serial communication is 100ms
const TASK_TRY_AMOUNT = 3; //try three time, if fails
const WRITE_TIMEOUT = 1000; //a write that never completes must not stall the queue
//User manual "Packet Timeout": RoboClaw discards a partial packet after 10ms without bytes.
//Waiting a little longer after a failure lets it clear its buffer and lets late replies arrive and be dropped.
const PACKET_RECOVERY_DELAY = 15;

const delay = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

const toFiniteNumber = (value, name = 'value') => {
    const number = Number(value);
    if (!Number.isFinite(number)) throw new TypeError(`${name} must be a finite number, got ${value}`);
    return number;
};

const clamp = (value, min, max) => Math.min(max, Math.max(min, value));

//Status bit masks for command 90 (Read Status), firmware 4.1.34 and newer (user manual rev 5.7).
//The reply is a 4-byte status word: errors in the low 16 bits, warnings and signals in the high bits.
const STATUS_NORMAL_MASK = 0x00000000;
const STATUS_ESTOP_MASK = 0x00000001;
const STATUS_TEMPERATURE_ERROR_MASK = 0x00000002;
const STATUS_TEMPERATURE2_ERROR_MASK = 0x00000004;
const STATUS_MAIN_BATT_HIGH_ERROR_MASK = 0x00000008;
const STATUS_LOGIC_BATT_HIGH_ERROR_MASK = 0x00000010;
const STATUS_LOGIC_BATT_LOW_ERROR_MASK = 0x00000020;
const STATUS_M1_DRIVER_FAULT_MASK = 0x00000040;
const STATUS_M2_DRIVER_FAULT_MASK = 0x00000080;
const STATUS_M1_SPEED_ERROR_MASK = 0x00000100;
const STATUS_M2_SPEED_ERROR_MASK = 0x00000200;
const STATUS_M1_POSITION_ERROR_MASK = 0x00000400;
const STATUS_M2_POSITION_ERROR_MASK = 0x00000800;
const STATUS_M1_CURRENT_ERROR_MASK = 0x00001000;
const STATUS_M2_CURRENT_ERROR_MASK = 0x00002000;
const STATUS_M1_OVERCURRENT_MASK = 0x00010000;
const STATUS_M2_OVERCURRENT_MASK = 0x00020000;
const STATUS_MAIN_BATT_HIGH_WARN_MASK = 0x00040000;
const STATUS_MAIN_BATT_LOW_WARN_MASK = 0x00080000;
const STATUS_TEMPERATURE_WARN_MASK = 0x00100000;
const STATUS_TEMPERATURE2_WARN_MASK = 0x00200000;
const STATUS_S4_TRIGGERED_MASK = 0x00400000;
const STATUS_S5_TRIGGERED_MASK = 0x00800000;
const STATUS_SPEED_ERROR_LIMIT_WARN_MASK = 0x01000000;
const STATUS_POSITION_ERROR_LIMIT_WARN_MASK = 0x02000000;

const StatusFlags = Object.freeze({
    STATUS_NORMAL_MASK,
    STATUS_ESTOP_MASK,
    STATUS_TEMPERATURE_ERROR_MASK,
    STATUS_TEMPERATURE2_ERROR_MASK,
    STATUS_MAIN_BATT_HIGH_ERROR_MASK,
    STATUS_LOGIC_BATT_HIGH_ERROR_MASK,
    STATUS_LOGIC_BATT_LOW_ERROR_MASK,
    STATUS_M1_DRIVER_FAULT_MASK,
    STATUS_M2_DRIVER_FAULT_MASK,
    STATUS_M1_SPEED_ERROR_MASK,
    STATUS_M2_SPEED_ERROR_MASK,
    STATUS_M1_POSITION_ERROR_MASK,
    STATUS_M2_POSITION_ERROR_MASK,
    STATUS_M1_CURRENT_ERROR_MASK,
    STATUS_M2_CURRENT_ERROR_MASK,
    STATUS_M1_OVERCURRENT_MASK,
    STATUS_M2_OVERCURRENT_MASK,
    STATUS_MAIN_BATT_HIGH_WARN_MASK,
    STATUS_MAIN_BATT_LOW_WARN_MASK,
    STATUS_TEMPERATURE_WARN_MASK,
    STATUS_TEMPERATURE2_WARN_MASK,
    STATUS_S4_TRIGGERED_MASK,
    STATUS_S5_TRIGGERED_MASK,
    STATUS_SPEED_ERROR_LIMIT_WARN_MASK,
    STATUS_POSITION_ERROR_LIMIT_WARN_MASK,
    //Older names kept for existing callers: S4 is the M1 home input, S5 the M2 home input.
    STATUS_M1_HOME_MASK: STATUS_S4_TRIGGERED_MASK,
    STATUS_M2_HOME_MASK: STATUS_S5_TRIGGERED_MASK
});

const status_normal_information = { data: 'System Normal', type: 'success' };

const status_maker_information = [
    [STATUS_ESTOP_MASK, { data: 'E-Stop', type: 'error' }],
    [STATUS_TEMPERATURE_ERROR_MASK, { data: 'Temperature Error', type: 'error' }],
    [STATUS_TEMPERATURE2_ERROR_MASK, { data: 'Temperature2 Error', type: 'error' }],
    [STATUS_MAIN_BATT_HIGH_ERROR_MASK, { data: 'Main Battery High Error', type: 'error' }],
    [STATUS_LOGIC_BATT_HIGH_ERROR_MASK, { data: 'Logic Battery High Error', type: 'error' }],
    [STATUS_LOGIC_BATT_LOW_ERROR_MASK, { data: 'Logic Battery Low Error', type: 'error' }],
    [STATUS_M1_DRIVER_FAULT_MASK, { data: 'M1 Driver Fault', type: 'error' }],
    [STATUS_M2_DRIVER_FAULT_MASK, { data: 'M2 Driver Fault', type: 'error' }],
    [STATUS_M1_SPEED_ERROR_MASK, { data: 'M1 Speed Error', type: 'error' }],
    [STATUS_M2_SPEED_ERROR_MASK, { data: 'M2 Speed Error', type: 'error' }],
    [STATUS_M1_POSITION_ERROR_MASK, { data: 'M1 Position Error', type: 'error' }],
    [STATUS_M2_POSITION_ERROR_MASK, { data: 'M2 Position Error', type: 'error' }],
    [STATUS_M1_CURRENT_ERROR_MASK, { data: 'M1 Current Error', type: 'error' }],
    [STATUS_M2_CURRENT_ERROR_MASK, { data: 'M2 Current Error', type: 'error' }],
    [STATUS_M1_OVERCURRENT_MASK, { data: 'M1 OverCurrent Warn', type: 'warning' }],
    [STATUS_M2_OVERCURRENT_MASK, { data: 'M2 OverCurrent Warn', type: 'warning' }],
    [STATUS_MAIN_BATT_HIGH_WARN_MASK, { data: 'Main Battery High Warning', type: 'warning' }],
    [STATUS_MAIN_BATT_LOW_WARN_MASK, { data: 'Main Battery Low Warning', type: 'warning' }],
    [STATUS_TEMPERATURE_WARN_MASK, { data: 'Temperature Warning', type: 'warning' }],
    [STATUS_TEMPERATURE2_WARN_MASK, { data: 'Temperature2 Warning', type: 'warning' }],
    [STATUS_S4_TRIGGERED_MASK, { data: 'S4 Signal Triggered (M1 Home)', type: 'info' }],
    [STATUS_S5_TRIGGERED_MASK, { data: 'S5 Signal Triggered (M2 Home)', type: 'info' }],
    [STATUS_SPEED_ERROR_LIMIT_WARN_MASK, { data: 'Speed Error Limit Warning', type: 'warning' }],
    [STATUS_POSITION_ERROR_LIMIT_WARN_MASK, { data: 'Position Error Limit Warning', type: 'warning' }],
];

//pin modes for command 74 (user manual rev 5.7)
const PinModesFlags = Object.freeze({
    DEFAULT: 0x00,
    ESTOP: 0x01,
    ESTOP_LATCH: 0x81,
    VCLAMP: 0x14,
    RS485_EN: 0x24,
    ENC_TOGGLE: 0x84,
    BRAKE: 0x04,
    HOME_AUTO: 0xE2,
    HOME_USER: 0x62,
    HOME_AUTO_LIMIT_FWD: 0xF2, //Home(Auto)/Limit(Fwd)
    HOME_USER_LIMIT_FWD: 0x72, //Home(User)/Limit(Fwd)
    LIMIT_FWD_AUTO: 0xF2, //older name of HOME_AUTO_LIMIT_FWD
    LIMIT_REV_USER: 0x72, //older, misleading name of HOME_USER_LIMIT_FWD (it is a forward limit)
    LIMIT_FWD: 0x12,
    LIMIT_REV: 0x22,
    LIMIT_BOTH: 0x32,
});

class roboClaw {

    serialSystem;
    connected_serial;

    RecivedData = Buffer.from([]);
    lastCommandData = Buffer.from([]);
    crc = 0;

    //callback holder
    data_update_callback = null;
    receive_data_length_needed = 0;
    need_check_crc = false;
    data_have_crc = false;
    receive_line_end = null;
    debugFlag;

    closeCallback = [];
    errorCallback = [];
    connectCallback = [];

    task_holder = [];

    motor_driver_listening = false;
    process_task_is_busy = false;

    //every attempt that failed, including the ones a retry then fixed (they are otherwise silent)
    failed_attempts = 0;
    last_failed_attempt = null; //{ error, at }

    static getCommandName(command) {
        return command in command_ids_name ? command_ids_name[command] : command;
    }

    static getStatus(status_val) {
        let status_array = [];
        for (let [mask, val] of status_maker_information) {
            if ((status_val & mask) != 0) status_array.push({ flag: mask, ...val });
        }

        if (status_array.length == 0 && status_val == STATUS_NORMAL_MASK) status_array.push({ flag: STATUS_NORMAL_MASK, ...status_normal_information });

        return status_array;
    }

    //CRC16 (CCITT, poly 0x1021) over one or more byte sequences, as described in the user manual
    static crc16(...chunks) {
        let crc = 0;
        for (const chunk of chunks) {
            for (const byte of chunk) {
                crc ^= (byte & 0xFF) << 8;
                for (let bit = 0; bit < 8; bit++) {
                    crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
                }
                crc &= 0xFFFF;
            }
        }
        return crc;
    }

    constructor(serialSystem, debugFlag = false) {
        this.serialSystem = serialSystem;
        this.debugFlag = debugFlag;


        this.serialSystem.on('data', (data) => {
            this.updateBuffer(data);
        });

        this.serialSystem.on('close', (...args) => {

            this.stop_listening();

            this.connected_serial = null;

            for (var callback of this.closeCallback) {
                callback(...args);
            }
        });


        this.serialSystem.on('error', (...args) => {
            for (var callback of this.errorCallback) {
                callback(...args);
            }
        });

    }



    dataStreamCheckerThread() {

        // this.debugMsg(
        //     this.receive_line_end,
        //     this.receive_data_length_needed,
        //     this.RecivedData.length <= this.receive_data_length_needed,
        //     this.data_have_crc,
        //     this.RecivedData[this.RecivedData.length-3]==this.receive_line_end,
        //     this.RecivedData[this.RecivedData.length-1]==this.receive_line_end
        // );

        if (
            this.receive_data_length_needed > 0 &&
            (
                this.RecivedData.length >= this.receive_data_length_needed || (
                    this.receive_line_end !== null &&
                    this.RecivedData.length <= this.receive_data_length_needed &&
                    (
                        (this.data_have_crc && this.RecivedData[this.RecivedData.length - 3] == this.receive_line_end)
                        ||
                        (!this.data_have_crc && this.RecivedData[this.RecivedData.length - 1] == this.receive_line_end)
                    )
                )
            )
        ) {

            const callback = this.data_update_callback;
            if (typeof callback != 'function') return;

            try {
                //a terminated reply (eg. firmware version) can be shorter than the maximum length
                const frame = this.RecivedData.slice(0, Math.min(this.RecivedData.length, this.receive_data_length_needed));
                const payload = this.data_have_crc ? frame.slice(0, Math.max(0, frame.length - 2)) : frame; //drop the CRC bytes

                if (!this.need_check_crc || this.crc_match(frame)) callback(payload);
                else callback(null, frame); //crc error: hand over the bytes for the error message
            }
            catch (err) {
                this.debugErr(err);
            }
        }
    }

    //stop handing received bytes to the current request; late bytes can no longer complete it
    detachReceiver() {
        this.receive_data_length_needed = 0;
        this.receive_line_end = null;
        this.need_check_crc = false;
        this.data_have_crc = false;
        this.data_update_callback = null;
    }


    updateOnReceived(callback, options) {
        if (options) {
            this.need_check_crc = options.varify_crc;
            this.data_have_crc = this.need_check_crc ? true : options.crc_enable;
            this.receive_data_length_needed = this.data_have_crc ? options.length + 2 : options.length;
            this.receive_line_end = options.terminate_with;
        }
        else {
            this.receive_data_length_needed = 1;
            this.need_check_crc = false;
            this.data_have_crc = false;
            this.receive_line_end = null;
        }

        this.data_update_callback = callback;
    }

    crc_get(devided = true) {
        if (devided) return [(this.crc >> 8) & 0xFF, this.crc & 0xFF];
        return this.crc;
    }

    crc_clear() {
        this.crc = 0;
    }

    crc_update(data) {
        data = data & 0xFF;
        this.crc = this.crc ^ (data << 8);
        for (let i = 0; i < 8; i++) {
            if (this.crc & 0x8000)
                this.crc = (this.crc << 1) ^ 0x1021;
            else
                this.crc <<= 1;
        }
        this.crc = this.crc & 0xFFFF;
    }

    //For a CRC error: show the bytes, and name the command they are a valid reply to, if any.
    //A reply to another command means a late or misdirected reply; no match means corrupted or mixed bytes.
    describeBadFrame(frame) {
        if (!frame || frame.length < 3) return 'Received too few bytes.';
        const bytes = [...frame].map((b) => b.toString(16).padStart(2, '0')).join(' ');
        const payload = frame.slice(0, frame.length - 2);
        const crc = ((frame[frame.length - 2] & 0xFF) << 8) | (frame[frame.length - 1] & 0xFF);
        const address = this.lastCommandData[0];
        for (let cmd = 0; cmd < 256; cmd++) {
            if (roboClaw.crc16([address, cmd], payload) == crc) {
                return `Received [${bytes}], which is a valid reply to ${roboClaw.getCommandName(cmd)}: a late or misdirected reply.`;
            }
        }
        return `Received [${bytes}], which is not a valid reply to any command: corrupted or mixed bytes.`;
    }

    crc_match(data) {
        //crc checking
        /*
        The CRC16 calculation can also be used to validate received data from the Roboclaw. The CRC16 
        value should be calculated using the sent Address and Command byte as well as all the data 
        received back from the Roboclaw except the two CRC16 bytes. The value calculated will match 
        the CRC16 sent by the Roboclaw if there are no errors in the data sent or received.
        */
        if (data.length < 2) return false;
        const crc_calc = roboClaw.crc16(this.lastCommandData, data.slice(0, data.length - 2));
        const check_crc = ((data[data.length - 2] & 0xFF) << 8) | (data[data.length - 1] & 0xFF);
        return crc_calc == check_crc;
    }



    bufferToInt(buffer) {
        let val = buffer[0] & 0xFF;
        for (let i = 1; i < buffer.length; i++) {
            val = (val << 8) | (buffer[i] & 0xFF);
        }
        return val;
    }


    clearReceiveBuffer() {
        this.RecivedData = Buffer.from([]);
    }

    clearForMakingReady() {
        return new Promise((accept, reject) => {
            try {

                let clear_process = (err) => {
                    if (err) return reject(err);

                    this.clearReceiveBuffer();
                    this.lastCommandData = Buffer.from([]);
                    this.detachReceiver();

                    accept(true);
                };

                if (this.connected_serial) this.connected_serial.flush(clear_process);
                else clear_process(); //clear directly
            }
            catch (err) {
                reject(err);
            }
        });
    }

    getBuffer() {
        return this.RecivedData;
    }

    updateBuffer(data) {
        //this.debugMsg('RecivedData:', data);
        this.RecivedData = Buffer.concat([this.RecivedData, data]);
        //this.debugMsg('Current Data:', this.RecivedData);
        this.dataStreamCheckerThread();
    }

    start_listening() {
        this.clearForMakingReady().catch((err) => this.debugErr('Clearing the link failed:', err));
        this.motor_driver_listening = true;
    }

    stop_listening() {
        this.motor_driver_listening = false;
        while (this.task_holder.length > 0) {
            let { reject } = this.task_holder.shift();
            reject('Pending task canceled');
        }
    }

    async task_processing_sys(task) {
        if (!this.connected_serial) throw 'Communication has not been established yet.';
        await this.clearForMakingReady(); //clear buffer

        return new Promise((resolve, cancel) => {
            const { command_type, options } = task;
            const address = task.address & 0xFF;
            const comm = task.comm & 0xFF;
            const command_name = roboClaw.getCommandName(comm);
            const timeout = 'timeout' in options ? options.timeout : COMM_TIMEOUT;
            const write_timeout = 'write_timeout' in options ? options.write_timeout : WRITE_TIMEOUT;

            let settled = false;
            let timeout_timer = null;
            let write_timer = null;

            const finish = (err, value) => {
                if (settled) return;
                settled = true;
                clearTimeout(timeout_timer);
                clearTimeout(write_timer);
                this.detachReceiver();
                if (err) cancel(err);
                else resolve(value);
            };

            try {
                const packet = [address, comm];

                if (command_type) {
                    const values = Array.isArray(task.value) ? task.value : [task.value];
                    this.debugMsg('commanding: ', command_name, task.value);
                    for (const val of values) packet.push(val & 0xFF);

                    this.updateOnReceived((data) => {
                        if (data == null) return finish(`${command_name} Invalid response!`);
                        if (data[0] == 0xFF) return finish(null, true); //command accepted
                        finish(`${command_name} is not responding!`);
                    });
                }
                else {
                    const { length } = task;
                    const terminate_with = 'terminate' in options ? options.terminate : null;
                    this.debugMsg('Reading: ', command_name, length);

                    this.updateOnReceived((data, bad_frame) => {
                        if (data == null) return finish(`CRC mismatch for ${command_name}! ${this.describeBadFrame(bad_frame)}`);

                        if (terminate_with === null && data.length < length) {
                            return finish(`Data length ${data.length} is insufficient; ${length} is needed for ${command_name}!`);
                        }

                        if (options.raw) return finish(null, data);

                        let datacc = 0;
                        for (let i = 0; i < length; i++) {
                            datacc = (datacc << 8) | (data[i] & 0xFF);
                        }
                        finish(null, datacc);
                    }, {
                        varify_crc: 'crc' in options ? options.crc : true, //replies to read commands carry a CRC
                        crc_enable: true,
                        length,
                        terminate_with
                    });
                }

                this.lastCommandData = Buffer.from(packet);

                //User manual "Packet Serial": write commands end with a CRC16, read commands are only [Address, Command].
                const send_crc = 'send_crc' in options ? options.send_crc : command_type;
                if (send_crc) {
                    const crc = roboClaw.crc16(packet);
                    packet.push((crc >> 8) & 0xFF, crc & 0xFF);
                }

                this.clearReceiveBuffer();

                //Guard the write itself, so a transport whose callback never fires cannot stall the queue forever.
                write_timer = setTimeout(() => finish(`Writing ${command_name} did not complete within ${write_timeout}ms.`), write_timeout);

                this.connected_serial.write(Buffer.from(packet), (err) => {
                    clearTimeout(write_timer);
                    if (settled) return; //the reply already arrived, or the request already failed
                    if (err) {
                        this.debugMsg(`Error sending ${command_name} :`, err);
                        return finish(err);
                    }

                    timeout_timer = setTimeout(() => {
                        //"nothing at all" points at wiring, baud rate, mode or address; "cut short" at timing or noise
                        const received = this.RecivedData.length;
                        const detail = received == 0
                            ? 'no reply at all: check the address, baud rate, packet serial mode and S1/S2 wiring'
                            : `reply cut short: ${received} byte(s) arrived`;
                        finish(`${command_name} is not responding within ${timeout}ms (${detail}).`);
                    }, timeout);
                });
            }
            catch (err) {
                finish(err);
            }
        });
    }

    async processQueueTask() {
        if (this.process_task_is_busy) return;
        this.process_task_is_busy = true;

        try {
            while (this.task_holder.length > 0) {
                let task = this.task_holder.shift();

                //Buffered motion commands (Buffer argument 0) are not repeated: if only the 0xFF
                //acknowledgement was lost, a repeat would queue the same move twice on the controller.
                const attempts = task.options.retry === false ? 1 : TASK_TRY_AMOUNT;

                for (let trying = 1; trying <= attempts; trying++) {
                    try {
                        let process_result = await this.task_processing_sys(task);
                        task.accept(process_result);
                        break; //no try any more
                    }
                    catch (err) {
                        this.debugErr(`Task failed on attempt ${trying}:`, err);
                        this.failed_attempts++;
                        this.last_failed_attempt = { error: String(err && err.message ? err.message : err), at: Date.now() };

                        //let RoboClaw drop any partial packet and let a late reply arrive, then discard it,
                        //so it cannot be taken as the reply to the next packet
                        await delay(PACKET_RECOVERY_DELAY);
                        this.clearReceiveBuffer();

                        if (trying == attempts || !this.connected_serial) {
                            task.reject(err);
                            break;
                        }
                    }
                }
            }
        }
        finally {
            this.process_task_is_busy = false;
        }
    }



    clearTaskFromQueue(task) {
        let findex = this.task_holder.indexOf(task);
        if (findex != -1) {
            this.task_holder[findex].reject('Task got cancelled');
            this.task_holder.splice(findex, 1);
        }
    }

    cancelAllRemainingTask() {
        while (this.task_holder.length > 0) {
            let { reject } = this.task_holder.shift();
            reject('Task got cancelled');
        }
    }

    insertTaskToQueue(task) {
        if (task.options.priority) {
            //stop commands go ahead of queued telemetry reads, after any earlier priority task
            const index = this.task_holder.findIndex((queued) => !queued.options.priority);
            if (index == -1) this.task_holder.push(task);
            else this.task_holder.splice(index, 0, task);
        }
        else this.task_holder.push(task);

        this.processQueueTask();
        return task;
    }

    readData(address, comm, length = 2, options = {}) {
        this.debugMsg('Read data at:', address);

        if (!this.motor_driver_listening) throw new Error('Motor driver is not listening.');
        if (this.connected_serial == null) throw new Error('Motor driver is not defined.');

        return new Promise((accept, reject) => {

            let task = {
                address, comm, length, options, accept, reject, command_type: false
            };

            this.insertTaskToQueue(task);
        });
    }

    command(address, comm, value = [], options = {}) {
        this.debugMsg('Command Sending at:', address);

        if (!this.motor_driver_listening) throw new Error('Motor driver is not listening.');
        if (this.connected_serial == null) throw new Error('Motor driver is not defined.');

        return new Promise((accept, reject) => {

            let task = {
                address, comm, value, options, accept, reject, command_type: true
            };

            this.insertTaskToQueue(task);
        });
    }


    pushDataToU8Array(arr, value, length) {
        //Reject values that would silently wrap: a NaN or overflowed position/speed must never reach the motor.
        value = Math.round(toFiniteNumber(value));
        const bits = 8 * length;
        const min = -(2 ** (bits - 1)); //signed lower bound
        const max = 2 ** bits - 1; //unsigned upper bound
        if (value < min || value > max) throw new RangeError(`${value} does not fit in ${length} byte(s)`);

        value = value & 0xFFFFFFFF; //32 bit
        for (var bitBang = 8 * (length - 1); bitBang >= 0; bitBang -= 8) {
            arr.push((value >> bitBang) & 0xFF);
        }
    }

    debugMsg(...data) {
        if (this.debugFlag) console.log(...data);
    }

    debugErr(...data) {
        if (this.debugFlag) console.error(...data);
    }

    open() {
        return new Promise((resolve, reject) => {

            var serial_open_monitor = setTimeout(() => {
                this.serialSystem.close(new Error('Serial Connect Timeout'));
                reject('Serial Connect Timeout');
            }, 20000);


            this.serialSystem.open(async (err) => {
                try {
                    clearTimeout(serial_open_monitor);
                    if (err) {
                        return reject(err);
                    }
                    this.connected_serial = this.serialSystem;

                    this.start_listening();
                    await Promise.all(this.connectCallback.map((callback) => callback()));
                    resolve(this.connected_serial);
                }
                catch (e) {
                    this.stop_listening();
                    reject(e);
                }

            });


        });
    }

    isConnected() {
        return this.connected_serial != null ? this.connected_serial.isConnected() : false;
    }

    start() {
        return this.start_listening();
    }

    stop() {
        return this.stop_listening();
    }

    close() {
        if (this.connected_serial) {
            this.connected_serial.close();
            this.connected_serial = null;
        }
    }

    onClose(callback) {
        this.closeCallback.push(callback);
    }

    onError(callback) {
        this.errorCallback.push(callback);
    }

    onConnect(callback) {
        this.connectCallback.push(callback);
    }


    //signed duty cycle: -100..100 % -> -32767..32767 (commands 32/33)
    getPWMValue(speed_percentage) {
        const percentage = clamp(toFiniteNumber(speed_percentage, 'duty cycle'), -100, 100);
        return Math.round(percentage * (32767 / 100));
    }

    //compatibility drive commands 0, 1, 4, 5: 0..100 % -> 0..127
    getSpeedValue(speed_percentage) {
        const percentage = clamp(toFiniteNumber(speed_percentage, 'speed'), 0, 100);
        return Math.round(percentage * (127 / 100));
    }

    requestData(...args) {
        return this.readData(...args);
    }

    sendCommand(...args) {
        return this.command(...args);
    }


    async readEncM1(driver_id, details = false) {
        var data = await this.readData(driver_id, GETM1ENC, 5, { raw: true });
        var encoder = data.readInt32BE(0);
        var status = data[4] & 0xFF;
        return details ?
            [encoder, status] : //details will send the status also
            encoder;
    }

    async readEncM2(driver_id, details = false) {
        var data = await this.readData(driver_id, GETM2ENC, 5, { raw: true });
        var encoder = data.readInt32BE(0);
        var status = data[4] & 0xFF;
        return details ?
            [encoder, status] : //details will send the status also
            encoder;
    }

    //command 78: both encoder counters in one round trip
    async readEncoders(driver_id) {
        var data = await this.readData(driver_id, GETENCODERS, 8, { raw: true });
        return [data.readInt32BE(0), data.readInt32BE(4)];
    }


    async readSpeedM1(driver_id, details = false) {
        var data = await this.readData(driver_id, GETM1SPEED, 5, { raw: true });
        var speed = data.readInt32BE(0);
        return details ?
            [speed, data[4] & 0xFF] : //speed (PPS), status (0=FORWARD,1=BACKWARD)
            speed; //speed (PPS)[>0:forward,<0:backward]
    }

    async readSpeedM2(driver_id, details = false) {
        var data = await this.readData(driver_id, GETM2SPEED, 5, { raw: true });
        var speed = data.readInt32BE(0);
        return details ?
            [speed, data[4] & 0xFF] : //speed (PPS), status (0=FORWARD,1=BACKWARD)
            speed; //speed (PPS)[>0:forward,<0:backward]
    }

    async readMainBatteryVoltage(driver_id) {
        var value = await this.readData(driver_id, GETMBATT, 2);
        return (value / 10).toFixed(2);
    }

    //command 25: voltage on the LB+/LB- terminals
    async readLogicBatteryVoltage(driver_id) {
        var value = await this.readData(driver_id, GETLBATT, 2);
        return (value / 10).toFixed(2);
    }

    //command 48: duty cycle the controller is applying right now, in % (-100..100)
    async readPWMs(driver_id) {
        var data = await this.readData(driver_id, GETPWMS, 4, { raw: true });
        const percent = (value) => Math.round(value / 327.67 * 10) / 10;
        return [percent(data.readInt16BE(0)), percent(data.readInt16BE(2))];
    }

    async readCurrents(driver_id) {
        var data = await this.readData(driver_id, GETCURRENTS, 4, { raw: true });
        var motor1_current = data.readInt16BE(0);
        var motor2_current = data.readInt16BE(2);

        motor1_current = motor1_current / 100;
        motor2_current = motor2_current / 100;
        return [Math.abs(motor1_current), Math.abs(motor2_current)];
    }

    async readTemp(driver_id) {
        var value = await this.readData(driver_id, GETTEMP, 2);
        return Number.parseFloat(value / 10).toFixed(2); //temperature (C)
    }

    async readTemp2(driver_id) {
        var value = await this.readData(driver_id, GETTEMP2, 2);
        return Number.parseFloat(value / 10).toFixed(2); //temperature (C)
    }

    async readDriverStatus(driver_id, details = false) {
        //90 - Read Status: firmware 4.1.34+ replies with a 4-byte status word (see status masks above)
        var data = await this.readData(driver_id, READSTATUS, 4, { raw: true, timeout: 200 });
        var val = data.readUInt32BE(0);
        return details ? roboClaw.getStatus(val) : val;
    }

    //command 47: queued commands per channel; 0x80 = buffer empty, 0 = last command executing
    async readBufferLengths(driver_id) {
        var data = await this.readData(driver_id, GETBUFFERS, 2, { raw: true });
        return [data[0] & 0xFF, data[1] & 0xFF];
    }


    async getM1MaxCurrent(driver_id) {
        var data = await this.readData(driver_id, GETM1MAXCURRENT, 8, { raw: true });
        var val = data.readInt32BE(0);
        return (Number.parseFloat(val) / 100).toFixed(2);
    }


    async getM2MaxCurrent(driver_id) {
        var data = await this.readData(driver_id, GETM2MAXCURRENT, 8, { raw: true });
        var val = data.readInt32BE(0);
        return (Number.parseFloat(val) / 100).toFixed(2);
    }


    async getM1MinCurrent(driver_id) {
        var data = await this.readData(driver_id, GETM1MAXCURRENT, 8, { raw: true });
        var val = data.readInt32BE(4);
        return (Number.parseFloat(val) / 100).toFixed(2);
    }


    async getM2MinCurrent(driver_id) {
        var data = await this.readData(driver_id, GETM2MAXCURRENT, 8, { raw: true });
        var val = data.readInt32BE(4);
        return (Number.parseFloat(val) / 100).toFixed(2);
    }


    //current limit in amps; the controller works in 10mA units (amps x 100)
    maxCurrentCommand(driver_id, comm, value) {
        const amps = toFiniteNumber(value, 'max current');
        if (amps < 0) throw new RangeError('Max current cannot be negative');
        var data_cmd = [];

        this.pushDataToU8Array(data_cmd, Math.round(amps * 100), 4);
        this.pushDataToU8Array(data_cmd, 0, 4);

        return this.command(driver_id, comm, data_cmd);
    }

    setM1MaxCurrent(driver_id, value) {
        return this.maxCurrentCommand(driver_id, SETM1MAXCURRENT, value);
    }


    setM2MaxCurrent(driver_id, value) {
        return this.maxCurrentCommand(driver_id, SETM2MAXCURRENT, value);
    }


    //Buffer argument: 1 = run now (replaces running and queued moves), 0 = append to the channel buffer
    bufferedOptions(instant) {
        return instant ? {} : { retry: false };
    }

    setM1Position(driver_id, value, settings = {}) {
        var data_cmd = [];
        var instant = 'instant' in settings ? !!settings.instant : true;
        this.pushDataToU8Array(data_cmd, 'accel' in settings ? settings.accel : 12000, 4); //acceralation (QPPS)
        this.pushDataToU8Array(data_cmd, 'speed' in settings ? settings.speed : 12000, 4); //speed (QPPS)
        this.pushDataToU8Array(data_cmd, 'decel' in settings ? settings.decel : 12000, 4); //decel (QPPS)
        this.pushDataToU8Array(data_cmd, value, 4); //position
        data_cmd.push(instant ? 0x01 : 0x00); //instant action

        return this.command(driver_id, DRIVEM1POSITION, data_cmd, this.bufferedOptions(instant));
    }


    setM2Position(driver_id, value, settings = {}) {
        var data_cmd = [];
        var instant = 'instant' in settings ? !!settings.instant : true;
        this.pushDataToU8Array(data_cmd, 'accel' in settings ? settings.accel : 12000, 4); //acceralation (QPPS)
        this.pushDataToU8Array(data_cmd, 'speed' in settings ? settings.speed : 12000, 4); //speed (QPPS)
        this.pushDataToU8Array(data_cmd, 'decel' in settings ? settings.decel : 12000, 4); //decel (QPPS)
        this.pushDataToU8Array(data_cmd, value, 4); //position
        data_cmd.push(instant ? 0x01 : 0x00); //instant action

        return this.command(driver_id, DRIVEM2POSITION, data_cmd, this.bufferedOptions(instant));
    }


    //Position PID (commands 61/62): [D, P, I, MaxI, Deadzone, MinPos, MaxPos], gains scaled by 1024
    positionPIDCommand(driver_id, comm, settings) {
        var data_cmd = [];
        var kp = 'kp' in settings ? settings.kp * 1024 : 0x00010000;
        var ki = 'ki' in settings ? settings.ki * 1024 : 0x00008000;
        var kd = 'kd' in settings ? settings.kd * 1024 : 0x00004000;
        //'deadzoon' is the old misspelled key, still accepted
        var deadzone = 'deadzone' in settings ? settings.deadzone : ('deadzoon' in settings ? settings.deadzoon : 0);

        this.pushDataToU8Array(data_cmd, kd, 4);
        this.pushDataToU8Array(data_cmd, kp, 4);
        this.pushDataToU8Array(data_cmd, ki, 4);

        this.pushDataToU8Array(data_cmd, 'kiMax' in settings ? settings.kiMax : 0, 4);
        this.pushDataToU8Array(data_cmd, deadzone, 4);

        this.pushDataToU8Array(data_cmd, 'min' in settings ? settings.min : 0, 4);
        this.pushDataToU8Array(data_cmd, 'max' in settings ? settings.max : 0, 4);

        return this.command(driver_id, comm, data_cmd);
    }

    setM1PositionPID(driver_id, settings) {
        return this.positionPIDCommand(driver_id, SETM1POSPID, settings);
    }


    setM2PositionPID(driver_id, settings) {
        return this.positionPIDCommand(driver_id, SETM2POSPID, settings);
    }


    forwardM1(driver_id, speed) {
        return this.command(driver_id, M1FORWARD, this.getSpeedValue(speed));
    }


    forwardM2(driver_id, speed) {
        return this.command(driver_id, M2FORWARD, this.getSpeedValue(speed));
    }


    backwardM1(driver_id, speed) {
        return this.command(driver_id, M1BACKWARD, this.getSpeedValue(speed));
    }


    backwardM2(driver_id, speed) {
        return this.command(driver_id, M2BACKWARD, this.getSpeedValue(speed));
    }

    setM1DutyCycle(driver_id, duty_cycle) {
        const pwm = this.getPWMValue(duty_cycle);
        var data_cmd = [];
        this.pushDataToU8Array(data_cmd, pwm, 2);
        return this.command(driver_id, M1DUTY, data_cmd);
    }

    setM2DutyCycle(driver_id, duty_cycle) {
        const pwm = this.getPWMValue(duty_cycle);
        var data_cmd = [];
        this.pushDataToU8Array(data_cmd, pwm, 2);
        return this.command(driver_id, M2DUTY, data_cmd);
    }


    setM1Speed(driver_id, speed) {
        var data_cmd = [];
        this.pushDataToU8Array(data_cmd, speed, 4);
        return this.command(driver_id, M1SPEED, data_cmd);
    }

    setM2Speed(driver_id, speed) {
        var data_cmd = [];
        this.pushDataToU8Array(data_cmd, speed, 4);
        return this.command(driver_id, M2SPEED, data_cmd);
    }

    //stop commands jump ahead of queued reads and resolve once the controller acknowledges them
    stopM1(driver_id) {
        return this.command(driver_id, M1SPEED, [0, 0, 0, 0], { priority: true });
    }

    stopM2(driver_id) {
        return this.command(driver_id, M2SPEED, [0, 0, 0, 0], { priority: true });
    }

    stopBothMotors(driver_id) {
        this.cancelAllRemainingTask();
        return Promise.all([
            this.command(driver_id, M1FORWARD, 0, { priority: true }),
            this.command(driver_id, M2FORWARD, 0, { priority: true })
        ]);
    }

    //Velocity PID (commands 28/29): [D, P, I, QPPS], gains scaled by 65536
    velocityPIDCommand(driver_id, comm, settings) {
        var data_cmd = [];
        var kp = 'kp' in settings ? settings.kp * 65536 : 0x00010000;
        var ki = 'ki' in settings ? settings.ki * 65536 : 0x00008000;
        var kd = 'kd' in settings ? settings.kd * 65536 : 0x00004000;

        this.pushDataToU8Array(data_cmd, kd, 4);
        this.pushDataToU8Array(data_cmd, kp, 4);
        this.pushDataToU8Array(data_cmd, ki, 4);

        this.pushDataToU8Array(data_cmd, 'qpps' in settings ? settings.qpps : 3000, 4);

        return this.command(driver_id, comm, data_cmd);
    }

    setM1VelocityPID(driver_id, settings) {
        return this.velocityPIDCommand(driver_id, SETM1PID, settings);
    }

    setM2VelocityPID(driver_id, settings) {
        return this.velocityPIDCommand(driver_id, SETM2PID, settings);
    }

    //Read velocity PID (commands 55/56): reply [P, I, D, QPPS], in the same shape setMxVelocityPID takes
    async velocityPIDRead(driver_id, comm) {
        var data = await this.readData(driver_id, comm, 16, { raw: true });
        return {
            kp: data.readUInt32BE(0) / 65536,
            ki: data.readUInt32BE(4) / 65536,
            kd: data.readUInt32BE(8) / 65536,
            qpps: data.readUInt32BE(12)
        };
    }

    readM1VelocityPID(driver_id) {
        return this.velocityPIDRead(driver_id, READM1PID);
    }

    readM2VelocityPID(driver_id) {
        return this.velocityPIDRead(driver_id, READM2PID);
    }

    //Read position PID (commands 63/64): reply [P, I, D, MaxI, Deadzone, MinPos, MaxPos], in the shape setMxPositionPID takes
    async positionPIDRead(driver_id, comm) {
        var data = await this.readData(driver_id, comm, 28, { raw: true });
        return {
            kp: data.readUInt32BE(0) / 1024,
            ki: data.readUInt32BE(4) / 1024,
            kd: data.readUInt32BE(8) / 1024,
            kiMax: data.readUInt32BE(12),
            deadzone: data.readUInt32BE(16),
            min: data.readInt32BE(20),
            max: data.readInt32BE(24)
        };
    }

    readM1PositionPID(driver_id) {
        return this.positionPIDRead(driver_id, READM1POSPID);
    }

    readM2PositionPID(driver_id) {
        return this.positionPIDRead(driver_id, READM2POSPID);
    }


    speedAccelM1(driver_id, speed, accel = 5000) {
        var data_cmd = [];
        this.pushDataToU8Array(data_cmd, Math.abs(accel), 4); //acceleration is unsigned
        this.pushDataToU8Array(data_cmd, speed, 4);
        return this.command(driver_id, M1SPEEDACCEL, data_cmd);
    }


    speedAccelM2(driver_id, speed, accel = 5000) {
        var data_cmd = [];
        this.pushDataToU8Array(data_cmd, Math.abs(accel), 4); //acceleration is unsigned
        this.pushDataToU8Array(data_cmd, speed, 4);
        return this.command(driver_id, M2SPEEDACCEL, data_cmd);
    }


    setEncM1(driver_id, encoder) {
        var data_cmd = [];
        this.pushDataToU8Array(data_cmd, encoder, 4);
        return this.command(driver_id, SETM1ENCCOUNT, data_cmd);
    }


    setEncM2(driver_id, encoder) {
        var data_cmd = [];
        this.pushDataToU8Array(data_cmd, encoder, 4);
        return this.command(driver_id, SETM2ENCCOUNT, data_cmd);
    }

    resetEncoders(driver_id) {
        return this.command(driver_id, RESETENC);
    }

    async readVersion(driver_id) {
        //reply: up to 48 characters, then line feed (10), null (0) and CRC
        var data = await this.readData(driver_id, GETVERSION, 50, { terminate: 0, raw: true });
        return data.toString('latin1').replace(/[\r\n\0]+$/, '');
    }

    //command 14: both motors stop if no serial byte arrives within this time (100ms steps, 0 = off, max 25.5s)
    setSerialTimeout(driver_id, timeout_ms) {
        const value = clamp(Math.round(toFiniteNumber(timeout_ms, 'serial timeout') / 100), 0, 255);
        return this.command(driver_id, SETSERIALTIMEOUT, value);
    }

    async readSerialTimeout(driver_id) {
        var value = await this.readData(driver_id, GETSERIALTIMEOUT, 1);
        return value * 100; //ms
    }


    speedDistanceCommand(driver_id, comm, speed, distance, instant) {
        var data_cmd = [];

        this.pushDataToU8Array(data_cmd, speed, 4); //speed (QPPS)
        this.pushDataToU8Array(data_cmd, Math.abs(distance), 4); //distance is unsigned
        data_cmd.push(instant ? 0x01 : 0x00); //instant action

        return this.command(driver_id, comm, data_cmd, this.bufferedOptions(instant));
    }

    setM1SpeedDistance(driver_id, speed = 12000, distance = 12000, instant = true) {
        return this.speedDistanceCommand(driver_id, M1SPEEDDIST, speed, distance, instant);
    }

    setM2SpeedDistance(driver_id, speed = 12000, distance = 12000, instant = true) {
        return this.speedDistanceCommand(driver_id, M2SPEEDDIST, speed, distance, instant);
    }

    setM1SpeedTimeout(driver_id, speed, timeout = 2000, instant = true) {
        timeout = timeout / 1000;
        //timeout is in sec.
        let distance = timeout * Math.abs(speed);

        return this.setM1SpeedDistance(driver_id, speed, distance, instant);
    }

    setM2SpeedTimeout(driver_id, speed, timeout = 2000, instant = true) {
        timeout = timeout / 1000;
        //timeout is in sec.
        let distance = timeout * Math.abs(speed);

        return this.setM2SpeedDistance(driver_id, speed, distance, instant);
    }


    speedDistanceAccelCommand(driver_id, comm, speed, distance, accel, instant) {
        var data_cmd = [];

        this.pushDataToU8Array(data_cmd, Math.abs(accel), 4); //acceralation (QPPS), unsigned
        this.pushDataToU8Array(data_cmd, speed, 4); //speed (QPPS)
        this.pushDataToU8Array(data_cmd, Math.abs(distance), 4); //distance is unsigned
        data_cmd.push(instant ? 0x01 : 0x00); //instant action

        return this.command(driver_id, comm, data_cmd, this.bufferedOptions(instant));
    }

    setM1SpeedDistanceAccel(driver_id, speed = 1000, distance = 12000, accel = 500, instant = true) {
        return this.speedDistanceAccelCommand(driver_id, M1SPEEDACCELDIST, speed, distance, accel, instant);
    }

    setM2SpeedDistanceAccel(driver_id, speed = 1000, distance = 12000, accel = 500, instant = true) {
        return this.speedDistanceAccelCommand(driver_id, M2SPEEDACCELDIST, speed, distance, accel, instant);
    }

    setPinModes(driver_id, s3_mode = PinModesFlags.DEFAULT, s4_mode = PinModesFlags.DEFAULT, s5_mode = PinModesFlags.DEFAULT) {
        var data_cmd = [];
        data_cmd.push(s3_mode & 0xFF); //s3 mode
        data_cmd.push(s4_mode & 0xFF); //s4 mode
        data_cmd.push(s5_mode & 0xFF); //s5 mode

        return this.command(driver_id, SETPINFUNCTIONS, data_cmd);
    }


    //distance that keeps the motor at `speed` for about `timeout` ms (minimum 2s) including the ramp up
    speedAccelTimeoutDistance(speed, accel, timeout) {
        timeout = timeout / 1000;
        if (timeout < 2) timeout = 2;
        accel = Math.abs(accel);
        //timeout is in sec.
        let top_speed_require_time = accel > 0 ? Math.abs(speed) / accel : 0; //S
        top_speed_require_time = top_speed_require_time > timeout ? timeout : top_speed_require_time;
        let cons_speed_time = timeout - top_speed_require_time;
        if (cons_speed_time < 2) cons_speed_time = 2;
        return cons_speed_time * Math.abs(speed) + 0.5 * accel * top_speed_require_time ** 2;
    }

    setM1SpeedAccelTimeout(driver_id, speed, accel = 500, timeout = 3000, instant = true) {
        let distance = this.speedAccelTimeoutDistance(speed, accel, timeout);
        return this.setM1SpeedDistanceAccel(driver_id, speed, distance, Math.abs(accel), instant);
    }

    setM2SpeedAccelTimeout(driver_id, speed, accel = 500, timeout = 3000, instant = true) {
        let distance = this.speedAccelTimeoutDistance(speed, accel, timeout);
        return this.setM2SpeedDistanceAccel(driver_id, speed, distance, Math.abs(accel), instant);
    }

}


//add dynamic functions
const member_function = new Set(['readEncM1', 'readEncM2', 'readEncoders', 'readSpeedM1', 'readSpeedM2', 'readMainBatteryVoltage', 'readLogicBatteryVoltage', 'readPWMs', 'readM1VelocityPID', 'readM2VelocityPID', 'readM1PositionPID', 'readM2PositionPID', 'readCurrents', 'readTemp', 'readTemp2', 'readDriverStatus', 'readBufferLengths', 'getM1MaxCurrent', 'getM2MaxCurrent', 'getM1MinCurrent', 'getM2MinCurrent', 'setM1MaxCurrent', 'setM2MaxCurrent', 'setM1Position', 'setM2Position', 'setM1PositionPID', 'setM2PositionPID', 'forwardM1', 'forwardM2', 'backwardM1', 'backwardM2', 'stopBothMotors', 'setM1VelocityPID', 'setM2VelocityPID', 'speedAccelM1', 'speedAccelM2', 'setEncM1', 'setEncM2', 'readVersion', 'setSerialTimeout', 'readSerialTimeout', 'setM1SpeedDistanceAccel', 'setM2SpeedDistanceAccel', 'setM1SpeedAccelTimeout', 'setM2SpeedAccelTimeout', 'setM1SpeedDistance', 'setM2SpeedDistance', 'setM1SpeedTimeout', 'setM2SpeedTimeout', 'setM1Speed', 'setM2Speed', 'stopM1', 'stopM2', 'setM1DutyCycle', 'setM2DutyCycle', 'resetEncoders', 'setPinModes']);



const AUTO_DISCONNECT_TIMEOUT = 3000;

const CHANNEL_NUMBER_1 = 1;
const CHANNEL_NUMBER_2 = 2;

//commands that drive a channel cancel that channel's auto action (stopBothMotors is in both)
const auto_action_conflicts_channel1 = new Set(['setM1Position', 'forwardM1', 'backwardM1', 'stopBothMotors', 'speedAccelM1', 'setM1SpeedDistanceAccel', 'setM1SpeedAccelTimeout', 'setM1SpeedDistance', 'setM1SpeedTimeout', 'setM1Speed', 'stopM1', 'setM1DutyCycle']);

const auto_action_conflicts_channel2 = new Set(['setM2Position', 'forwardM2', 'backwardM2', 'stopBothMotors', 'speedAccelM2', 'setM2SpeedDistanceAccel', 'setM2SpeedAccelTimeout', 'setM2SpeedDistance', 'setM2SpeedTimeout', 'setM2Speed', 'stopM2', 'setM2DutyCycle']);


class ExactMotorDriver {

    motor_obj;
    driver_id;

    //generation changes on every stop/start; an auto action only keeps refreshing while its generation is current
    channel_auto_action = {
        [CHANNEL_NUMBER_1]: {
            thread: null, detector: null, generation: 0, tick_busy: false
        },
        [CHANNEL_NUMBER_2]: {
            thread: null, detector: null, generation: 0, tick_busy: false
        },
    };


    constructor(motor_obj) {
        if (!motor_obj) throw new Error('RoboClaw object is required to initialize ExactMotorDriver');
        if (motor_obj instanceof roboClaw == false) throw new Error('The provided driver is not an instance of roboClaw');

        this.motor_obj = motor_obj;

        //After a disconnect, never resume an auto action on reconnect.
        //The controller stops on its own once the last commanded distance runs out.
        motor_obj.onClose(() => {
            this.stopAutoProcess(CHANNEL_NUMBER_1);
            this.stopAutoProcess(CHANNEL_NUMBER_2);
        });
    }

    isConnected() {
        return this.motor_obj != null && this.motor_obj.isConnected();
    }

    setAddress = (driver_id) => {
        this.driver_id = driver_id;
    }

    stopAutoProcess(channel) {
        const state = this.channel_auto_action[channel];
        state.generation++; //an auto action still waiting for its first reply will not start refreshing
        clearInterval(state.thread);
        state.thread = null;
        clearTimeout(state.detector);
        state.detector = null;
    }

    checkWaitCancelAuto(channel) {
        //All commands share one FIFO queue, so a refresh that is already queued reaches the controller
        //before the caller's command. Cancelling now is enough to make sure nothing re-drives the motor later.
        this.stopAutoProcess(channel);
        return Promise.resolve(true);
    }

    async autoActionSpeedAccel(channel, speed, accel, timeout) {
        this.stopAutoProcess(channel);
        const state = this.channel_auto_action[channel];
        const generation = state.generation;
        const is_m1 = channel == CHANNEL_NUMBER_1;

        if (!timeout) timeout = AUTO_DISCONNECT_TIMEOUT;

        if (speed == 0) {
            await (is_m1 ? this.motor_obj.forwardM1(this.driver_id, 0) : this.motor_obj.forwardM2(this.driver_id, 0));
            return true;
        }

        //The refresh uses the same ramped command, so a motor still accelerating keeps ramping instead of jumping to full speed.
        const drive = (is_m1 ? this.motor_obj.setM1SpeedAccelTimeout : this.motor_obj.setM2SpeedAccelTimeout).bind(this.motor_obj);

        await drive(this.driver_id, speed, accel, timeout);

        if (state.generation !== generation) return true; //stopped or replaced while the first command was in flight

        state.thread = setInterval(async () => {
            if (state.generation !== generation || state.tick_busy) return;
            state.tick_busy = true;

            //If refreshes keep failing for `timeout` ms, stop refreshing: the motor halts when its last distance runs out.
            if (!state.detector) {
                state.detector = setTimeout(() => {
                    if (state.generation === generation) this.stopAutoProcess(channel);
                }, timeout);
            }

            try {
                await drive(this.driver_id, speed, accel, timeout);
                if (state.generation === generation) {
                    clearTimeout(state.detector);
                    state.detector = null;
                }
            }
            catch (err) {
                //keep the detector running
            }
            finally {
                state.tick_busy = false;
            }
        }, timeout / 2);

        return true;
    }

    //autoActionSpeedAccel cancels the previous auto action and queues its first command synchronously,
    //so a stop issued right after this call is always queued behind it
    setM1SpeedAccelAuto(speed, accel, timeout = 5000) {
        return this.autoActionSpeedAccel(CHANNEL_NUMBER_1, speed, accel, timeout);
    }

    setM2SpeedAccelAuto(speed, accel, timeout = 5000) {
        return this.autoActionSpeedAccel(CHANNEL_NUMBER_2, speed, accel, timeout);
    }

}


for (let prop of Object.getOwnPropertyNames(roboClaw.prototype)) {
    if (!member_function.has(prop)) continue;

    const conflicts_channel1 = auto_action_conflicts_channel1.has(prop);
    const conflicts_channel2 = auto_action_conflicts_channel2.has(prop);

    ExactMotorDriver.prototype[prop] = async function (...args) {
        if (!this.driver_id || !this.motor_obj) throw 'Driver ID is not defined or motor driver is not placed';

        //auto action stop for conflicts (checked separately: stopBothMotors conflicts with both channels)
        if (conflicts_channel1) this.stopAutoProcess(CHANNEL_NUMBER_1);
        if (conflicts_channel2) this.stopAutoProcess(CHANNEL_NUMBER_2);

        return this.motor_obj[prop](this.driver_id, ...args);
    };
}

module.exports = { serialSystem, tcpSerialDevice, uartSerialDevice, roboClaw, ExactMotorDriver, StatusFlags, PinModesFlags };
