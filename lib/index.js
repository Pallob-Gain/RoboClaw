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
//Bytes that arrive while no reply is expected (after a timeout, or after a reply was taken) are late replies or noise.
//Before the next packet, wait until the line has been silent this long and drop them, so they cannot be taken as its reply.
const LINE_QUIET_TIME = 20;
//...but never hold the queue longer than this for a line that keeps talking
const MAX_DRAIN_TIME = 300;
//After connecting, a serial bridge can still deliver bytes it received before the connection: wait for them once.
const CONNECT_SETTLE_TIME = 30;
//Keep at most this many received bytes while looking for a reply
const RECEIVE_BUFFER_LIMIT = 1024;
//RoboClaw acknowledges a write command with this single byte
const ACK = 0xFF;
//An acknowledgement that arrives together with other bytes (late replies, noise) is looked for once those bytes have had
//this long to complete: a late reply cut right after one of its 0xFF data bytes must not be taken as the acknowledgement.
const ACK_SETTLE_TIME = PACKET_RECOVERY_DELAY;
//...and while late replies are likely (after a timeout), this long: a reply can be split across TCP packets that arrive apart
const CAREFUL_ACK_SETTLE_TIME = 30;
//A reply that arrives behind other bytes is taken once the line has been quiet for LINE_QUIET_TIME (at most this long):
//if those bytes held a chance CRC match, the real reply that follows them is still the one taken.
const FRAME_SETTLE_MAX = 60;
//A line that carries only bytes that are not replies (noise) is not waited on for longer than this: waiting gains nothing.
const NOISE_DRAIN_TIME = 35;
//At most this many unrecognized bytes may come first, in front of late replies and the reply: the end of a reply that
//was cut when the receive buffer was cleared (or a little noise). More than that is noise, and a CRC match in it is not trusted.
const MAX_FRAGMENT = 51; //VERSION_MAX_LENGTH + 1
//For this long after a timeout or dropped bytes, late replies may still arrive: a lone 0xFF is then not taken as an
//acknowledgement at once, because it may be the first byte of a late reply.
const CAREFUL_WINDOW = 1000;
//Received bytes examined (and shown) in error messages
const DIAGNOSTIC_BYTES = 128;
//Elapsed time for timeouts and quiet-line waits: monotonic, so a clock adjustment cannot stall or shorten a wait
const monotonicNow = (typeof performance !== 'undefined' && performance && typeof performance.now === 'function')
    ? () => performance.now()
    : () => Date.now();
//Thrown by a request that has not been sent yet when a stop command is queued: it goes back behind the stop
const YIELD_TO_STOP = Symbol('yield to a queued stop');

//Reply payload lengths (CRC excluded) of the read commands this library sends, used to recognize a late reply
//to another command. GETVERSION (21) has a variable length and ends with 10, 0.
const REPLY_LENGTHS = new Map([
    [GETSERIALTIMEOUT, 1], [GETM1ENC, 5], [GETM2ENC, 5], [GETM1SPEED, 5], [GETM2SPEED, 5], [GETMBATT, 2], [GETLBATT, 2],
    [GETBUFFERS, 2], [GETPWMS, 4], [GETCURRENTS, 4], [READM1PID, 16], [READM2PID, 16], [READM1POSPID, 28], [READM2POSPID, 28],
    [GETENCODERS, 8], [GETTEMP, 2], [GETTEMP2, 2], [READSTATUS, 4], [GETM1MAXCURRENT, 8], [GETM2MAXCURRENT, 8],
]);
const VERSION_MAX_LENGTH = 50;

//Commands that drive a motor. A stop removes the queued ones for its motor, so they cannot drive it again after the stop.
const DRIVE_COMMANDS_MIXED = new Set([MIXEDFORWARD, MIXEDBACKWARD, MIXEDRIGHT, MIXEDLEFT, MIXEDFB, MIXEDLR, MIXEDDUTY, MIXEDSPEED,
    MIXEDSPEEDACCEL, MIXEDSPEEDDIST, MIXEDSPEEDACCELDIST, MIXEDSPEED2ACCEL, MIXEDSPEED2ACCELDIST, MIXEDDUTYACCEL, MIXEDSPEEDACCELDECCELPOS]);
const DRIVE_COMMANDS_M1 = new Set([M1FORWARD, M1BACKWARD, M17BIT, M1DUTY, M1SPEED, M1SPEEDACCEL, M1SPEEDDIST, M1SPEEDACCELDIST,
    M1DUTYACCEL, DRIVEM1POSITION, ...DRIVE_COMMANDS_MIXED]);
const DRIVE_COMMANDS_M2 = new Set([M2FORWARD, M2BACKWARD, M27BIT, M2DUTY, M2SPEED, M2SPEEDACCEL, M2SPEEDDIST, M2SPEEDACCELDIST,
    M2DUTYACCEL, DRIVEM2POSITION, ...DRIVE_COMMANDS_MIXED]);
const isDriveCommand = (comm) => DRIVE_COMMANDS_M1.has(comm) || DRIVE_COMMANDS_M2.has(comm);

const crcStep = (crc, byte) => {
    crc ^= (byte & 0xFF) << 8;
    for (let bit = 0; bit < 8; bit++) crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
    return crc & 0xFFFF;
};

//true if buf[start..data_end) followed by the two bytes at data_end is a reply to [address, comm] with a valid CRC
const replyCrcMatches = (buf, address, comm, start, data_end) => {
    if (start < 0 || data_end + 2 > buf.length) return false;
    let crc = crcStep(crcStep(0, address), comm);
    for (let i = start; i < data_end; i++) crc = crcStep(crc, buf[i]);
    return crc == (((buf[data_end] & 0xFF) << 8) | (buf[data_end + 1] & 0xFF));
};

//Find the reply to [address, comm] in received bytes that may also hold late replies to earlier packets.
//RoboClaw answers packets in order, so among the bytes received so far the reply to the packet just sent comes after
//anything older: the frame that ends last wins. (A late reply to the same command that only arrives after the next
//packet was sent cannot be told apart from that packet's reply: the protocol has no sequence numbers.)
//length: data bytes (fixed) or, with terminate, the most data bytes before the CRC (the last data byte is `terminate`).
//min_end, max_end: only look for frames that end after min_end (the bytes before it were searched already) and at or
//before max_end. Returns { start, end } with end just past the CRC, or null.
const findReplyFrame = (buf, address, comm, length, terminate = null, min_end = 0, max_end = buf.length) => {
    const n = Math.min(buf.length, max_end);
    if (terminate === null || terminate === undefined) {
        const size = length + 2;
        for (let end = n; end >= Math.max(size, min_end + 1); end--) {
            if (replyCrcMatches(buf, address, comm, end - size, end - 2)) return { start: end - size, end };
        }
        return null;
    }

    //terminated: try every start that can end after min_end; the frame that ends last wins
    let best = null;
    for (let start = Math.max(0, min_end - length - 1); start <= n - 3; start++) {
        const end = terminatedFrameEndAt(buf, address, comm, start, length, terminate);
        if (end > min_end && end <= n && (!best || end > best.end)) best = { start, end };
    }
    return best;
};

//End (just past the CRC) of a terminated reply to [address, comm] that starts at `start`, or -1.
//The data ends at the first terminator byte, so only that one is checked: zero bytes after a reply would otherwise keep
//extending a valid CRC (00 00 is the CRC of a frame followed by 00). A version reply ends with 10, 0; that is required
//unless the frame starts the received bytes, so a chance CRC match among late replies (often full of zeros) is not taken.
function terminatedFrameEndAt(buf, address, comm, start, length, terminate) {
    const need_line_feed = comm === GETVERSION && terminate === 0 && start > 0;
    let crc = crcStep(crcStep(0, address), comm);
    for (let data_end = start + 1; data_end <= Math.min(start + length, buf.length - 2); data_end++) {
        crc = crcStep(crc, buf[data_end - 1]);
        if (buf[data_end - 1] !== terminate) continue;
        if (need_line_feed && (data_end - start < 2 || buf[data_end - 2] !== 10)) return -1;
        return crc == (((buf[data_end] & 0xFF) << 8) | (buf[data_end + 1] & 0xFF)) ? data_end + 2 : -1;
    }
    return -1;
}

//Marks the bytes that belong to complete replies (valid CRC) to read commands of the given addresses.
//A 0xFF among them is a data or CRC byte of a late reply, not an acknowledgement.
const markReplies = (buf, addresses) => {
    const covered = new Uint8Array(buf.length);
    for (const address of addresses) {
        for (const [comm, length] of REPLY_LENGTHS) {
            for (let start = 0; start + length + 2 <= buf.length; start++) {
                if (replyCrcMatches(buf, address, comm, start, start + length)) covered.fill(1, start, start + length + 2);
            }
        }
        //version replies: text, 10, 0, CRC
        for (let nul = 1; nul + 3 <= buf.length; nul++) {
            if (buf[nul] !== 0 || buf[nul - 1] !== 10) continue;
            for (let start = Math.max(0, nul + 1 - VERSION_MAX_LENGTH); start < nul; start++) {
                if (replyCrcMatches(buf, address, GETVERSION, start, nul + 1)) {
                    covered.fill(1, start, nul + 3);
                    break;
                }
            }
        }
    }
    return covered;
};

//true if the last DIAGNOSTIC_BYTES received bytes hold a complete reply to a read command of one of the addresses
const holdsReply = (buf, addresses) => {
    const tail = buf.length > DIAGNOSTIC_BYTES ? buf.subarray(buf.length - DIAGNOSTIC_BYTES) : buf;
    return markReplies(tail, addresses).includes(1);
};

//Start of a complete reply (valid CRC) to a read command of one of the addresses that ends exactly at `end`, or -1
const replyEndingAt = (buf, end, addresses) => {
    for (const address of addresses) {
        for (const [comm, length] of REPLY_LENGTHS) {
            const start = end - length - 2;
            if (start >= 0 && replyCrcMatches(buf, address, comm, start, start + length)) return start;
        }
        //version: text, 10, 0, CRC
        if (end >= 4 && buf[end - 3] === 0 && buf[end - 4] === 10) {
            for (let start = Math.max(0, end - 2 - VERSION_MAX_LENGTH); start <= end - 4; start++) {
                if (replyCrcMatches(buf, address, GETVERSION, start, end - 2)) return start;
            }
        }
    }
    return -1;
};

//Explains the bytes in front of a reply or acknowledgement that starts at `end`. Walking back from it, they must be
//complete replies to read commands of the given addresses (and, with allow_acks, acknowledgements), down to at most
//max_fragment leading bytes: the end of a reply that was cut when the buffer was cleared. Returns { parts } (the number
//of replies and acknowledgements found), or null when unrecognized bytes remain (noise or corruption).
const explainFront = (buf, end, addresses, allow_acks, max_fragment) => {
    let e = end;
    let parts = 0;
    while (e > 0) {
        const start = replyEndingAt(buf, e, addresses);
        if (start >= 0) e = start;
        else if (allow_acks && buf[e - 1] === ACK) e--;
        else break;
        parts++;
    }
    return e <= max_fragment ? { parts } : null;
};

//true if buf[j] is part of a complete reply (valid CRC) to a read command of one of the addresses
const coveredByReply = (buf, j, addresses) => {
    for (const address of addresses) {
        for (const [comm, length] of REPLY_LENGTHS) {
            for (let start = Math.max(0, j - length - 1); start <= j && start + length + 2 <= buf.length; start++) {
                if (replyCrcMatches(buf, address, comm, start, start + length)) return true;
            }
        }
        //version frames (text, 10, 0, CRC) around j
        for (let nul = Math.max(1, j - 2); nul <= Math.min(buf.length - 3, j + VERSION_MAX_LENGTH); nul++) {
            if (buf[nul] !== 0 || buf[nul - 1] !== 10) continue;
            for (let start = Math.max(0, nul + 1 - VERSION_MAX_LENGTH); start <= Math.min(j, nul - 1); start++) {
                if (replyCrcMatches(buf, address, GETVERSION, start, nul + 1)) return true;
            }
        }
    }
    return false;
};

//Index of a write's acknowledgement among received bytes, or -1. RoboClaw answers in order, so the acknowledgement is the
//last 0xFF that is not part of a complete late reply. It counts if it is the last byte received, or if everything in front
//of it is recognized (late replies, acknowledgements; then what follows it is noise).
//strict (stops, and any write after its timeout): it must be the last byte AND everything in front of it complete late
//replies or acknowledgements. A stop is sent again rather than taken as acknowledged by a byte of noise or of a cut reply.
const findAck = (buf, addresses, strict) => {
    const lowest = Math.max(0, buf.length - DIAGNOSTIC_BYTES);
    for (let j = buf.length - 1; j >= lowest; j--) {
        if (buf[j] !== ACK || coveredByReply(buf, j, addresses)) continue;
        const last = j == buf.length - 1;
        if (strict) return last && explainFront(buf, j, addresses, true, 0) ? j : -1;
        return last || explainFront(buf, j, addresses, true, 0) ? j : -1;
    }
    return -1;
};

//true if the bytes are only complete replies to other read commands of `address` (or acknowledgements), and none to `comm`
const onlyRepliesToOthers = (buf, address, comm) => {
    const parts = splitReplies(buf, address);
    return parts.some((part) => part.comm != null) && parts.every((part) => (part.comm != null && part.comm !== comm) || part.ack);
};

//Split received bytes into the replies they hold, for error messages:
//[{ comm } for a complete reply to a read command, { ack: true } for a lone 0xFF, { unknown: count } for anything else]
const splitReplies = (buf, address) => {
    const parts = [];
    let unknown = 0;
    const flushUnknown = () => {
        if (unknown) parts.push({ unknown });
        unknown = 0;
    };
    for (let p = 0; p < buf.length;) {
        let size = 0;
        let comm = null;
        for (const [c, length] of REPLY_LENGTHS) {
            if (replyCrcMatches(buf, address, c, p, p + length)) {
                size = length + 2;
                comm = c;
                break;
            }
        }
        if (!size) {
            const end = terminatedFrameEndAt(buf, address, GETVERSION, p, VERSION_MAX_LENGTH, 0);
            if (end > 0) {
                size = end - p;
                comm = GETVERSION;
            }
        }
        if (size) {
            flushUnknown();
            parts.push({ comm });
            p += size;
        }
        else if (buf[p] === ACK) {
            flushUnknown();
            parts.push({ ack: true });
            p++;
        }
        else {
            unknown++;
            p++;
        }
    }
    flushUnknown();
    return parts;
};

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

    //what the packet in flight waits for: { kind: 'ack' | 'frame' | 'raw', address, comm, length, terminate, callback,
    //late (the timeout passed), check_timer }; null when nothing is expected
    receiver = null;
    last_receive_time = -Infinity; //monotonicNow() of the last received byte
    received_count = 0; //bytes received on this link so far
    careful_until = -Infinity; //late replies may still arrive until then (see CAREFUL_WINDOW)
    opening = null; //the open() in progress
    line_dirty = false; //bytes arrived while no reply was expected: wait for a quiet line before the next packet
    settle_after_connect = false;
    line_recovered = false; //a timed-out packet already waited for a quiet line
    link_epoch = 0; //changes whenever the link opens or closes: a request is never sent or repeated on a newer link
    addresses_used = new Set(); //controller addresses this link has sent to: their late replies are recognized
    //how long a request waits for its reply, in ms, unless it passes options.timeout; raise it for a link that delays
    //replies (a serial bridge over Wi-Fi): a reply that comes later than this can be taken for the next request's
    reply_timeout = COMM_TIMEOUT;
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
    //received bytes that were not the reply to the packet in flight (late replies, noise), dropped
    discarded_bytes = 0;
    //replies that arrived after the timeout but while the line settled, and still completed their packet
    late_replies = 0;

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

            this.link_epoch++;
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



    //Called on every received chunk (new_bytes: its length): hand the reply to the packet in flight over once it is complete.
    //Bytes in front of it (late replies to earlier packets) are skipped instead of being taken as the reply.
    dataStreamCheckerThread(new_bytes = this.RecivedData.length) {
        const receiver = this.receiver;
        if (!receiver) return;

        try {
            const buf = this.RecivedData;

            if (receiver.kind == 'ack') {
                //the usual case: the acknowledgement alone, while no late replies are expected
                if (buf.length == 1 && buf[0] === ACK && !this.lateRepliesLikely()) return this.takeAck(receiver, 0);
                //other bytes came too (late replies, noise, or a late reply cut right after one of its 0xFF data bytes), or
                //a lone 0xFF may be the first byte of a late reply: decide once the line has been quiet for a moment
                if (!receiver.check_timer && buf.lastIndexOf(ACK) >= 0) this.scheduleCheck(receiver, this.ackSettleTime());
                return;
            }

            if (receiver.kind == 'raw') {
                //CRC not checked (option crc: false): the first length + 2 bytes, or up to the terminator, as before
                const size = receiver.length + 2;
                let end = -1;
                if (buf.length >= size) end = size;
                else if (receiver.terminate !== null && buf.length >= 3 && buf[buf.length - 3] === receiver.terminate) end = buf.length;
                if (end < 0) return;
                const payload = buf.slice(0, end - 2);
                this.takeReply(0, end);
                receiver.callback(payload);
                return;
            }

            //only frames that end in the new bytes: anything ending earlier was found when it arrived
            const frame = findReplyFrame(buf, receiver.address, receiver.comm, receiver.length, receiver.terminate, buf.length - new_bytes);
            if (!frame) return; //not complete yet, or only late replies so far: keep waiting until the timeout
            //the usual case: the reply alone
            if (frame.start == 0 && frame.end == buf.length) return this.takeFrame(receiver, frame);
            //nothing recognized in front of it (at most a cut reply or a little noise): there is no late reply it could be
            const front = explainFront(buf, frame.start, this.addresses_used, true, MAX_FRAGMENT);
            if (front && front.parts == 0) return this.takeFrame(receiver, frame);
            //late replies came first: take the last reply once the line is quiet, so that a chance CRC match among them cannot
            //win over the real reply that follows them; a reply behind unrecognized bytes (noise) is not taken
            if (!receiver.check_timer) this.scheduleCheck(receiver, LINE_QUIET_TIME);
        }
        catch (err) {
            this.debugErr(err);
        }
    }

    scheduleCheck(receiver, wait) {
        if (receiver.check_since === undefined) receiver.check_since = monotonicNow();
        receiver.check_timer = setTimeout(() => {
            receiver.check_timer = null;
            if (this.receiver !== receiver) return;
            try {
                this.checkReceived(receiver, false);
            }
            catch (err) {
                this.debugErr(err);
            }
        }, wait);
    }

    //Decide on received bytes that hold more than the reply alone, once the line has been quiet for a moment (at most
    //FRAME_SETTLE_MAX after the first such bytes). final: the wait for the reply is over, decide now.
    checkReceived(receiver, final) {
        if (receiver.kind != 'ack' && receiver.kind != 'frame') return;
        if (!final) {
            const quiet_needed = receiver.kind == 'ack' ? this.ackSettleTime() : LINE_QUIET_TIME;
            const now = monotonicNow();
            const quiet_for = now - this.last_receive_time;
            const waited = now - receiver.check_since;
            if (quiet_for < quiet_needed && waited < FRAME_SETTLE_MAX) {
                return this.scheduleCheck(receiver, Math.max(1, Math.min(quiet_needed - quiet_for, FRAME_SETTLE_MAX - waited)));
            }
        }
        const buf = this.RecivedData;
        if (receiver.kind == 'ack') {
            const index = findAck(buf, this.addresses_used, receiver.late === true || receiver.priority === true);
            if (index >= 0) this.takeAck(receiver, index);
            return; //none yet: the next chunk looks again
        }
        const frame = this.findExplainedFrame(buf, receiver);
        if (frame) this.takeFrame(receiver, frame);
    }

    //The last reply to the receiver's [address, command] whose front is explained (see explainFront), or null
    findExplainedFrame(buf, receiver) {
        let max_end = buf.length;
        for (; ;) {
            const frame = findReplyFrame(buf, receiver.address, receiver.comm, receiver.length, receiver.terminate, 0, max_end);
            if (!frame) return null;
            if (explainFront(buf, frame.start, this.addresses_used, true, MAX_FRAGMENT)) return frame;
            max_end = frame.end - 1;
        }
    }

    //late replies may still arrive for a while (after a timeout, or once bytes were dropped)
    expectLateReplies() {
        this.careful_until = monotonicNow() + CAREFUL_WINDOW;
    }

    lateRepliesLikely() {
        return monotonicNow() < this.careful_until;
    }

    //how long the line must be quiet before an acknowledgement that came with other bytes is looked for
    ackSettleTime() {
        return this.lateRepliesLikely() ? CAREFUL_ACK_SETTLE_TIME : ACK_SETTLE_TIME;
    }

    takeAck(receiver, index) {
        this.takeReply(index, index + 1);
        receiver.callback(true);
    }

    takeFrame(receiver, frame) {
        const payload = this.RecivedData.slice(frame.start, frame.end - 2); //without the CRC
        this.takeReply(frame.start, frame.end);
        receiver.callback(payload);
    }

    //The reply is buf[start..end): count the other bytes as discarded and stop expecting a reply.
    //Bytes after the reply mean something else is still arriving: the next packet waits for a quiet line.
    takeReply(start, end) {
        const after = this.RecivedData.length - end;
        this.discarded_bytes += start + after;
        if (start + after > 0) this.expectLateReplies();
        if (after > 0) this.line_dirty = true;
        this.detachReceiver();
        this.clearReceiveBuffer();
    }

    //wait for the reply to the packet about to be sent
    expectReply(receiver) {
        this.detachReceiver();
        this.receiver = receiver;
    }

    //stop handing received bytes to the packet in flight; late bytes can no longer complete it
    detachReceiver() {
        const receiver = this.receiver;
        this.receiver = null;
        if (receiver && receiver.check_timer) {
            clearTimeout(receiver.check_timer);
            receiver.check_timer = null;
        }
    }

    //true if a stop command (priority request) is waiting at the front of the queue
    priorityWaiting() {
        return this.task_holder.length > 0 && !!this.task_holder[0].options.priority;
    }

    //a request that has not been sent yet goes back behind a stop that was queued meanwhile
    mustYield(task) {
        return !!task && !task.options.priority && this.priorityWaiting();
    }

    //Longest wait for a quiet line: a stop, and any request while a stop waits, wait only the packet timeout
    drainCap(task) {
        return (task && task.options.priority) || this.priorityWaiting() ? PACKET_RECOVERY_DELAY : MAX_DRAIN_TIME;
    }

    //Wait (at least min_wait) until no byte has arrived for LINE_QUIET_TIME. Stops sooner when done() returns true, when
    //drainCap(task) is reached, or once NOISE_DRAIN_TIME has passed and nothing received is a reply (noise).
    //started: when this wait began (a request that gave way to a stop keeps its earlier start, so it is not held longer)
    async waitWhileLineTalks(min_wait, task, done = () => false, started = monotonicNow()) {
        const first = started + min_wait - monotonicNow();
        if (first > 0) await delay(first);
        let checked_count = -1;
        let holds_reply = false;
        for (; ;) {
            if (done()) return;
            const now = monotonicNow();
            const waited = now - started;
            const quiet_for = now - this.last_receive_time;
            if (quiet_for >= LINE_QUIET_TIME) return;
            const cap = Math.max(min_wait, this.drainCap(task));
            if (waited >= cap) return;
            if (waited >= NOISE_DRAIN_TIME) {
                if (this.received_count != checked_count) {
                    checked_count = this.received_count;
                    holds_reply = holdsReply(this.RecivedData, this.addresses_used);
                }
                if (!holds_reply) return;
            }
            let next = Math.min(LINE_QUIET_TIME - quiet_for, cap - waited);
            if (waited < NOISE_DRAIN_TIME) next = Math.min(next, NOISE_DRAIN_TIME - waited);
            await delay(Math.max(1, Math.min(next, 5))); //look again soon: a stop may be queued meanwhile
        }
    }

    //Wait for a quiet line (see waitWhileLineTalks), then drop what arrived: after a timeout these are late replies to
    //the failed packet, and they must not be taken as the reply to the next one.
    async waitForQuietLine(min_wait = 0, task = null, done = () => false, started = monotonicNow()) {
        await this.waitWhileLineTalks(min_wait, task, done, started);
        if (this.RecivedData.length > 0) this.expectLateReplies();
        this.discarded_bytes += this.RecivedData.length;
        this.clearReceiveBuffer();
        this.line_dirty = false;
    }

    //For a timeout with bytes received: did enough arrive for a reply (so it is wrong), or was it cut short?
    replyLooksComplete(buf, length, terminate) {
        if (terminate === null || terminate === undefined) return buf.length >= length + 2;
        for (let i = 0; i + 2 < buf.length; i++) if (buf[i] === terminate) return true;
        return false;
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

    //For a missing or bad reply: show the bytes, and name the commands they are valid replies to, if any.
    //Replies to other commands are late replies (to packets that timed out) or misdirected ones; no match means corrupted or mixed bytes.
    //expected_length: data bytes the request expects, to tell a reply of the wrong length from a late one
    describeBadFrame(frame, expected_length = null) {
        if (!frame || frame.length == 0) return 'Received nothing.';
        //a long run of bytes: look at (and show) only its end
        const skipped = Math.max(0, frame.length - DIAGNOSTIC_BYTES);
        if (skipped) frame = frame.subarray(skipped);
        const bytes = (skipped ? `${skipped} earlier byte(s) … ` : '') + [...frame].map((b) => b.toString(16).padStart(2, '0')).join(' ');
        if (frame.length < 3) return `Received [${bytes}]: too few bytes for a reply.`;

        const address = this.lastCommandData[0];
        const payload = frame.slice(0, frame.length - 2);
        const crc = ((frame[frame.length - 2] & 0xFF) << 8) | (frame[frame.length - 1] & 0xFF);
        for (let cmd = 0; cmd < 256; cmd++) {
            if (roboClaw.crc16([address, cmd], payload) == crc) {
                if (cmd == this.lastCommandData[1] && expected_length != null && payload.length != expected_length) {
                    return `Received [${bytes}], which is a reply to ${roboClaw.getCommandName(cmd)} with ${payload.length} data byte(s) instead of ${expected_length}.`;
                }
                return `Received [${bytes}], which is a valid reply to ${roboClaw.getCommandName(cmd)}: a late or misdirected reply.`;
            }
        }

        const parts = splitReplies(frame, address);
        //command names in order, a run of the same command shown once with its count
        const replies = [];
        for (const part of parts) {
            if (part.comm == null) continue;
            const name = roboClaw.getCommandName(part.comm);
            const last = replies[replies.length - 1];
            if (last && last.name == name) last.count++;
            else replies.push({ name, count: 1 });
        }
        if (replies.length > 0) {
            const acks = parts.filter((part) => part.ack).length;
            const unknown = parts.reduce((sum, part) => sum + (part.unknown || 0), 0);
            const extra = [acks ? `${acks} acknowledgement(s)` : '', unknown ? `${unknown} unrecognized byte(s)` : ''].filter(Boolean).join(' and ');
            const list = replies.map(({ name, count }) => (count > 1 ? `${name} x${count}` : name)).join(', ');
            return `Received [${bytes}], which holds late replies to ${list}${extra ? ` and ${extra}` : ''}: replies to earlier packets that arrived after those timed out.`;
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

                    this.discarded_bytes += this.RecivedData.length;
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
        if (data == null || data.length == 0) return;
        const chunk = Buffer.isBuffer(data) ? data : Buffer.from(data);
        if (chunk.length == 0) return;
        this.last_receive_time = monotonicNow();
        this.received_count += chunk.length;
        //nothing expected: a late reply (to a packet that timed out) or noise; the next packet waits for a quiet line
        if (!this.receiver) {
            this.line_dirty = true;
            this.expectLateReplies();
        }

        this.RecivedData = Buffer.concat([this.RecivedData, chunk]);
        if (this.RecivedData.length > RECEIVE_BUFFER_LIMIT) {
            const drop = this.RecivedData.length - RECEIVE_BUFFER_LIMIT;
            this.discarded_bytes += drop;
            this.RecivedData = this.RecivedData.slice(drop);
        }
        this.dataStreamCheckerThread(Math.min(chunk.length, this.RecivedData.length));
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
        this.line_recovered = false;
        this.addresses_used.add(task.address & 0xFF); //late replies from this controller are recognized from now on
        await this.clearForMakingReady(); //clear buffer

        //Bytes arrived while no reply was expected (late replies to a packet that timed out), or the link just opened:
        //wait for the line to go quiet and drop them first. A stop (priority) waits no longer than the packet timeout,
        //and a request that is not a stop gives way to one that is queued meanwhile.
        if (this.settle_after_connect || this.line_dirty) {
            const min_wait = this.settle_after_connect ? CONNECT_SETTLE_TIME : 0;
            this.settle_after_connect = false;
            if (task.drain_since === undefined) task.drain_since = monotonicNow();
            await this.waitForQuietLine(min_wait, task, () => this.mustYield(task), task.drain_since);
            if (!this.connected_serial) throw 'Communication has not been established yet.';
        }
        if (task.epoch !== undefined && task.epoch !== this.link_epoch) {
            throw `The link was closed or reopened before ${roboClaw.getCommandName(task.comm & 0xFF)} was sent.`;
        }
        if (this.mustYield(task)) throw YIELD_TO_STOP;

        return new Promise((resolve, cancel) => {
            const { command_type, options } = task;
            const address = task.address & 0xFF;
            const comm = task.comm & 0xFF;
            const command_name = roboClaw.getCommandName(comm);
            const timeout = 'timeout' in options ? options.timeout : this.reply_timeout;
            const write_timeout = 'write_timeout' in options ? options.write_timeout : WRITE_TIMEOUT;

            let settled = false;
            let late = false; //the timeout passed: a reply now is a late one
            let timeout_timer = null;
            let write_timer = null;
            let receiver = null;

            const finish = (err, value) => {
                if (settled) return;
                settled = true;
                if (late && !err) this.late_replies++;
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

                    //accepted once the acknowledgement (0xFF) arrives, after any late replies to earlier packets
                    receiver = { kind: 'ack', address, comm, priority: !!options.priority, callback: () => finish(null, true) };
                }
                else {
                    const { length } = task;
                    const terminate_with = 'terminate' in options ? options.terminate : null;
                    this.debugMsg('Reading: ', command_name, length);

                    //replies to read commands carry a CRC; only a frame whose CRC matches this address and command is taken
                    const check_crc = 'crc' in options ? options.crc : true;
                    receiver = { kind: check_crc ? 'frame' : 'raw', address, comm, length, terminate: terminate_with, callback: (data) => {
                        if (terminate_with === null && data.length < length) {
                            return finish(`Data length ${data.length} is insufficient; ${length} is needed for ${command_name}!`);
                        }

                        if (options.raw) return finish(null, data);

                        let datacc = 0;
                        for (let i = 0; i < length; i++) {
                            datacc = (datacc << 8) | (data[i] & 0xFF);
                        }
                        finish(null, datacc);
                    } };
                }
                this.expectReply(receiver);
                task.drain_since = undefined; //sent: a later attempt waits for a quiet line afresh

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

                    timeout_timer = setTimeout(() => (async () => {
                        //The reply is late. Keep listening while the line settles (at least the 10ms packet timeout, then until
                        //no byte has arrived for LINE_QUIET_TIME): a late reply to this very packet still completes it, which is
                        //better than sending it again (a write would be carried out twice); a late acknowledgement counts only
                        //behind recognized replies, not behind noise. Anything else is dropped with the line, so it is never
                        //taken as the reply to the next packet. A stop, or any request while a stop waits, waits only 15ms.
                        late = true;
                        receiver.late = true;
                        this.expectLateReplies();
                        await this.waitWhileLineTalks(PACKET_RECOVERY_DELAY, task, () => settled);
                        if (!settled && this.receiver === receiver) this.checkReceived(receiver, true);
                        if (settled) return; //a late reply completed the packet

                        //"nothing at all" points at wiring, baud rate, mode or address; "cut short" at timing or noise;
                        //enough bytes but no valid reply among them: late replies to other packets, or corruption
                        const received = this.RecivedData;
                        const tail = received.length > DIAGNOSTIC_BYTES ? received.subarray(received.length - DIAGNOSTIC_BYTES) : received;
                        this.discarded_bytes += received.length;
                        this.clearReceiveBuffer();
                        this.line_dirty = false;
                        this.line_recovered = true;
                        if (received.length == 0) {
                            return finish(`${command_name} is not responding within ${timeout}ms (no reply at all: check the address, baud rate, packet serial mode and S1/S2 wiring).`);
                        }
                        if (command_type) {
                            return finish(`${command_name} is not responding within ${timeout}ms (no acknowledgement). ${this.describeBadFrame(received)}`);
                        }
                        if (onlyRepliesToOthers(tail, address, comm)) {
                            return finish(`${command_name} is not responding within ${timeout}ms (only replies to other packets arrived). ${this.describeBadFrame(received, task.length)}`);
                        }
                        if (this.replyLooksComplete(tail, task.length, 'terminate' in options ? options.terminate : null)) {
                            return finish(`CRC mismatch for ${command_name}! ${this.describeBadFrame(received, task.length)}`);
                        }
                        finish(`${command_name} is not responding within ${timeout}ms (reply cut short: ${received.length} byte(s) arrived).`);
                    })().catch((err) => finish(err)), timeout);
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
                const task = this.task_holder.shift();
                if (task.epoch === undefined) task.epoch = this.link_epoch; //the link this request is for
                if (task.tried === undefined) task.tried = 0;

                //Buffered motion commands (Buffer argument 0) are not repeated: if only the 0xFF
                //acknowledgement was lost, a repeat would queue the same move twice on the controller.
                const attempts = task.options.retry === false ? 1 : TASK_TRY_AMOUNT;

                while (task.tried < attempts) {
                    try {
                        const process_result = await this.task_processing_sys(task);
                        task.accept(process_result);
                        break; //no try any more
                    }
                    catch (err) {
                        if (err === YIELD_TO_STOP) { //not sent: a stop goes first
                            //a drive command for the motor the stop is for is dropped, as if it had still been queued
                            if (this.stopCoversDrive(task)) task.reject('Task got cancelled');
                            else this.queueBehindStops(task);
                            break;
                        }
                        task.tried++;
                        this.debugErr(`Task failed on attempt ${task.tried}:`, err);
                        this.failed_attempts++;
                        this.last_failed_attempt = { error: String(err && err.message ? err.message : err), at: Date.now() };

                        //A timeout has already waited for the line to go quiet and dropped what arrived. After any other failure,
                        //let RoboClaw drop a partial packet (10ms packet timeout) and drop whatever arrives until the line is quiet,
                        //so it cannot be taken as the reply to the next packet. A stop, or any request while a stop waits, waits only 15ms.
                        if (this.line_recovered) this.line_recovered = false;
                        else await this.waitForQuietLine(PACKET_RECOVERY_DELAY, task);

                        if (task.tried >= attempts || !this.connected_serial || task.epoch !== this.link_epoch) {
                            task.reject(err);
                            break;
                        }
                        //a stop was queued while this request failed: the stop goes first
                        if (this.mustYield(task)) {
                            //a drive command is not repeated after a stop for its motor: it would drive the motor again
                            if (this.stopCoversDrive(task)) task.reject(err);
                            else this.queueBehindStops(task);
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

    //put a task right behind the queued stop commands (priority tasks), ahead of everything else
    queueBehindStops(task) {
        const index = this.task_holder.findIndex((queued) => !queued.options.priority);
        if (index == -1) this.task_holder.push(task);
        else this.task_holder.splice(index, 0, task);
    }

    //true if `task` is a drive command and a queued stop (priority drive command) for the same controller drives the same motor
    stopCoversDrive(task) {
        const comm = task.comm & 0xFF;
        if (!task.command_type || !isDriveCommand(comm)) return false;
        return this.task_holder.some((queued) => {
            if (!queued.options.priority || !queued.command_type || (queued.address & 0xFF) != (task.address & 0xFF)) return false;
            const stop = queued.comm & 0xFF;
            return (DRIVE_COMMANDS_M1.has(stop) && DRIVE_COMMANDS_M1.has(comm)) || (DRIVE_COMMANDS_M2.has(stop) && DRIVE_COMMANDS_M2.has(comm));
        });
    }

    //Remove the queued drive commands for a motor (`drives`: DRIVE_COMMANDS_M1 or DRIVE_COMMANDS_M2) of one controller:
    //a stop goes ahead of them, and they must not drive the motor again after it.
    cancelQueuedDrives(address, drives) {
        for (let i = this.task_holder.length - 1; i >= 0; i--) {
            const queued = this.task_holder[i];
            if (queued.options.priority || !queued.command_type || (queued.address & 0xFF) != (address & 0xFF)) continue;
            if (!drives.has(queued.comm & 0xFF)) continue;
            this.task_holder.splice(i, 1);
            queued.reject('Task got cancelled');
        }
    }

    insertTaskToQueue(task) {
        //stop commands go ahead of queued requests, after any earlier priority task
        if (task.options.priority) this.queueBehindStops(task);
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
        //a second call while the link is opening shares the first one
        if (this.opening) return this.opening;
        const opening = this.openLink();
        this.opening = opening;
        const done = () => {
            if (this.opening === opening) this.opening = null;
        };
        opening.then(done, done);
        return opening;
    }

    openLink() {
        return new Promise((resolve, reject) => {

            var serial_open_monitor = setTimeout(() => {
                this.serialSystem.close(new Error('Serial Connect Timeout'));
                reject('Serial Connect Timeout');
            }, 20000);


            this.serialSystem.open(async (err) => {
                let epoch;
                try {
                    clearTimeout(serial_open_monitor);
                    if (err) {
                        return reject(err);
                    }
                    this.connected_serial = this.serialSystem;
                    epoch = ++this.link_epoch;
                    //a serial bridge may still deliver bytes from before this connection: the first packet waits for them
                    this.settle_after_connect = true;
                    this.line_dirty = false;

                    this.start_listening();
                    await Promise.all(this.connectCallback.map((callback) => callback()));
                    resolve(this.connected_serial);
                }
                catch (e) {
                    if (epoch === undefined || epoch === this.link_epoch) this.stop_listening(); //not a newer connection's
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
            this.link_epoch++;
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
        var data = await this.readData(driver_id, READSTATUS, 4, { raw: true, timeout: Math.max(200, this.reply_timeout) });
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

    //Stop commands jump ahead of queued requests and resolve once the controller acknowledges them.
    //Drive commands for that motor that are still queued are cancelled, so they cannot drive it again after the stop.
    stopM1(driver_id) {
        const stop = this.command(driver_id, M1SPEED, [0, 0, 0, 0], { priority: true });
        this.cancelQueuedDrives(driver_id, DRIVE_COMMANDS_M1);
        return stop;
    }

    stopM2(driver_id) {
        const stop = this.command(driver_id, M2SPEED, [0, 0, 0, 0], { priority: true });
        this.cancelQueuedDrives(driver_id, DRIVE_COMMANDS_M2);
        return stop;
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
        //A refresh that is already queued is either sent before the caller's drive command (same queue, in order) or,
        //for a stop, removed from the queue by it. Cancelling now is enough to make sure nothing re-drives the motor later.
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

    //autoActionSpeedAccel cancels the previous auto action and queues its first command synchronously, so a stop issued
    //right after this call either cancels that command while it is unsent (this call then rejects with 'Task got cancelled')
    //or is sent after it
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
