//Read-only link check for a RoboClaw behind a TCP-to-serial bridge (eg. USR-M0).
//Asks every packet-serial address (128..135) for its firmware version and prints the raw bytes that come back.
//It sends read commands only, so no motor can move.
//Usage: node test/probe.js [host] [port]      eg. node test/probe.js 192.168.0.30 20130
const net = require('net');
const { roboClaw } = require('../lib/index.js');

const [host = '192.168.0.30', port = '20130'] = process.argv.slice(2);
const GETVERSION = 21;
const WAIT_PER_ADDRESS = 300; //ms

const hex = (bytes) => [...bytes].map((b) => b.toString(16).padStart(2, '0')).join(' ');
const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

const socket = net.connect(Number(port), host);
socket.setNoDelay(true);

let received = [];
socket.on('data', (data) => received.push(...data));
socket.on('error', (err) => {
    console.log(`Cannot reach ${host}:${port}: ${err.message}`);
    process.exit(1);
});

socket.on('connect', async () => {
    console.log(`Connected to ${host}:${port}. Asking addresses 128..135 for their version...\n`);
    await sleep(300);
    received = []; //ignore anything that was waiting in the bridge

    let answered = 0;
    let total = 0;
    for (let address = 128; address <= 135; address++) {
        received = [];
        socket.write(Buffer.from([address, GETVERSION])); //read commands are only [Address, Command]
        await sleep(WAIT_PER_ADDRESS);
        total += received.length;

        if (received.length == 0) {
            console.log(`${address}: no reply`);
            continue;
        }

        //version reply: text, line feed, 0, CRC16 (computed over the sent address and command too)
        const end = received.indexOf(0);
        const crc_ok = end != -1 && received.length >= end + 3 &&
            roboClaw.crc16([address, GETVERSION], received.slice(0, end + 1)) == ((received[end + 1] << 8) | received[end + 2]);
        const text = Buffer.from(received.slice(0, end == -1 ? received.length : end)).toString('latin1').trim();

        if (crc_ok) {
            answered++;
            console.log(`${address}: "${text}"`);
        }
        else console.log(`${address}: ${received.length} byte(s) with a bad CRC: ${hex(received)}`);
    }

    console.log('');
    if (answered > 0) console.log(`OK: ${answered} controller(s) answered.`);
    else if (total > 0) console.log('Bytes came back but none was a valid reply: the baud rate (or 8N1 framing) of the bridge and RoboClaw probably differ.');
    else console.log('Nothing came back at all. The bridge is reachable but the RoboClaw is not answering: check its packet serial mode/address, the baud rate on both sides, the S1/S2 wiring and the bridge work mode.');

    socket.destroy();
});
