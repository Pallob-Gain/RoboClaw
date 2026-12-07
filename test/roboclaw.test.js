//Hardware-free tests: a fake serial bus answers like a RoboClaw (user manual rev 5.7, firmware 4.1.34+).
//Run with: npm test
const test = require('node:test');
const assert = require('node:assert/strict');

const { serialSystem, roboClaw, ExactMotorDriver } = require('../lib/index.js');

const ADDRESS = 128;
const READ_COMMANDS = new Set([15, 16, 17, 18, 19, 21, 24, 25, 47, 48, 49, 55, 56, 63, 64, 78, 82, 83, 90, 135, 136]);

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

const withCrc = (request, payload) => {
    const crc = roboClaw.crc16(request, payload);
    return [...payload, (crc >> 8) & 0xFF, crc & 0xFF];
};

//replies[cmd]: payload array for reads, null for "no reply", or a function (packet) => reply.
//A reply is an array of bytes, or { chunks: [[...], [...]] } to deliver it in pieces.
async function makeRig(replies = {}) {
    const bus = { packets: [], hangWrites: 0 };
    const serial = new serialSystem();
    serial.onOpen(async () => true);
    serial.onWrite((data, cb) => {
        const packet = [...data];
        bus.packets.push(packet);
        if (bus.hangWrites > 0) { //the transport never reports this write as finished
            bus.hangWrites--;
            return;
        }
        cb(null);

        const cmd = packet[1];
        let reply = cmd in replies ? replies[cmd] : (READ_COMMANDS.has(cmd) ? null : [0xFF]);
        if (typeof reply == 'function') reply = reply(packet);
        if (reply == null) return;
        if (Array.isArray(reply) && READ_COMMANDS.has(cmd)) reply = withCrc(packet.slice(0, 2), reply);

        const chunks = Array.isArray(reply) ? [reply] : reply.chunks;
        chunks.forEach((chunk, i) => setTimeout(() => serial.dataUpdate(Buffer.from(chunk)), 5 + i * 3));
    });

    const rc = new roboClaw(serial);
    await rc.open();
    const exact = new ExactMotorDriver(rc);
    exact.setAddress(ADDRESS);
    return { serial, rc, exact, bus };
}

const commandsOf = (bus) => bus.packets.map((packet) => packet[1]);

test('crc16 is CRC-16/XMODEM as in the manual', () => {
    assert.equal(roboClaw.crc16(Buffer.from('123456789')), 0x31C3);
});

test('read commands are sent as [address, command] only', async () => {
    const { rc, bus } = await makeRig({ 16: [0, 0, 0x01, 0x02, 0x00] });
    assert.equal(await rc.readEncM1(ADDRESS), 0x0102);
    assert.deepEqual(bus.packets[0], [ADDRESS, 16]);
});

test('write commands end with a valid CRC', async () => {
    const { rc, bus } = await makeRig();
    await rc.forwardM1(ADDRESS, 50);
    const packet = bus.packets[0];
    assert.deepEqual(packet.slice(0, 3), [ADDRESS, 0, 64]);
    const crc = roboClaw.crc16(packet.slice(0, 3));
    assert.deepEqual(packet.slice(3), [(crc >> 8) & 0xFF, crc & 0xFF]);
});

test('a reply with a bad CRC is retried', async () => {
    let calls = 0;
    const { rc, bus } = await makeRig({
        24: (packet) => (++calls == 1 ? [0x00, 0xF0, 0x00, 0x00] : withCrc(packet.slice(0, 2), [0x00, 0xF0])),
    });
    assert.equal(await rc.readMainBatteryVoltage(ADDRESS), '24.00');
    assert.equal(bus.packets.length, 2);
    assert.equal(rc.failed_attempts, 1, 'the retried attempt is counted');
    assert.match(rc.last_failed_attempt.error, /CRC mismatch for GETMBATT! Received \[00 f0 00 00\].*not a valid reply/);
});

test('a CRC error names the command the stray bytes belong to', async () => {
    const payload = [0, 0, 0x17, 0x6E, 0, 0, 0x17, 0x6E];
    const { rc } = await makeRig({ 136: () => ({ chunks: [withCrc([ADDRESS, 135], payload)] }) }); //an M1 reply to an M2 request
    await assert.rejects(rc.readData(ADDRESS, 136, 8, { raw: true, retry: false }), /valid reply to GETM1MAXCURRENT: a late or misdirected reply/);
});

test('status decodes the full 32-bit word with the rev 5.7 bit layout', async () => {
    const { rc } = await makeRig({ 90: [0x00, 0x08, 0x00, 0x01] }); //Main Voltage Low Warning + E-Stop
    assert.equal(await rc.readDriverStatus(ADDRESS), 0x00080001);

    const status = await rc.readDriverStatus(ADDRESS, true);
    assert.deepEqual(status.map((s) => s.data), ['E-Stop', 'Main Battery Low Warning']);
    assert.deepEqual(roboClaw.getStatus(0), [{ flag: 0, data: 'System Normal', type: 'success' }]);
});

test('readVersion handles a reply that arrives in pieces', async () => {
    const text = 'USB Roboclaw 2x60AHV v4.4.5';
    const { rc } = await makeRig({
        21: (packet) => {
            const reply = withCrc(packet.slice(0, 2), [...Buffer.from(text), 10, 0]);
            return { chunks: [reply.slice(0, 10), reply.slice(10)] };
        },
    });
    assert.equal(await rc.readVersion(ADDRESS), text);
});

test('stopM1 returns a promise that resolves once the controller acknowledges it', async () => {
    const { rc, bus } = await makeRig();
    const result = rc.stopM1(ADDRESS);
    assert.ok(result instanceof Promise);
    assert.equal(await result, true);
    assert.deepEqual(bus.packets[0].slice(0, 6), [ADDRESS, 35, 0, 0, 0, 0]);
});

test('a stop sent right after starting auto mode keeps the motor stopped', async () => {
    const { exact, bus } = await makeRig();
    const started = exact.setM1SpeedAccelAuto(500, 500, 400).catch(() => {});
    await exact.stopBothMotors();
    const stopIndex = bus.packets.length;
    await started;
    await sleep(700); //auto refresh would run every 200ms

    const after = commandsOf(bus).slice(stopIndex);
    assert.deepEqual(after.filter((cmd) => cmd == 41 || cmd == 44), [], 'no M1 drive command after the stop');
});

test('a stop sent while auto mode is waiting for its first reply keeps the motor stopped', async () => {
    const { exact, bus } = await makeRig();
    const started = exact.setM1SpeedAccelAuto(500, 500, 400);
    await sleep(2); //first command is on the bus, reply not yet received
    await exact.stopM1();
    const stopIndex = bus.packets.length;
    await started;
    await sleep(700);

    assert.deepEqual(commandsOf(bus).slice(stopIndex).filter((cmd) => cmd == 41 || cmd == 44), []);
});

test('stopBothMotors also cancels the M2 auto action', async () => {
    const { exact, bus } = await makeRig();
    await exact.setM2SpeedAccelAuto(500, 500, 400);
    await sleep(50);
    await exact.stopBothMotors();
    const stopIndex = bus.packets.length;
    await sleep(700);

    assert.deepEqual(commandsOf(bus).slice(stopIndex).filter((cmd) => cmd == 42 || cmd == 45), []);
});

test('auto mode keeps refreshing with the ramped command until stopped', async () => {
    const { exact, bus } = await makeRig();
    await exact.setM1SpeedAccelAuto(500, 500, 400);
    await sleep(500);
    exact.stopAutoProcess(1);
    const drives = commandsOf(bus).filter((cmd) => cmd == 44);
    assert.ok(drives.length >= 2, `expected refreshes, got ${drives.length}`);
    assert.deepEqual(commandsOf(bus).filter((cmd) => cmd == 41), [], 'refresh must not skip the acceleration ramp');
});

test('a write that never completes does not stall the queue', async () => {
    const { rc, bus } = await makeRig();
    bus.hangWrites = 1;
    assert.equal(await rc.command(ADDRESS, 0, 10, { write_timeout: 50 }), true); //second attempt succeeds
    assert.equal(await rc.stopM1(ADDRESS), true);

    bus.hangWrites = 1;
    await assert.rejects(rc.command(ADDRESS, 0, 10, { write_timeout: 50, retry: false }), /did not complete/);
    assert.equal(rc.process_task_is_busy, false);
});

test('buffered moves are sent once; instant moves are retried', async () => {
    const { rc, bus } = await makeRig({ 41: null });
    await assert.rejects(rc.setM1SpeedDistance(ADDRESS, 100, 1000, false), /not responding.*no reply at all/);
    assert.equal(commandsOf(bus).filter((cmd) => cmd == 41).length, 1);

    await assert.rejects(rc.setM1SpeedDistance(ADDRESS, 100, 1000, true), /not responding/);
    assert.equal(commandsOf(bus).filter((cmd) => cmd == 41).length, 1 + 3);
});

test('a reply that stops halfway is reported differently from no reply', async () => {
    const { rc } = await makeRig({ 24: { chunks: [[0x00]] } }); //1 byte instead of 2 data bytes + CRC
    await assert.rejects(rc.readMainBatteryVoltage(ADDRESS), /reply cut short: 1 byte/);
});

test('stop commands go ahead of queued reads', async () => {
    const { rc, bus } = await makeRig({ 16: [0, 0, 0, 1, 0] });
    const reads = [rc.readEncM1(ADDRESS), rc.readEncM1(ADDRESS), rc.readEncM1(ADDRESS)];
    const stop = rc.stopM1(ADDRESS);
    await Promise.all([...reads, stop]);
    assert.deepEqual(commandsOf(bus), [16, 35, 16, 16]);
});

test('drive values are clamped and invalid numbers are rejected', async () => {
    const { rc, bus } = await makeRig();
    await rc.setM1DutyCycle(ADDRESS, 150);
    assert.deepEqual(bus.packets.at(-1).slice(2, 4), [0x7F, 0xFF]);
    await rc.setM1DutyCycle(ADDRESS, -150);
    assert.deepEqual(bus.packets.at(-1).slice(2, 4), [0x80, 0x01]); //-32767
    await rc.forwardM1(ADDRESS, -50);
    assert.equal(bus.packets.at(-1)[2], 0);
    await rc.forwardM1(ADDRESS, 200);
    assert.equal(bus.packets.at(-1)[2], 127);

    assert.throws(() => rc.setM1Position(ADDRESS, NaN), TypeError);
    assert.throws(() => rc.setM1Speed(ADDRESS, 2 ** 40), RangeError);
});

test('max current is converted to 10mA units without float truncation', async () => {
    const { rc, bus } = await makeRig();
    await rc.setM1MaxCurrent(ADDRESS, 2.01); //2.01 * 100 = 200.99999999999997 in floating point
    assert.deepEqual(bus.packets.at(-1).slice(2, 10), [0, 0, 0, 201, 0, 0, 0, 0]);
});

test('position PID sends the deadzone for both motors (old "deadzoon" key still works)', async () => {
    const { rc, bus } = await makeRig();
    for (const pid of ['setM1PositionPID', 'setM2PositionPID']) {
        await rc[pid](ADDRESS, { kp: 1, ki: 0, kd: 0, deadzone: 10 });
        assert.deepEqual(bus.packets.at(-1).slice(18, 22), [0, 0, 0, 10], `${pid} deadzone`);
        await rc[pid](ADDRESS, { kp: 1, ki: 0, kd: 0, deadzoon: 7 });
        assert.deepEqual(bus.packets.at(-1).slice(18, 22), [0, 0, 0, 7], `${pid} deadzoon`);
    }
});

test('PID settings read back in the same shape they are written', async () => {
    const u32 = (value) => [(value >>> 24) & 0xFF, (value >>> 16) & 0xFF, (value >>> 8) & 0xFF, value & 0xFF];
    const { rc } = await makeRig({
        55: [...u32(2 * 65536), ...u32(65536 / 2), ...u32(0), ...u32(2600)], //P, I, D, QPPS
        63: [...u32(110 * 1024), ...u32(4 * 1024), ...u32(4000 * 1024), ...u32(33), ...u32(10), ...u32(-5), ...u32(38880)],
    });
    assert.deepEqual(await rc.readM1VelocityPID(ADDRESS), { kp: 2, ki: 0.5, kd: 0, qpps: 2600 });
    assert.deepEqual(await rc.readM1PositionPID(ADDRESS), { kp: 110, ki: 4, kd: 4000, kiMax: 33, deadzone: 10, min: -5, max: 38880 });
});

test('logic battery and duty cycle readings', async () => {
    const { rc } = await makeRig({ 25: [0, 120], 48: [0x40, 0x00, 0xC0, 0x00] }); //12.0V; +16384, -16384
    assert.equal(await rc.readLogicBatteryVoltage(ADDRESS), '12.00');
    assert.deepEqual(await rc.readPWMs(ADDRESS), [50, -50]);
});

test('serial timeout uses 100ms units', async () => {
    const { rc, bus } = await makeRig({ 15: [5] });
    await rc.setSerialTimeout(ADDRESS, 1000);
    assert.deepEqual(bus.packets.at(-1).slice(0, 3), [ADDRESS, 14, 10]);
    assert.equal(await rc.readSerialTimeout(ADDRESS), 500);
});

test('closing from a close callback does not recurse', async () => {
    const { serial, rc } = await makeRig();
    let closes = 0;
    serial.onClose(() => {
        closes++;
        serial.close();
    });
    serial.close();
    assert.equal(closes, 1);
    assert.equal(rc.isConnected(), false);
});

test('writing without a transport reports an error instead of hanging', async () => {
    const serial = new serialSystem();
    await new Promise((resolve) => serial.write(Buffer.from([1]), (err) => {
        assert.match(String(err), /write method/);
        resolve();
    }));
});
