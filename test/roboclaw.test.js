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
    const bus = { packets: [], sentAt: [], hangWrites: 0 };
    const serial = new serialSystem();
    serial.onOpen(async () => true);
    serial.onWrite((data, cb) => {
        const packet = [...data];
        bus.packets.push(packet);
        bus.sentAt.push(Date.now());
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
        24: (packet) => (++calls == 1 ? { chunks: [[0x00, 0xF0, 0x12, 0x34]] } : withCrc(packet.slice(0, 2), [0x00, 0xF0])),
    });
    assert.equal(await rc.readMainBatteryVoltage(ADDRESS), '24.00');
    assert.equal(bus.packets.length, 2);
    assert.equal(rc.failed_attempts, 1, 'the retried attempt is counted');
    assert.match(rc.last_failed_attempt.error, /CRC mismatch for GETMBATT! Received \[00 f0 12 34\].*not a valid reply/);
});

test('a reply with the wrong number of data bytes is not taken, and the message says so', async () => {
    const { rc } = await makeRig({ 24: [0x00, 0xF0, 0x00, 0x00] }); //4 data bytes, GETMBATT has 2
    await assert.rejects(rc.readData(ADDRESS, 24, 2, { retry: false }), /reply to GETMBATT with 4 data byte\(s\) instead of 2/);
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
    await exact.stopM1(); //the first packet after connecting waits for the link to settle
    const started = exact.setM1SpeedAccelAuto(500, 500, 400);
    await sleep(2); //first command is on the bus, reply not yet received
    await exact.stopM1();
    await started;
    await sleep(700);

    const stopIndex = commandsOf(bus).lastIndexOf(35);
    assert.deepEqual(commandsOf(bus).slice(stopIndex + 1).filter((cmd) => cmd == 41 || cmd == 44), [], 'no M1 drive command after the stop');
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
    await rc.readEncM1(ADDRESS); //the first packet after connecting waits for the link to settle
    const before = bus.packets.length;
    const reads = [rc.readEncM1(ADDRESS)];
    await sleep(1); //the first read is on the wire
    reads.push(rc.readEncM1(ADDRESS), rc.readEncM1(ADDRESS));
    const stop = rc.stopM1(ADDRESS);
    await Promise.all([...reads, stop]);
    assert.deepEqual(commandsOf(bus).slice(before), [16, 35, 16, 16], 'the read already on the wire finishes first');
});

test('a stop also goes ahead of a request that is still waiting for a quiet line', async () => {
    const { rc, bus } = await makeRig({ 16: [0, 0, 0, 1, 0] });
    //right after connecting, the first read waits for the link to settle before it is sent
    const read = rc.readEncM1(ADDRESS);
    const stop = rc.stopM1(ADDRESS);
    await Promise.all([read, stop]);
    assert.deepEqual(commandsOf(bus), [35, 16]);
    assert.equal(rc.failed_attempts, 0);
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

//---- late replies: bytes that are not the reply to the packet in flight must never be taken as its reply ----

const u32 = (v) => [(v >>> 24) & 0xFF, (v >>> 16) & 0xFF, (v >>> 8) & 0xFF, v & 0xFF];
const lateTemp = (address = ADDRESS) => withCrc([address, 82], [0x01, 0x0B]); //a complete late reply to GETTEMP

test('the exact bytes from a CHRIV connect failure are skipped and the version that follows them is read', async () => {
    //tail of a version reply, then late replies to GETM1SPEED, GETM1ENC, GETM2SPEED, GETM2ENC, GETCURRENTS, GETTEMP, READSTATUS (address 129)
    const captured = Buffer.from(('2e 34 2e 38 0a 00 3a e8 00 00 00 00 00 82 5c ff ff c3 73 80 ab 35 00 00 00 00 00 c7 fc ff ff c3 73 80 ' +
        'ee 95 00 00 00 00 37 3f 01 0b 19 78 03 00 00 01 49 e1').split(' ').map((h) => parseInt(h, 16)));
    assert.equal(captured.length, 52);
    const text = 'USB Roboclaw 2x30A v4.4.8';
    const { rc } = await makeRig({
        21: (packet) => ({ chunks: [[...captured], withCrc([129, 21], [...Buffer.from(text), 10, 0])] }),
    });
    assert.equal(await rc.readVersion(129), text);
    assert.equal(rc.failed_attempts, 0);
    assert.equal(rc.discarded_bytes, 52);
});

test('a late reply to another command in front of the reply is skipped', async () => {
    const { rc } = await makeRig({
        16: () => ({ chunks: [withCrc([ADDRESS, 18], [0, 0, 0, 7, 0]), withCrc([ADDRESS, 16], [0, 0, 0x01, 0x02, 0])] }),
    });
    assert.equal(await rc.readEncM1(ADDRESS), 0x0102);
    assert.equal(rc.failed_attempts, 0);
    assert.equal(rc.discarded_bytes, 7);
});

test('late bytes in front of an acknowledgement are skipped', async () => {
    const tail = [0x2E, 0x34, 0x2E, 0x38, 0x0A, 0x00, 0x3A, 0xE8]; //end of a version reply whose start was dropped earlier
    const { rc } = await makeRig({ 0: () => ({ chunks: [[...tail, ...withCrc([ADDRESS, 82], [0x01, 0x0B])], [0xFF]] }) });
    assert.equal(await rc.command(ADDRESS, 0, 10, { retry: false }), true);
    assert.equal(rc.failed_attempts, 0);
});

test('a late reply whose CRC ends in 0xFF is not taken as the acknowledgement', async () => {
    let value = 0;
    while ((roboClaw.crc16([ADDRESS, 16], [...u32(value), 0x80]) & 0xFF) != 0xFF) value++;
    const late = withCrc([ADDRESS, 16], [...u32(value), 0x80]);
    let acked = false;
    const { serial, rc, bus } = await makeRig({ 0: () => ({ chunks: [late] }) });
    await rc.stopM1(ADDRESS); //the first packet after connecting waits for the link to settle
    const result = rc.command(ADDRESS, 0, 10, { retry: false }).then((r) => { acked = true; return r; });
    while (bus.packets.at(-1)[1] != 0) await sleep(1);
    await sleep(30); //the late reply has arrived
    assert.equal(acked, false, 'the 0xFF at the end of the late reply must not complete the write');
    serial.dataUpdate(Buffer.from([0xFF])); //now the acknowledgement
    assert.equal(await result, true);
    assert.equal(rc.discarded_bytes, late.length);
});

test('after a timeout, bytes that arrive before the next packet are dropped', async () => {
    let rig;
    let calls = 0;
    rig = await makeRig({
        24: () => {
            if (++calls > 1) return [0x00, 0xF1];
            //no reply in time; late replies to other packets trickle in from 110 to 170ms
            const late = Buffer.from(withCrc([ADDRESS, 82], [0x01, 0x0B]));
            for (let t = 110; t <= 170; t += 10) setTimeout(() => rig.serial.dataUpdate(late), t);
            return null;
        },
    });
    await assert.rejects(rig.rc.readData(ADDRESS, 24, 2, { retry: false }), /not responding within 100ms \(only replies to other packets arrived\).*late replies to GETTEMP x7/);
    assert.equal(await rig.rc.readData(ADDRESS, 24, 2, { retry: false }), 0x00F1);
    const gap = rig.bus.sentAt[1] - rig.bus.sentAt[0];
    assert.ok(gap >= 185, `the next packet went out ${gap}ms after the first, before the late bytes stopped`);
    assert.equal(rig.rc.discarded_bytes, 7 * 4);
});

test('a reply that arrives just after the timeout still completes its packet instead of a resend', async () => {
    let rig;
    rig = await makeRig({
        24: (packet) => {
            setTimeout(() => rig.serial.dataUpdate(Buffer.from(withCrc(packet.slice(0, 2), [0x00, 0xF0]))), 108);
            return null;
        },
        0: () => {
            setTimeout(() => rig.serial.dataUpdate(Buffer.from([0xFF])), 108);
            return null;
        },
    });
    assert.equal(await rig.rc.readData(ADDRESS, 24, 2), 0x00F0);
    assert.equal(await rig.rc.command(ADDRESS, 0, 10), true);
    assert.deepEqual(commandsOf(rig.bus), [24, 0], 'nothing was sent twice');
    assert.equal(rig.rc.late_replies, 2);
    assert.equal(rig.rc.failed_attempts, 0);
});

test('bytes that arrive while nothing is expected delay the next packet until the line is quiet', async () => {
    const { serial, rc, bus } = await makeRig();
    const junk = lateTemp();
    const startedAt = Date.now();
    const timer = setInterval(() => serial.dataUpdate(Buffer.from(junk)), 5);
    setTimeout(() => clearInterval(timer), 60);
    await sleep(2);
    assert.equal(await rc.command(ADDRESS, 0, 10, { retry: false }), true);
    assert.ok(bus.sentAt.at(-1) - startedAt >= 60, 'sent only after the junk stopped');
    assert.ok(rc.discarded_bytes >= junk.length);
});

test('bytes a bridge delivers right after connecting are dropped before the first packet', async () => {
    const { serial, rc, bus } = await makeRig();
    //makeRig just opened the link; stale bytes from before the connection arrive a moment later
    const openedAt = Date.now();
    let staleAt = 0;
    setTimeout(() => { staleAt = Date.now(); serial.dataUpdate(Buffer.from([0x00, 0x00, 0x12])); }, 10);
    assert.equal(await rc.command(ADDRESS, 0, 10, { retry: false }), true);
    assert.ok(staleAt > 0 && bus.sentAt[0] >= staleAt, 'the first packet went out before the stale bytes arrived');
    assert.ok(bus.sentAt[0] - openedAt >= 25, 'the first packet waits for the link to settle');
    assert.equal(rc.discarded_bytes, 3);
});

test('normal traffic never waits for a quiet line', async () => {
    const { rc } = await makeRig({ 16: [0, 0, 0, 1, 0] });
    await rc.readEncM1(ADDRESS); //the first packet after connecting settles once
    let drains = 0;
    const original = rc.waitForQuietLine.bind(rc);
    rc.waitForQuietLine = (...args) => { drains++; return original(...args); };
    for (let i = 0; i < 20; i++) {
        await rc.readEncM1(ADDRESS);
        await rc.stopM1(ADDRESS);
    }
    assert.equal(drains, 0);
    assert.equal(rc.discarded_bytes, 0);
});

test('a stop is not held back long by a line that keeps talking', async () => {
    const { serial, rc, bus } = await makeRig();
    await rc.stopM1(ADDRESS);
    const timer = setInterval(() => serial.dataUpdate(Buffer.from([0x12])), 4);
    await sleep(10);
    const before = bus.packets.length;
    const asked = Date.now();
    await rc.stopM1(ADDRESS).catch(() => { }); //its acknowledgement arrives inside noise, so it may be sent again
    clearInterval(timer);
    assert.ok(bus.sentAt[before] - asked < 80, `stop waited ${bus.sentAt[before] - asked}ms`);
});

//---- stops, acknowledgements and waits (review of the late-reply handling) ----

test('a stop is not held back by a request that fails on a line full of late replies', async () => {
    let rig;
    let reads = 0;
    let timer = null;
    rig = await makeRig({
        16: () => (++reads == 1 ? null : [0, 0, 0, 1, 0]),
        35: () => { clearInterval(timer); return [0xFF]; }, //RoboClaw sends the late replies before the stop's acknowledgement
    });
    await rig.rc.stopM1(ADDRESS); //the first packet after connecting waits for the link to settle
    timer = setInterval(() => rig.serial.dataUpdate(Buffer.from(lateTemp())), 8);
    const read = rig.rc.readEncM1(ADDRESS);
    await sleep(20);
    const asked = Date.now();
    await rig.rc.stopM1(ADDRESS);
    const stopSent = rig.bus.sentAt[commandsOf(rig.bus).lastIndexOf(35)];
    clearInterval(timer);
    assert.equal(await read, 1);
    assert.ok(stopSent - asked < 150, `the stop went out ${stopSent - asked}ms after it was asked for`);
    assert.deepEqual(commandsOf(rig.bus).slice(1), [16, 35, 16], 'the failed read is tried again after the stop');
});

test('a drive command that fails is not sent again after a stop for the same controller', async () => {
    const { rc, bus } = await makeRig({ 0: null });
    await rc.stopM1(ADDRESS);
    const drive = rc.forwardM1(ADDRESS, 50).then(() => 'acknowledged', (e) => String(e));
    await sleep(20);
    await rc.stopM1(ADDRESS);
    assert.match(await drive, /M1FORWARD is not responding/);
    assert.deepEqual(commandsOf(bus).slice(1), [0, 35], 'the drive command was not repeated after the stop');
});

test('a stop removes the queued drive commands for its motor', async () => {
    const { rc, bus } = await makeRig({ 16: [0, 0, 0, 1, 0] });
    await rc.readEncM1(ADDRESS);
    const before = bus.packets.length;
    const outcome = (promise) => promise.then(() => 'done', (e) => String(e));
    const read = outcome(rc.readEncM1(ADDRESS));
    await sleep(1); //the read is on the wire
    const m1 = outcome(rc.forwardM1(ADDRESS, 50));
    const m2 = outcome(rc.forwardM2(ADDRESS, 50));
    const m1speed = outcome(rc.setM1Speed(ADDRESS, 100));
    const read2 = outcome(rc.readEncM1(ADDRESS));
    const stop = outcome(rc.stopM1(ADDRESS));
    assert.deepEqual(await Promise.all([read, m1, m2, m1speed, read2, stop]),
        ['done', 'Task got cancelled', 'done', 'Task got cancelled', 'done', 'done']);
    assert.deepEqual(commandsOf(bus).slice(before), [16, 35, 4, 16]);
});

test('a late reply cut right after one of its 0xFF bytes is not taken as the acknowledgement', async () => {
    const { serial, rc, bus } = await makeRig({ 0: null });
    await rc.stopM1(ADDRESS);
    let acked = false;
    const result = rc.command(ADDRESS, 0, 10, { retry: false }).then((r) => { acked = true; return r; });
    while (bus.packets.at(-1)[1] != 0) await sleep(1);
    const speed = withCrc([ADDRESS, 18], [0, 0, 0, 0, 0]);
    const enc = withCrc([ADDRESS, 16], [0xFF, 0xFF, 0xC3, 0x73, 0x80]); //encoder -15501, from the CHRIV capture
    serial.dataUpdate(Buffer.from([...speed, enc[0]])); //cut right after the first 0xFF
    await sleep(3);
    serial.dataUpdate(Buffer.from(enc.slice(1)));
    await sleep(30);
    assert.equal(acked, false, 'a data byte of the late reply must not complete the write');
    serial.dataUpdate(Buffer.from([0xFF]));
    assert.equal(await result, true);
    assert.equal(rc.discarded_bytes, speed.length + enc.length);
});

test('a late reply from another controller whose CRC ends in 0xFF is not taken as the acknowledgement', async () => {
    const OTHER = 129;
    let value = 0;
    while ((roboClaw.crc16([OTHER, 16], [...u32(value), 0]) & 0xFF) != 0xFF) value++;
    const late = withCrc([OTHER, 16], [...u32(value), 0]);
    const { serial, rc, bus } = await makeRig({ 0: null, 16: [0, 0, 0, 1, 0] });
    await rc.readEncM1(OTHER); //this link talks to two controllers
    let acked = false;
    const result = rc.command(ADDRESS, 0, 10, { retry: false }).then((r) => { acked = true; return r; });
    while (bus.packets.at(-1)[1] != 0) await sleep(1);
    serial.dataUpdate(Buffer.from(late));
    await sleep(30);
    assert.equal(acked, false);
    serial.dataUpdate(Buffer.from([0xFF]));
    assert.equal(await result, true);
});

test('an acknowledgement followed by a noise byte in the same chunk is accepted', async () => {
    const { rc, bus } = await makeRig({ 0: { chunks: [[0xFF, 0x00]] } });
    assert.equal(await rc.command(ADDRESS, 0, 10), true);
    assert.deepEqual(commandsOf(bus), [0], 'sent once');
    assert.equal(rc.failed_attempts, 0);
});

test('after the timeout, an 0xFF behind noise is not taken as the acknowledgement', async () => {
    let rig;
    rig = await makeRig({ 0: () => { setTimeout(() => rig.serial.dataUpdate(Buffer.from([0x12, 0xFF])), 105); return null; } });
    await assert.rejects(rig.rc.command(ADDRESS, 0, 10, { retry: false }), /no acknowledgement/);
});

test('after the timeout, an acknowledgement behind late replies still completes the write', async () => {
    let rig;
    rig = await makeRig({ 0: () => { setTimeout(() => rig.serial.dataUpdate(Buffer.from([...lateTemp(), 0xFF])), 105); return null; } });
    assert.equal(await rig.rc.command(ADDRESS, 0, 10, { retry: false }), true);
    assert.equal(rig.rc.late_replies, 1);
});

test('zero bytes after a version reply are not read as part of the version', async () => {
    const text = 'USB Roboclaw 2x30A v4.4.8';
    const { rc } = await makeRig({ 21: (packet) => ({ chunks: [[...withCrc(packet.slice(0, 2), [...Buffer.from(text), 10, 0]), 0, 0, 0]] }) });
    assert.equal(await rc.readVersion(ADDRESS), text);
});

test('late replies from an idle robot are not read as the version', async () => {
    //7 complete late replies (mostly zeros) that hold a chance CRC match ending in 0, found by the review's fuzzing
    const junk = Buffer.from('00f1641c0000000100b16d000000d88041ba0000000000c7fc00000000c21c0000000000c7fc0000016e808781', 'hex');
    const text = 'USB Roboclaw 2x30A v4.4.8';
    const { rc } = await makeRig({ 21: (packet) => ({ chunks: [[...junk], withCrc(packet.slice(0, 2), [...Buffer.from(text), 10, 0])] }) });
    assert.equal(await rc.readVersion(129), text);
});

test('a line that only carries noise does not hold the next packet for long', async () => {
    let timer = null;
    const { serial, rc, bus } = await makeRig({ 0: () => { clearInterval(timer); return [0xFF]; } }); //the noise stops when the packet goes out
    await rc.command(ADDRESS, 0, 10);
    timer = setInterval(() => serial.dataUpdate(Buffer.from([0x12, 0x34, 0x56])), 5);
    await sleep(12);
    const asked = Date.now();
    const result = await rc.command(ADDRESS, 0, 10, { retry: false }).catch((e) => e);
    clearInterval(timer);
    assert.equal(result, true);
    assert.ok(bus.sentAt.at(-1) - asked < 100, `sent ${bus.sentAt.at(-1) - asked}ms after it was asked for`);
});

test('a clock adjustment during a wait does not stall the queue', async () => {
    const { serial, rc } = await makeRig({ 24: [0x00, 0xF0] });
    await rc.readMainBatteryVoltage(ADDRESS);
    const realNow = Date.now;
    serial.dataUpdate(Buffer.from(lateTemp())); //the next packet waits for a quiet line
    Date.now = () => realNow() - 60000; //the clock is set back a minute
    try {
        const asked = realNow();
        assert.equal(await rc.readData(ADDRESS, 24, 2), 0x00F0);
        assert.ok(realNow() - asked < 200, `took ${realNow() - asked}ms`);
    }
    finally {
        Date.now = realNow;
    }
});

test('a request still waiting to be sent when the link is reopened is not sent on the new link', async () => {
    const { serial, rc, bus } = await makeRig();
    await rc.command(ADDRESS, 0, 10);
    const timer = setInterval(() => serial.dataUpdate(Buffer.from(lateTemp())), 5); //the next packet waits for a quiet line
    await sleep(12);
    const before = bus.packets.length;
    const pending = rc.command(ADDRESS, 0, 20).then(() => 'sent', (e) => String(e));
    await sleep(20);
    serial.close();
    await rc.open();
    clearInterval(timer);
    assert.match(await pending, /closed or reopened before M1FORWARD was sent/);
    assert.equal(bus.packets.length, before, 'nothing was sent');
});

test('reply_timeout sets how long requests wait for their reply', async () => {
    let rig;
    rig = await makeRig({
        24: (packet) => {
            setTimeout(() => rig.serial.dataUpdate(Buffer.from(withCrc(packet.slice(0, 2), [0x00, 0xF0]))), 180);
            return null;
        },
    });
    rig.rc.reply_timeout = 250;
    assert.equal(await rig.rc.readData(ADDRESS, 24, 2), 0x00F0);
    assert.equal(rig.rc.failed_attempts, 0);
    assert.equal(rig.rc.late_replies, 0);
});

test('a drive command queued right before a stop for its motor is never sent after the stop', async () => {
    const { rc, bus } = await makeRig();
    await rc.stopM1(ADDRESS);
    const before = bus.packets.length;
    //same tick: the drive is taken off the queue but not sent yet when the stop arrives
    const drive = rc.forwardM1(ADDRESS, 100).then(() => 'sent', (e) => String(e));
    const other = rc.forwardM2(ADDRESS, 50).then(() => 'sent', (e) => String(e));
    await rc.stopM1(ADDRESS);
    assert.equal(await drive, 'Task got cancelled');
    assert.equal(await other, 'sent', 'a stop for M1 leaves the M2 command alone');
    assert.deepEqual(commandsOf(bus).slice(before), [35, 4], 'only the stop and the M2 command went out');
});

test('a failed M2 command is retried after a stop for M1', async () => {
    let calls = 0;
    const { rc, bus } = await makeRig({ 36: () => (++calls == 1 ? null : [0xFF]) });
    await rc.stopM1(ADDRESS);
    const drive = rc.setM2Speed(ADDRESS, 500);
    await sleep(20);
    const stop = rc.stopM1(ADDRESS);
    assert.equal(await drive, true);
    await stop;
    assert.deepEqual(commandsOf(bus).slice(1), [36, 35, 36]);
});

test('late replies that trickle in with 0xFF data bytes do not acknowledge a lost write', async () => {
    const { serial, rc, bus } = await makeRig({ 0: null });
    await rc.stopM1(ADDRESS);
    const result = rc.command(ADDRESS, 0, 10, { retry: false }).then(() => 'acknowledged', (e) => String(e));
    while (bus.packets.at(-1)[1] != 0) await sleep(1);
    //late replies to reads of a motor turning backwards, one byte every 2ms (a slow serial link)
    const late = [...withCrc([ADDRESS, 18], [0, 0, 0, 0, 0]), ...withCrc([ADDRESS, 16], [0xFF, 0xFF, 0xC3, 0x73, 0x80])];
    for (const byte of late) {
        serial.dataUpdate(Buffer.from([byte]));
        await sleep(2);
    }
    assert.match(await result, /no acknowledgement/);
});

test('an 0xFF inside noise does not acknowledge a lost write', async () => {
    const { rc } = await makeRig({ 0: { chunks: [[0x3C, 0xFF, 0x81]] } });
    await assert.rejects(rc.command(ADDRESS, 0, 10, { retry: false }), /no acknowledgement/);
});

test('a stop whose acknowledgement comes behind noise is sent again rather than trusted', async () => {
    let calls = 0;
    const { rc, bus } = await makeRig({ 35: () => (++calls == 2 ? { chunks: [[0x12, 0xFF]] } : [0xFF]) });
    await rc.stopM1(ADDRESS);
    assert.equal(await rc.stopM1(ADDRESS), true);
    assert.deepEqual(commandsOf(bus), [35, 35, 35]);
});

test('after a timeout, a late reply that starts with 0xFF and arrives byte by byte is not taken as the acknowledgement', async () => {
    let rig;
    rig = await makeRig({ 0: null, 16: null });
    await rig.rc.stopM1(ADDRESS);
    await assert.rejects(rig.rc.readData(ADDRESS, 16, 5, { retry: false }), /not responding/); //late replies may follow now
    const result = rig.rc.command(ADDRESS, 0, 10, { retry: false }).then(() => 'acknowledged', (e) => String(e));
    while (rig.bus.packets.at(-1)[1] != 0) await sleep(1);
    for (const byte of withCrc([ADDRESS, 16], [0xFF, 0xFF, 0xC3, 0x73, 0x80])) { //the late encoder reply
        rig.serial.dataUpdate(Buffer.from([byte]));
        await sleep(3);
    }
    assert.match(await result, /no acknowledgement/);
});

test('a reply behind a long run of noise is not trusted', async () => {
    const noise = new Array(60).fill(0x12);
    const { rc } = await makeRig({ 24: (packet) => ({ chunks: [[...noise, ...withCrc(packet.slice(0, 2), [0x00, 0xF0])]] }) });
    await assert.rejects(rc.readData(ADDRESS, 24, 2, { retry: false }), /GETMBATT/);
});

test('two overlapping open() calls share one connection', async () => {
    const serial = new serialSystem();
    serial.onOpen(async () => { await sleep(10); return true; });
    serial.onWrite((data, cb) => {
        cb(null);
        const packet = [...data];
        if (packet[1] == 16) setTimeout(() => serial.dataUpdate(Buffer.from(withCrc(packet.slice(0, 2), [0, 0, 0, 9, 0]))), 3);
    });
    const rc = new roboClaw(serial);
    let inits = 0;
    rc.onConnect(async () => { inits++; await rc.readEncM1(ADDRESS); });
    const [a, b] = await Promise.all([rc.open(), rc.open()]);
    assert.equal(a, b);
    assert.equal(inits, 1);
    assert.equal(await rc.readEncM1(ADDRESS), 9);
});
