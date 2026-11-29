'use strict';

// ROS diagnostics: the table in lib/diagnostics.js and the ros2-diagnostics node.

const assert = require('assert');
const helper = require('node-red-node-test-helper');
const { DiagnosticsTable, levelName, parseFilter } = require('../lib/diagnostics');
const { MockRosbridge } = require('./mock-rosbridge');

const NODES = ['connection', 'diagnostics'].map((n) => require(`../nodes/ros2-${n}.js`));

helper.init(require.resolve('node-red'));

const delay = (ms) => new Promise((r) => setTimeout(r, ms));

async function until(fn, timeout = 2000, what = 'condition') {
    const end = Date.now() + timeout;
    while (Date.now() < end) {
        if (fn()) return;
        await delay(10);
    }
    throw new Error(`timed out waiting for ${what}`);
}

function collect(node) {
    const msgs = [];
    node.on('input', (msg) => msgs.push(msg));
    return msgs;
}

const status = (name, level, message = '', extra = {}) => ({ level, name, message, hardware_id: '', values: [], ...extra });

describe('diagnostics', function () {
    describe('DiagnosticsTable', function () {
        it('reads the level byte in every shape rosbridge sends it', function () {
            assert.deepStrictEqual([0, 1, 2, 3].map(levelName), ['ok', 'warn', 'error', 'stale']);
            assert.strictEqual(levelName('1'), 'warn');
            assert.strictEqual(levelName('\u0002'), 'error');
            assert.strictEqual(levelName(Buffer.from([1]).toString('base64')), 'warn');
            assert.strictEqual(levelName(Buffer.from([3])), 'stale');
            // unreadable must not look fine
            assert.deepStrictEqual([undefined, null, 7, 'nonsense', {}].map(levelName), Array(5).fill('error'));
        });

        it('keeps the latest status per component and reports changes', function () {
            const table = new DiagnosticsTable();
            const first = table.update([
                status('motor: left', 0, 'running', { hardware_id: 'm1', values: [{ key: 'temp', value: '41.5' }] }),
                status('camera', 1, 'low frame rate')
            ], 1000);
            assert.deepStrictEqual(first[0], {
                name: 'motor: left', level: 'ok', message: 'running', hardwareId: 'm1', values: { temp: '41.5' }, previous: null, changed: true
            });
            assert.strictEqual(first[1].level, 'warn');

            const second = table.update([status('motor: left', 0, 'running'), status('camera', 2, 'no image')], 2000);
            assert.deepStrictEqual(second.map((r) => [r.name, r.previous, r.level, r.changed]), [
                ['motor: left', 'ok', 'ok', false],
                ['camera', 'warn', 'error', true]
            ]);
            const summary = table.summary();
            assert.strictEqual(summary.level, 'error');
            assert.deepStrictEqual(summary.counts, { ok: 1, warn: 0, error: 1, stale: 0 });
            assert.deepStrictEqual(summary.components.map((c) => c.name), ['camera', 'motor: left']);
        });

        it('filters by name and hardware id and ignores broken entries', function () {
            assert.deepStrictEqual(parseFilter(' Motor , /camera,, '), ['motor', '/camera']);
            const table = new DiagnosticsTable({ filter: 'motor, lidar-7' });
            const reports = table.update([
                status('Motor: left', 0), status('camera', 2), status('scanner', 0, '', { hardware_id: 'LIDAR-7' }),
                null, 'text', status('', 2)
            ]);
            assert.deepStrictEqual(reports.map((r) => r.name), ['Motor: left', 'scanner']);
            assert.deepStrictEqual(table.update(undefined), []);
        });

        it('marks components that went quiet as stale, once, and takes them back', function () {
            const table = new DiagnosticsTable({ staleAfter: 5000 });
            table.update([status('motor', 0, 'running'), status('camera', 0)], 1000);
            table.update([status('camera', 0)], 4000);
            assert.deepStrictEqual(table.sweep(5999), []);
            const stale = table.sweep(6000);
            assert.deepStrictEqual(stale.map((r) => [r.name, r.previous, r.level, r.changed]), [['motor', 'ok', 'stale', true]]);
            assert.strictEqual(stale[0].message, 'no update for 5 s (was ok: running)');
            assert.deepStrictEqual(table.sweep(7000), []);
            assert.strictEqual(table.summary().level, 'stale');
            const back = table.update([status('motor', 0, 'running')], 8000);
            assert.deepStrictEqual([back[0].previous, back[0].level, back[0].changed], ['stale', 'ok', true]);
        });

        it('gives a fresh grace period after a connection loss and never goes stale without a limit', function () {
            const table = new DiagnosticsTable({ staleAfter: 5000 });
            table.update([status('motor', 0)], 1000);
            table.touch(60000);
            assert.deepStrictEqual(table.sweep(64000), []);
            assert.strictEqual(table.sweep(65000).length, 1);
            const forever = new DiagnosticsTable();
            forever.update([status('motor', 0)], 1000);
            assert.deepStrictEqual(forever.sweep(1e9), []);
        });
    });

    describe('ros2-diagnostics', function () {
        let mock;
        let components; // first output
        let summaries;  // second output

        before(async function () {
            mock = await new MockRosbridge().start();
        });

        after(async function () {
            await mock.stop();
        });

        beforeEach(function (done) {
            mock.clearReceived();
            helper.startServer(done);
        });

        afterEach(async function () {
            await helper.unload();
            await new Promise((r) => helper.stopServer(r));
        });

        async function load(extra = {}) {
            await helper.load(NODES, [
                { id: 'c1', type: 'ros2-connection', host: '127.0.0.1', port: mock.port, reconnectMin: 0.05, reconnectMax: 0.2 },
                { id: 'diag', type: 'ros2-diagnostics', connection: 'c1', ...extra, wires: [['out'], ['sum']] },
                { id: 'out', type: 'helper' },
                { id: 'sum', type: 'helper' }
            ]);
            components = collect(helper.getNode('out'));
            summaries = collect(helper.getNode('sum'));
            const topic = extra.topic || '/diagnostics';
            await until(() => mock.subscriberCount(topic) === 1, 2000, 'the subscription');
            return helper.getNode('diag');
        }

        const send = (statuses, topic = '/diagnostics') => mock.publish(topic, { header: {}, status: statuses });

        it('subscribes with the type, without asking rosapi', async function () {
            const diag = await load();
            const frame = mock.received.find((f) => f.op === 'subscribe');
            assert.strictEqual(frame.topic, '/diagnostics');
            assert.strictEqual(frame.type, 'diagnostic_msgs/msg/DiagnosticArray');
            assert.ok(!mock.received.some((f) => f.op === 'call_service'));
            assert.ok(diag.status.calledWithMatch({ fill: 'yellow', text: 'subscribed · waiting for diagnostics' }));
        });

        it('sends each component once, then only changes, with a summary', async function () {
            const diag = await load();
            send([status('motor', 0, 'running', { values: [{ key: 'temp', value: '40' }] }), status('camera', 1, 'slow')]);
            await until(() => components.length === 2 && summaries.length === 1, 2000, 'the first reports');
            assert.deepStrictEqual(components[0].payload, {
                name: 'motor', level: 'ok', message: 'running', hardwareId: '', values: { temp: '40' }, previous: null
            });
            assert.strictEqual(components[0].topic, 'motor');
            assert.strictEqual(components[0].ros.changed, true);
            assert.strictEqual(summaries[0].payload.level, 'warn');
            assert.deepStrictEqual(summaries[0].payload.counts, { ok: 1, warn: 1, error: 0, stale: 0 });
            assert.ok(diag.status.calledWithMatch({ fill: 'yellow', shape: 'dot', text: '1 ok · 1 warn' }));

            send([status('motor', 0, 'running'), status('camera', 1, 'slow')]);
            send([status('motor', 2, 'overheated')]);
            await until(() => components.length === 3, 2000, 'the change');
            assert.deepStrictEqual([components[2].payload.name, components[2].payload.previous, components[2].payload.level], ['motor', 'ok', 'error']);
            assert.strictEqual(summaries.length, 2);
            assert.strictEqual(summaries[1].payload.components[0].name, 'motor');
            assert.ok(diag.status.calledWithMatch({ fill: 'red', text: '0 ok · 1 warn · 1 error' }));
        });

        it('sends every status when asked to', async function () {
            await load({ emit: 'all' });
            send([status('motor', 0)]);
            send([status('motor', 0)]);
            await until(() => components.length === 2, 2000, 'both reports');
            assert.deepStrictEqual(components.map((m) => m.ros.changed), [true, false]);
            assert.strictEqual(summaries.length, 1);
        });

        it('limits the first output to problems, and still sends the recovery', async function () {
            await load({ minLevel: 'error' });
            send([status('motor', 0), status('camera', 1), status('gripper', 2, 'jammed')]);
            await until(() => summaries.length === 1, 2000, 'the summary');
            assert.deepStrictEqual(components.map((m) => m.payload.name), ['gripper']);
            send([status('camera', 0), status('gripper', 0)]);
            await until(() => summaries.length === 2, 2000, 'the second summary');
            assert.deepStrictEqual(components.map((m) => [m.payload.name, m.payload.level]), [['gripper', 'error'], ['gripper', 'ok']]);
        });

        it('filters components and says when nothing matches', async function () {
            const diag = await load({ filter: 'gripper' });
            send([status('motor', 2)]);
            await until(() => diag.status.calledWithMatch({ text: 'no component matches the filter yet' }), 2000, 'the hint');
            send([status('motor', 2), status('gripper: left', 0)]);
            await until(() => components.length === 1, 2000, 'the gripper');
            assert.strictEqual(components[0].payload.name, 'gripper: left');
            assert.strictEqual(summaries[0].payload.total, 1);
        });

        it('reports a component that stops sending as stale', async function () {
            await load({ staleAfter: 0.15 });
            send([status('motor', 0, 'running')]);
            await until(() => components.length === 2, 2000, 'stale');
            assert.deepStrictEqual([components[1].payload.previous, components[1].payload.level], ['ok', 'stale']);
            assert.match(components[1].payload.message, /^no update for \d+ s \(was ok: running\)$/);
            assert.strictEqual(summaries[1].payload.level, 'stale');
            send([status('motor', 0, 'running')]);
            await until(() => components.length === 3, 2000, 'the recovery');
            assert.strictEqual(components[2].payload.level, 'ok');
        });

        it('listens on another topic and survives a reconnect', async function () {
            await load({ topic: '/diagnostics_agg', staleAfter: 0 });
            send([status('/Motors', 0)], '/diagnostics_agg');
            await until(() => components.length === 1, 2000, 'the first report');
            mock.dropClients();
            await until(() => mock.subscriberCount('/diagnostics_agg') === 0, 2000, 'the connection to drop');
            await until(() => mock.subscriberCount('/diagnostics_agg') === 1, 2000, 'the subscription again');
            send([status('/Motors', 2)], '/diagnostics_agg');
            await until(() => components.length === 2, 2000, 'the report after the reconnect');
            assert.strictEqual(components[1].payload.previous, 'ok');
        });

        it('lists diagnostics topics for the editor', async function () {
            await load();
            mock.topics.push({ name: '/diagnostics', type: 'diagnostic_msgs/msg/DiagnosticArray' });
            try {
                const res = await helper.request().get('/ros2-suite/c1/diagnostics').expect(200);
                assert.deepStrictEqual(res.body.map((t) => t.name), ['/diagnostics']);
            } finally {
                mock.topics.pop();
            }
        });

        it('shows an error status without a connection', async function () {
            await helper.load(NODES, [{ id: 'diag', type: 'ros2-diagnostics', wires: [[], []] }]);
            assert.ok(helper.getNode('diag').status.calledWithMatch({ fill: 'red', text: 'no connection configured' }));
        });
    });
});
