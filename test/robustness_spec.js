'use strict';

// Races and edge cases: concurrent goals, shared messages, data that cannot be
// sent, type spellings, the rosbridge queue, conflicting servers, the retry
// countdown, unsafe rosapi services and nodes closed while they wait.

const assert = require('assert');
const helper = require('node-red-node-test-helper');
const { RosbridgeClient } = require('../lib/rosbridge-client');
const { unsafeService } = require('../lib/type-registry');
const { stateText } = require('../lib/node-common');
const { MockRosbridge } = require('./mock-rosbridge');

const ALL = ['connection', 'subscribe', 'publish', 'service', 'action', 'action-server']
    .map((n) => require(`../nodes/ros2-${n}.js`));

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

function calls(node, method) {
    const out = [];
    node.on(`call:${method}`, (call) => out.push(call.args[0]));
    return out;
}

const lastStatus = (node) => node.status.lastCall && node.status.lastCall.args[0];

describe('robustness', function () {
    let mock;

    before(async function () {
        mock = await new MockRosbridge().start();
    });

    after(async function () {
        await mock.stop();
    });

    beforeEach(function () {
        mock.clearReceived();
        mock.rosapiEnabled = true;
    });

    describe('client', function () {
        let client;

        beforeEach(async function () {
            client = new RosbridgeClient({ url: mock.url, reconnectMin: 50, reconnectMax: 200, serviceTimeout: 500 });
            client.connect();
            await until(() => client.connected, 2000, 'connection');
        });

        afterEach(async function () {
            await client.close();
        });

        it('gives every subscriber of a topic a message of its own', async function () {
            const a = [];
            const b = [];
            client.subscribe('/odom', (m) => { a.push(m); m.pose.x = 0; m.list.push('a'); });
            client.subscribe('/odom', (m) => b.push(m));
            await until(() => mock.subscriberCount('/odom') === 2, 2000, 'both subscriptions');
            mock.publish('/odom', { pose: { x: 1.5 }, list: [] });
            await until(() => a.length && b.length, 2000, 'both messages');
            assert.deepStrictEqual(b[0], { pose: { x: 1.5 }, list: [] });
        });

        it('copies binary fields of CBOR messages too', async function () {
            const got = [];
            client.subscribe('/scan', (m) => { got.push(m); m.data[0] = 0; }, { compression: 'cbor' });
            client.subscribe('/scan', (m) => got.push(m), { compression: 'cbor' });
            await until(() => mock.subscriberCount('/scan') === 2, 2000, 'both subscriptions');
            mock.publish('/scan', { data: Buffer.from([7, 8, 9]) });
            await until(() => got.length === 2, 2000, 'both messages');
            assert.deepStrictEqual([...got[1].data], [7, 8, 9]);
        });

        it('refuses a goal that cannot be sent as JSON and keeps nothing of it', async function () {
            let errors = 0;
            assert.throws(() => client.sendGoal('/turtle1/rotate_absolute', 'turtlesim/action/RotateAbsolute', { theta: 1n }, {
                timeout: 50,
                onError: () => { errors++; }
            }), (err) => err.code === 'NOT_JSON' && /cannot send a goal to \/turtle1\/rotate_absolute/.test(err.message));
            assert.strictEqual(client.activeGoals, 0);
            await delay(120); // the goal timeout would have fired by now
            assert.strictEqual(errors, 0);
            assert.ok(!mock.received.some((f) => f.op === 'send_action_goal' || f.op === 'cancel_action_goal'));

            const circular = {};
            circular.self = circular;
            await assert.rejects(client.callService('/turtle1/teleport_absolute', circular, { timeout: 0 }), /cannot call \/turtle1\/teleport_absolute/);
            assert.strictEqual(client._calls.size, 0);
        });

        it('takes both spellings of a type as the same advertisement', async function () {
            const a = client.advertise('/cmd_vel', 'geometry_msgs/msg/Twist');
            const b = client.advertise('/cmd_vel', 'geometry_msgs/Twist');
            assert.throws(() => client.advertise('/cmd_vel', 'std_msgs/msg/String'), /already advertised as geometry_msgs\/msg\/Twist/);
            a.unadvertise();
            b.unadvertise();
            await mock.waitFor((f) => f.op === 'unadvertise' && f.topic === '/cmd_vel');
            assert.strictEqual(mock.received.filter((f) => f.op === 'advertise' && f.topic === '/cmd_vel').length, 1);
        });

        it('knows when it retries by the time it reports the lost connection', async function () {
            const texts = [];
            client.on('state', (s) => { if (s === 'disconnected') texts.push(stateText(client)); });
            mock.dropClients();
            await until(() => texts.length, 2000, 'the disconnect');
            assert.match(texts[0], /^disconnected \(retry in \d+s\)/);
            await until(() => client.connected, 2000, 'the reconnect');
        });
    });

    it('blocks the crashing rosapi service in every spelling', function () {
        for (const name of ['/rosapi/action_type', 'rosapi/action_type', '//rosapi//action_type/', ' /rosapi/action_type ']) {
            assert.ok(unsafeService(name), name);
        }
        assert.strictEqual(unsafeService('/rosapi/topics'), null);
        assert.strictEqual(unsafeService('/my/rosapi/action_type'), null);
    });

    describe('nodes', function () {
        beforeEach(function (done) {
            helper.startServer(done);
        });

        afterEach(async function () {
            await helper.unload();
            await new Promise((r) => helper.stopServer(r));
        });

        const conn = { id: 'c1', type: 'ros2-connection', reconnectMin: 0.05, reconnectMax: 0.2, serviceTimeout: 1 };

        async function load(flow) {
            await helper.load(ALL, [{ ...conn, host: '127.0.0.1', port: mock.port }, ...flow]);
            const c = helper.getNode('c1');
            await until(() => c.client.connected, 2000, 'connection');
            return c;
        }

        it('sends no second goal while the first is still being prepared', async function () {
            mock.actions.get('/turtle1/rotate_absolute').hang = true;
            try {
                // without a configured type the first goal waits for rosapi
                await load([{ id: 'act', type: 'ros2-action', connection: 'c1', action: '/turtle1/rotate_absolute', wires: [[], [], []] }]);
                const act = helper.getNode('act');
                const errors = calls(act, 'error');
                act.receive({ payload: { theta: 1 } });
                act.receive({ payload: { theta: 2 } });
                await until(() => errors.length === 1, 2000, 'the refusal');
                assert.match(String(errors[0]), /a goal is already running on \/turtle1\/rotate_absolute/);
                await mock.waitFor((f) => f.op === 'send_action_goal');
                await delay(50);
                assert.strictEqual(mock.received.filter((f) => f.op === 'send_action_goal').length, 1);
            } finally {
                mock.actions.get('/turtle1/rotate_absolute').hang = false;
            }
        });

        it('lets a refused goal give its slot back', async function () {
            await load([{ id: 'act', type: 'ros2-action', connection: 'c1', action: '/turtle1/rotate_absolute', rosType: 'turtlesim/action/RotateAbsolute', validation: 'strict', wires: [[], [], []] }]);
            const act = helper.getNode('act');
            const errors = calls(act, 'error');
            act.receive({ payload: { theta: 'north' } });
            await until(() => errors.length === 1, 2000, 'the invalid goal');
            act.receive({ payload: { theta: 1 } });
            await mock.waitFor((f) => f.op === 'send_action_goal');
        });

        it('sends the queue length only together with a throttle', async function () {
            await load([
                { id: 'plain', type: 'ros2-subscribe', connection: 'c1', topic: '/a', rosType: 'std_msgs/msg/String', queue: 1, wires: [[]] },
                { id: 'throttled', type: 'ros2-subscribe', connection: 'c1', topic: '/b', rosType: 'std_msgs/msg/String', throttle: 100, queue: 3, wires: [[]] }
            ]);
            const a = await mock.waitFor((f) => f.op === 'subscribe' && f.topic === '/a');
            const b = await mock.waitFor((f) => f.op === 'subscribe' && f.topic === '/b');
            assert.ok(!a.queue_length, `queue_length ${a.queue_length} without a throttle`);
            assert.deepStrictEqual([b.throttle_rate, b.queue_length], [100, 3]);
        });

        it('publishes on one advertisement whatever the spelling of the type', async function () {
            await load([{ id: 'pub', type: 'ros2-publish', connection: 'c1', topic: '/cmd_vel', validation: 'off', wires: [[]] }]);
            const pub = helper.getNode('pub');
            pub.receive({ rosType: 'geometry_msgs/msg/Twist', payload: {} });
            pub.receive({ rosType: 'geometry_msgs/Twist', payload: {} });
            await until(() => mock.received.filter((f) => f.op === 'publish' && f.topic === '/cmd_vel').length === 2, 2000, 'both messages');
            assert.strictEqual(mock.received.filter((f) => f.op === 'advertise' && f.topic === '/cmd_vel').length, 1);
        });

        it('keeps a service server that could not advertise in error, and retries on reconnect', async function () {
            const server = (id) => ({ id, type: 'ros2-service', connection: 'c1', mode: 'server', service: '/nr/reset', rosType: 'std_srvs/srv/Trigger', wires: [[]] });
            await load([server('first'), server('second')]);
            const second = helper.getNode('second');
            await delay(50);
            assert.deepStrictEqual(lastStatus(second).fill, 'red');
            assert.match(lastStatus(second).text, /already provided/);
            assert.strictEqual(second.error.callCount, 1);

            await helper.getNode('first').close();
            mock.dropClients();
            await until(() => /serving \/nr\/reset/.test(lastStatus(second).text), 2000, 'the second server to take over');
        });

        it('keeps an action server that could not advertise in error, and retries on reconnect', async function () {
            const server = (id) => ({ id, type: 'ros2-action-server', connection: 'c1', action: '/nr/rotate', rosType: 'turtlesim/action/RotateAbsolute', wires: [[], []] });
            await load([server('first'), server('second')]);
            const second = helper.getNode('second');
            await delay(50);
            assert.deepStrictEqual(lastStatus(second).fill, 'red');
            assert.match(lastStatus(second).text, /already provided/);

            await helper.getNode('first').close();
            mock.dropClients();
            await until(() => /serving \/nr\/rotate/.test(lastStatus(second).text), 2000, 'the second server to take over');
        });

        it('stays quiet when it is closed while it waits for rosapi', async function () {
            mock.rosapiEnabled = false; // rosapi does not answer: the node waits for its type
            const c = await load([{ id: 'sub', type: 'ros2-subscribe', connection: 'c1', topic: '/chatter', wires: [[]] }]);
            const sub = helper.getNode('sub');
            await mock.waitFor((f) => f.op === 'call_service' && f.service.startsWith('/rosapi/'));
            // what a full deploy does: the node closes, then its connection, which fails the pending call
            await sub.close();
            await c.client.close();
            await delay(100);
            assert.strictEqual(sub.error.callCount, 0);
            assert.ok(!sub.status.calledWithMatch({ fill: 'red' }));
        });
    });
});
