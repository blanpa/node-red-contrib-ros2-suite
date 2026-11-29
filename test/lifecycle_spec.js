'use strict';

// Managed (lifecycle) nodes: the helpers in lib/lifecycle.js and the ros2-lifecycle node.

const assert = require('assert');
const helper = require('node-red-node-test-helper');
const { RosbridgeClient } = require('../lib/rosbridge-client');
const lifecycle = require('../lib/lifecycle');
const { MockRosbridge } = require('./mock-rosbridge');

const NODES = ['connection', 'lifecycle'].map((n) => require(`../nodes/ros2-${n}.js`));
const TALKER = '/lifecycle_talker';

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

function nextInput(node, timeout = 2000) {
    return new Promise((resolve, reject) => {
        const t = setTimeout(() => reject(new Error(`no message on ${node.id}`)), timeout);
        node.once('input', (msg) => { clearTimeout(t); resolve(msg); });
    });
}

function collect(node) {
    const msgs = [];
    node.on('input', (msg) => msgs.push(msg));
    return msgs;
}

function calls(node, method) {
    const out = [];
    node.on(`call:${method}`, (call) => out.push(call.args[0]));
    return out;
}

describe('lifecycle', function () {
    let mock;
    let talker; // {state, refuse, delayMs} of the mock's managed node

    before(async function () {
        mock = await new MockRosbridge().start();
        talker = mock.lifecycle.get(TALKER);
    });

    after(async function () {
        await mock.stop();
    });

    beforeEach(function () {
        mock.clearReceived();
        talker.state = 1;
        talker.refuse.clear();
        talker.delayMs = 0;
        if (!mock.nodes.includes(TALKER)) mock.nodes.push(TALKER);
    });

    describe('helpers', function () {
        let client;

        beforeEach(async function () {
            client = new RosbridgeClient({ url: mock.url });
            client.connect();
            await until(() => client.connected, 2000, 'connection');
        });

        afterEach(async function () {
            await client.close();
        });

        it('reads the state and the transitions that are possible', async function () {
            assert.deepStrictEqual(await lifecycle.getState(client, 'lifecycle_talker'), { id: 1, label: 'unconfigured' });
            const transitions = await lifecycle.availableTransitions(client, TALKER);
            assert.deepStrictEqual(transitions.map((t) => t.label), ['configure', 'shutdown']);
            assert.deepStrictEqual(transitions[0], { id: 1, label: 'configure', from: 'unconfigured', to: 'inactive' });
        });

        it('triggers one transition and reports the states around it', async function () {
            const r = await lifecycle.changeState(client, TALKER, 'configure');
            assert.deepStrictEqual(r, {
                transition: 'configure',
                previous: { id: 1, label: 'unconfigured' },
                state: { id: 2, label: 'inactive' }
            });
        });

        it('names the possible transitions when the wanted one is not', async function () {
            await assert.rejects(lifecycle.changeState(client, TALKER, 'activate'),
                /\/lifecycle_talker is unconfigured — cannot activate \(possible now: configure, shutdown\)/);
        });

        it('reports a transition the node refused, with the state it is in', async function () {
            talker.refuse.add('configure');
            await assert.rejects(lifecycle.changeState(client, TALKER, 'configure'), (err) => {
                assert.match(err.message, /refused to configure — it is unconfigured now/);
                assert.strictEqual(err.code, 'LIFECYCLE_REFUSED');
                assert.deepStrictEqual(err.state, { id: 1, label: 'unconfigured' });
                return true;
            });
        });

        it('walks to a target state over several transitions, in both directions', async function () {
            const up = await lifecycle.reachState(client, TALKER, 'active');
            assert.deepStrictEqual(up.transitions, ['configure', 'activate']);
            assert.strictEqual(up.state.label, 'active');
            assert.deepStrictEqual((await lifecycle.reachState(client, TALKER, 'active')).transitions, []);
            const down = await lifecycle.reachState(client, TALKER, 'unconfigured');
            assert.deepStrictEqual(down.transitions, ['deactivate', 'cleanup']);
            // "shutdown" has another id in every state: the one on offer is sent
            talker.state = 3;
            await lifecycle.reachState(client, TALKER, 'finalized');
            const frame = mock.received.filter((f) => f.service === `${TALKER}/change_state`).pop();
            assert.deepStrictEqual(frame.args.transition, { id: 7, label: 'shutdown' });
            await assert.rejects(lifecycle.reachState(client, TALKER, 'active'), /is finalized — there is no way to active from there/);
        });

        it('reads transition events', function () {
            assert.deepStrictEqual(lifecycle.fromTransitionEvent({
                transition: { id: 3, label: 'activate' },
                start_state: { id: 2, label: 'inactive' },
                goal_state: { id: 13, label: 'activating' }
            }), { transition: 'activate', previous: { id: 2, label: 'inactive' }, state: { id: 13, label: 'activating' } });
            // a node that sends no labels still gets them
            assert.strictEqual(lifecycle.fromTransitionEvent({ goal_state: { id: 3 } }).state.label, 'active');
        });
    });

    describe('ros2-lifecycle', function () {
        beforeEach(function (done) {
            helper.startServer(done);
        });

        afterEach(async function () {
            await helper.unload();
            await new Promise((r) => helper.stopServer(r));
        });

        const conn = { id: 'c1', type: 'ros2-connection', reconnectMin: 0.05, reconnectMax: 0.2 };
        let changes; // messages on the second output

        async function load(extra = {}) {
            await helper.load(NODES, [
                { ...conn, host: '127.0.0.1', port: mock.port },
                { id: 'lc', type: 'ros2-lifecycle', connection: 'c1', node: TALKER, ...extra, wires: [['out'], ['changes']] },
                { id: 'out', type: 'helper' },
                { id: 'changes', type: 'helper' }
            ]);
            // listen before the connection is up: a watching node reports the state it finds right away
            changes = collect(helper.getNode('changes'));
            const c = helper.getNode('c1');
            await until(() => c.client.connected, 2000, 'connection');
            return helper.getNode('lc');
        }

        it('gets the state', async function () {
            const lc = await load({ operation: 'get' });
            const out = nextInput(helper.getNode('out'));
            lc.receive({});
            const msg = await out;
            assert.strictEqual(msg.payload, 'unconfigured');
            assert.deepStrictEqual(msg.ros, { node: TALKER, operation: 'get', state: { id: 1, label: 'unconfigured' } });
        });

        it('lists the transitions that are possible now', async function () {
            const lc = await load({ operation: 'transitions' });
            const out = nextInput(helper.getNode('out'));
            lc.receive({});
            assert.deepStrictEqual((await out).payload.map((t) => t.label), ['configure', 'shutdown']);
        });

        it('starts a node up and lets msg.operation choose another operation', async function () {
            const lc = await load({ operation: 'startup' });
            let out = nextInput(helper.getNode('out'));
            lc.receive({});
            let msg = await out;
            assert.strictEqual(msg.payload, 'active');
            assert.deepStrictEqual(msg.ros.transitions, ['configure', 'activate']);
            assert.strictEqual(msg.ros.previous.label, 'unconfigured');
            assert.ok(lc.status.calledWithMatch({ fill: 'green', text: 'active · startup' }));

            out = nextInput(helper.getNode('out'));
            lc.receive({ operation: 'deactivate' });
            msg = await out;
            assert.strictEqual(msg.payload, 'inactive');
            assert.deepStrictEqual(msg.ros.transitions, ['deactivate']);
        });

        it('sends an impossible transition and an unknown operation to Catch nodes', async function () {
            const lc = await load({ operation: 'activate' });
            const errors = calls(lc, 'error');
            lc.receive({});
            await until(() => errors.length === 1, 2000, 'error');
            assert.match(String(errors[0]), /cannot activate \(possible now: configure, shutdown\)/);
            lc.receive({ operation: 'explode' });
            await until(() => errors.length === 2, 2000, 'second error');
            assert.match(String(errors[1]), /unknown operation "explode" — use one of get, transitions/);
        });

        it('explains a node that is not running and one that is not managed', async function () {
            const lc = await load({ operation: 'get', allowOverride: true });
            const errors = calls(lc, 'error');
            lc.receive({ node: '/lifecycle_talkr' });
            await until(() => errors.length === 1, 2000, 'error');
            assert.match(String(errors[0]), /ROS node \/lifecycle_talkr is not running — did you mean \/lifecycle_talker/);
            lc.receive({ node: '/turtlesim' });
            await until(() => errors.length === 2, 2000, 'second error');
            assert.match(String(errors[1]), /\/turtlesim is running, but it is not a lifecycle \(managed\) node/);
        });

        it('watches the node: initial state, changes from elsewhere and its own', async function () {
            const lc = await load({ operation: 'startup', watch: true, interval: 0 });
            await until(() => changes.length === 1, 2000, 'the initial state');
            assert.strictEqual(changes[0].payload, 'unconfigured');
            assert.strictEqual(changes[0].topic, TALKER);
            assert.strictEqual(changes[0].ros.previous, null);
            assert.strictEqual(changes[0].ros.source, 'poll');

            // somebody else configures the node: the transition event tells
            const other = new RosbridgeClient({ url: mock.url });
            other.connect();
            await until(() => other.connected, 2000, 'second client');
            try {
                await lifecycle.changeState(other, TALKER, 'configure');
            } finally {
                await other.close();
            }
            await until(() => changes.length === 2, 2000, 'the change from elsewhere');
            assert.strictEqual(changes[1].payload, 'inactive');
            assert.deepStrictEqual([changes[1].ros.previous, changes[1].ros.transition, changes[1].ros.source], ['unconfigured', 'configure', 'event']);

            // its own operation: reported once, by the event of the node
            const out = nextInput(helper.getNode('out'));
            lc.receive({});
            await out;
            await until(() => changes.length === 3, 2000, 'its own change');
            await delay(50);
            assert.deepStrictEqual(changes.map((m) => m.payload), ['unconfigured', 'inactive', 'active']);
            assert.strictEqual(changes[2].ros.source, 'event');
            assert.ok(lc.status.calledWithMatch({ fill: 'green', shape: 'dot', text: 'active' }));
        });

        it('shows states in transition without sending them', async function () {
            await load({ watch: true, interval: 0 });
            await until(() => changes.length === 1, 2000, 'the initial state');
            mock.publish(`${TALKER}/transition_event`, {
                transition: { id: 1, label: 'configure' },
                start_state: { id: 1, label: 'unconfigured' },
                goal_state: { id: 10, label: 'configuring' }
            });
            const lc = helper.getNode('lc');
            await until(() => lc.status.calledWithMatch({ fill: 'blue', text: 'configuring' }), 2000, 'the status');
            assert.strictEqual(changes.length, 1);
        });

        it('notices a node that stops answering and one that comes back', async function () {
            await load({ watch: true, interval: 0.05 });
            helper.getNode('c1').registry.ttl = 0; // the list of ROS nodes is cached for some seconds otherwise
            await until(() => changes.length === 1, 2000, 'the initial state');
            mock.nodes.splice(mock.nodes.indexOf(TALKER), 1);
            await until(() => changes.length === 2, 1500, 'unavailable');
            assert.strictEqual(changes[1].payload, 'unavailable');
            assert.strictEqual(changes[1].ros.previous, 'unconfigured');
            assert.ok(helper.getNode('lc').status.calledWithMatch({ fill: 'red', text: 'unavailable' }));
            mock.nodes.push(TALKER);
            await until(() => changes.length === 3, 1500, 'the node again');
            assert.strictEqual(changes[2].payload, 'unconfigured');
        });

        it('keeps the error of a refused transition in the status until the state changes', async function () {
            const lc = await load({ operation: 'configure', watch: true, interval: 0.05 });
            await until(() => changes.length === 1, 2000, 'the initial state');
            talker.refuse.add('configure');
            const errors = calls(lc, 'error');
            lc.receive({});
            await until(() => errors.length === 1, 2000, 'error');
            assert.match(String(errors[0]), /refused to configure — it is unconfigured now/);
            await delay(200); // several checks later
            assert.ok(lc.status.lastCall.calledWithMatch({ fill: 'red' }));
            assert.strictEqual(changes.length, 1);
            talker.state = 2; // changed behind our back, without an event
            await until(() => changes.length === 2, 2000, 'the change found by the check');
            assert.deepStrictEqual([changes[1].payload, changes[1].ros.source], ['inactive', 'poll']);
            assert.ok(lc.status.lastCall.calledWithMatch({ fill: 'yellow', text: 'inactive' }));
        });

        it('ignores the answer of a check that an event has overtaken', async function () {
            await load({ watch: true, interval: 0 });
            await until(() => changes.length === 1, 2000, 'the initial state');
            const c = helper.getNode('c1');
            const lc = helper.getNode('lc');
            // a check is on its way and will answer "unconfigured" …
            let release;
            const getState = mock.services.get(`${TALKER}/get_state`);
            const original = getState.handler;
            getState.handler = () => new Promise((resolve) => { release = () => resolve(original()); });
            try {
                c.client.emit('state', 'connected'); // starts a check, as after a reconnect
                await until(() => release, 2000, 'the check');
                // … while the node announces that it is inactive now
                mock.publish(`${TALKER}/transition_event`, {
                    transition: { id: 0, label: 'on_configure_success' },
                    start_state: { id: 10, label: 'configuring' },
                    goal_state: { id: 2, label: 'inactive' }
                });
                await until(() => changes.length === 2, 2000, 'the event');
                release();
                await delay(100);
            } finally {
                getState.handler = original;
            }
            assert.deepStrictEqual(changes.map((m) => m.payload), ['unconfigured', 'inactive']);
            assert.ok(lc.status.lastCall.calledWithMatch({ text: 'inactive' }));
        });

        it('lists the managed nodes for the editor', async function () {
            await load();
            const res = await helper.request().get('/ros2-suite/c1/lifecycle').expect(200);
            assert.deepStrictEqual(res.body, [TALKER]);
        });
    });
});
