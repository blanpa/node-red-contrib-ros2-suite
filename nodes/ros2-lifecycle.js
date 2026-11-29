'use strict';

const { statusSetter, pick, useConnection, explainRosNode } = require('../lib/node-common');
const { normalizeNode } = require('../lib/params');
const lifecycle = require('../lib/lifecycle');

// what a flow can ask for: read, one transition, or a target state reached over several transitions
const TARGET_OF = { startup: 'active', reset: 'unconfigured', shutdown: 'finalized' };
const SINGLE = ['configure', 'activate', 'deactivate', 'cleanup'];
const OPERATIONS = ['get', 'transitions', ...SINGLE, ...Object.keys(TARGET_OF)];

const UNAVAILABLE = { id: 0, label: 'unavailable' };
const LEVEL_OF = { active: 'ok', inactive: 'wait', unconfigured: 'wait', finalized: 'off', unavailable: 'error' };

module.exports = function (RED) {
    function Ros2LifecycleNode(config) {
        RED.nodes.createNode(this, config);
        const node = this;
        const setStatus = statusSetter(node);
        const conn = RED.nodes.getNode(config.connection);
        const configNode = normalizeNode(config.node);
        const configOperation = OPERATIONS.includes(config.operation) ? config.operation : 'get';
        const allowOverride = !!config.allowOverride;
        const watch = !!config.watch && !!configNode;
        const intervalSec = Number(config.interval);
        const interval = Number.isFinite(intervalSec) && intervalSec >= 0 && config.interval !== '' && config.interval !== undefined
            ? intervalSec * 1000
            : 5000;

        if (!conn) {
            setStatus('error', 'no connection configured');
            node.on('input', (msg, send, done) => done(new Error('no ROS 2 connection configured on this node')));
            return;
        }
        if (config.watch && !configNode) {
            node.warn('watching state changes needs a ROS node configured on this node — msg.node is not enough');
        }
        const timeoutSec = Number(config.timeout);
        // transitions load drivers and maps: they may take longer than an ordinary service call
        const timeout = Number.isFinite(timeoutSec) && timeoutSec >= 0 && config.timeout !== '' && config.timeout !== undefined
            ? timeoutSec * 1000
            : conn.serviceTimeout;

        const notManaged = (rosNode) => `${rosNode} is running, but it is not a lifecycle (managed) node`;

        // ---- watching: the state of the configured node, from its transition events and a periodic check ----

        // Changes are reported from the node's transition events, in the order it sent them, and
        // from the periodic check. The result of an operation of this node is not a third source:
        // it can overtake the events of its own transitions and would make the state jump back.
        let current = null; // label last reported on the second output
        let seen = null;    // label last observed, settled or in transition
        let events = 0;     // transition events so far
        let running = null; // transition the node announced and has not finished yet
        let failed = false; // the status shows the error of the last operation
        let closed = false;
        let unsubscribe = null;
        let pollTimer = null;
        let polling = false;

        function showState(state, detail) {
            setStatus(LEVEL_OF[state.label] || 'busy', detail ? `${state.label} · ${detail}` : state.label);
        }

        /** Report a state of the watched node; only changes between settled states are sent on. */
        function observe(state, source, transition) {
            if (closed || !watch) return;
            // an error stays in the status until the node is seen in another state
            if (!failed || state.label !== seen) {
                failed = false;
                showState(state);
            }
            seen = state.label;
            // "configuring", "activating", …: shown in the status, not sent
            if (state.id >= 10 || state.label === current) return;
            const previous = current;
            current = state.label;
            node.send([null, {
                payload: state.label,
                topic: configNode,
                ros: { node: configNode, state, previous, transition: transition || null, source, at: Date.now() }
            }]);
        }

        async function poll() {
            if (closed || polling || !conn.client.connected) return;
            polling = true;
            const before = events;
            // an answer that was on its way while the node changed state is out of date
            const report = (state) => { if (conn.client.connected && events === before) observe(state, 'poll'); };
            try {
                let running = true;
                try {
                    running = (await conn.registry.listNodes()).includes(configNode);
                } catch (_) { /* without rosapi, ask the node itself */ }
                const state = running ? await lifecycle.getState(conn.client, configNode, timeout) : UNAVAILABLE;
                report(state);
            } catch (err) {
                report(UNAVAILABLE);
            } finally {
                polling = false;
            }
        }

        // the client keeps the subscription across reconnects
        if (watch) {
            unsubscribe = conn.client.subscribe(`${configNode}/transition_event`, (event) => {
                // a node sends two events per transition: "activate" into "activating",
                // then "on_activate_success" into "active" — the first one names it
                const { state, transition } = lifecycle.fromTransitionEvent(event);
                events++;
                if (state.id >= 10) {
                    running = transition;
                    observe(state, 'event', transition);
                } else {
                    observe(state, 'event', running || transition);
                    running = null;
                }
            }, { type: lifecycle.TRANSITION_EVENT_TYPE });
        }

        function startWatching() {
            if (!watch || closed) return;
            clearInterval(pollTimer);
            pollTimer = interval > 0 ? setInterval(poll, interval) : null;
            poll();
        }

        function stopWatching() {
            clearInterval(pollTimer);
            pollTimer = null;
        }

        // ---- operations ----

        async function run(operation, rosNode, msg) {
            const client = conn.client;
            if (operation === 'get') {
                const state = await lifecycle.getState(client, rosNode, timeout);
                msg.payload = state.label;
                msg.ros = { node: rosNode, operation, state };
                return state;
            }
            if (operation === 'transitions') {
                const [state, transitions] = await Promise.all([
                    lifecycle.getState(client, rosNode, timeout),
                    lifecycle.availableTransitions(client, rosNode, timeout)
                ]);
                msg.payload = transitions;
                msg.ros = { node: rosNode, operation, state };
                return state;
            }
            const r = TARGET_OF[operation]
                ? await lifecycle.reachState(client, rosNode, TARGET_OF[operation], timeout)
                : await lifecycle.changeState(client, rosNode, operation, timeout);
            msg.payload = r.state.label;
            msg.ros = {
                node: rosNode,
                operation,
                transitions: r.transitions || [r.transition],
                previous: r.previous,
                state: r.state
            };
            return r.state;
        }

        node.on('input', async (msg, send, done) => {
            const rosNode = normalizeNode(pick(msg.node, configNode, allowOverride));
            const asked = typeof msg.operation === 'string' ? msg.operation.trim().toLowerCase() : '';
            const operation = OPERATIONS.includes(asked) ? asked : configOperation;
            try {
                if (asked && !OPERATIONS.includes(asked)) {
                    throw new Error(`unknown operation "${msg.operation}" — use one of ${OPERATIONS.join(', ')}`);
                }
                if (!rosNode) throw new Error('no ROS node — set it on the node or pass msg.node (e.g. /camera_driver)');
                if (!conn.client.connected) throw new Error(`not connected to rosbridge at ${conn.url}`);
                setStatus('busy', `${operation}…`);
                const state = await run(operation, rosNode, msg)
                    .catch((err) => explainRosNode(conn, rosNode, err, notManaged(rosNode)).then((e) => { throw e; }));
                failed = false;
                if (watch && rosNode === configNode) showState(state);
                else showState(state, (msg.ros.transitions || []).length ? operation : '');
                send([msg, null]);
                done();
            } catch (err) {
                setStatus('error', err.message);
                failed = true;
                done(err);
            }
        });

        const release = useConnection(node, conn, setStatus, (state) => {
            if (state === 'connected') {
                if (watch) startWatching();
                else setStatus('idle', configNode ? `ready · ${configNode}` : 'ready');
            } else {
                stopWatching();
            }
        });
        node.on('close', (done) => {
            closed = true;
            stopWatching();
            if (unsubscribe) unsubscribe();
            release();
            setStatus.clear();
            done();
        });
    }

    RED.nodes.registerType('ros2-lifecycle', Ros2LifecycleNode);
};
