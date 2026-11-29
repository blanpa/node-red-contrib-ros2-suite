'use strict';

// Managed (lifecycle) nodes through the services every one of them offers:
// <node>/get_state, change_state and get_available_transitions.

const { normalizeNode } = require('./params');

const SERVICE_TYPES = {
    get_state: 'lifecycle_msgs/srv/GetState',
    change_state: 'lifecycle_msgs/srv/ChangeState',
    get_available_transitions: 'lifecycle_msgs/srv/GetAvailableTransitions'
};

const CHANGE_STATE_TYPE = SERVICE_TYPES.change_state;
const TRANSITION_EVENT_TYPE = 'lifecycle_msgs/msg/TransitionEvent';

// The transitions a user triggers. "shutdown" has one id per start state, so
// the id is always looked up in what the node offers right now.
const TRANSITIONS = ['configure', 'activate', 'deactivate', 'cleanup', 'shutdown'];

// lifecycle_msgs/msg/State: primary states, then the states a node is in while a transition runs
const STATE_LABELS = {
    0: 'unknown', 1: 'unconfigured', 2: 'inactive', 3: 'active', 4: 'finalized',
    10: 'configuring', 11: 'cleaningup', 12: 'shuttingdown', 13: 'activating', 14: 'deactivating', 15: 'errorprocessing'
};

// Where a transition ends when it succeeds. A node announces a transition with
// the state it is in while it runs ("activating"), not with the one it settles in.
const SETTLES_AS = {
    configuring: 'inactive', cleaningup: 'unconfigured', shuttingdown: 'finalized',
    activating: 'active', deactivating: 'inactive'
};

// Which transition leads towards a target state, by current primary state.
const PATHS = {
    active: { unconfigured: 'configure', inactive: 'activate' },
    inactive: { unconfigured: 'configure', active: 'deactivate' },
    unconfigured: { active: 'deactivate', inactive: 'cleanup' },
    finalized: { unconfigured: 'shutdown', inactive: 'shutdown', active: 'shutdown' }
};

const TARGETS = Object.keys(PATHS);

function call(client, node, name, args, timeout) {
    return client.callService(`${normalizeNode(node)}/${name}`, args, { type: SERVICE_TYPES[name], timeout });
}

/** {id, label} with a label even when the node sent none. */
function cleanState(state) {
    const id = Number(state && state.id) || 0;
    const label = String((state && state.label) || STATE_LABELS[id] || 'unknown').trim().toLowerCase();
    return { id, label };
}

/** Current state as {id, label}, e.g. {id: 3, label: "active"}. */
async function getState(client, node, timeout) {
    const r = await call(client, node, 'get_state', {}, timeout);
    return cleanState(r.current_state);
}

/**
 * [{id, label, from, to}] — the transitions the node accepts in its current
 * state; `to` is the state it is in after the transition succeeded.
 */
async function availableTransitions(client, node, timeout) {
    const r = await call(client, node, 'get_available_transitions', {}, timeout);
    return (r.available_transitions || []).map((t) => {
        const goal = cleanState(t.goal_state).label;
        return {
            id: Number(t.transition && t.transition.id) || 0,
            label: String((t.transition && t.transition.label) || '').trim().toLowerCase(),
            from: cleanState(t.start_state).label,
            to: SETTLES_AS[goal] || goal
        };
    });
}

/**
 * Trigger one transition by its label and return {transition, previous, state}.
 * Fails with the transitions that are possible when this one is not, and with
 * the state the node ended in when it refused.
 */
async function changeState(client, node, label, timeout) {
    const name = normalizeNode(node);
    const [previous, available] = await Promise.all([
        getState(client, name, timeout),
        availableTransitions(client, name, timeout)
    ]);
    const transition = available.find((t) => t.label === label);
    if (!transition) {
        const labels = [...new Set(available.map((t) => t.label))].filter((l) => TRANSITIONS.includes(l));
        const options = labels.length ? `possible now: ${labels.join(', ')}` : 'no transition is possible now';
        throw Object.assign(new Error(`${name} is ${previous.label} — cannot ${label} (${options})`), { code: 'LIFECYCLE_NOT_AVAILABLE', state: previous });
    }
    const r = await call(client, name, 'change_state', { transition: { id: transition.id, label: transition.label } }, timeout);
    const state = await getState(client, name, timeout);
    if (!r.success) {
        throw Object.assign(new Error(`${name} refused to ${label} — it is ${state.label} now. Its own log says why.`), { code: 'LIFECYCLE_REFUSED', state });
    }
    return { transition: label, previous, state };
}

/**
 * Walk the node to a target state (active | inactive | unconfigured | finalized),
 * one transition after the other. Returns {transitions: [labels], previous, state}.
 */
async function reachState(client, node, target, timeout) {
    const name = normalizeNode(node);
    const path = PATHS[target];
    if (!path) throw new Error(`unknown target state "${target}" — use one of ${TARGETS.join(', ')}`);
    const previous = await getState(client, name, timeout);
    let state = previous;
    const done = [];
    // the longest way is two transitions; the bound only guards against a node that misreports
    for (let i = 0; i < 4 && state.label !== target; i++) {
        const next = path[state.label];
        if (!next) {
            throw Object.assign(new Error(`${name} is ${state.label} — there is no way to ${target} from there`), { code: 'LIFECYCLE_NOT_AVAILABLE', state });
        }
        state = (await changeState(client, name, next, timeout)).state;
        done.push(next);
    }
    if (state.label !== target) {
        throw Object.assign(new Error(`${name} is ${state.label} after ${done.join(', ')} — expected ${target}`), { code: 'LIFECYCLE_REFUSED', state });
    }
    return { transitions: done, previous, state };
}

/** {transition, previous, state} of a lifecycle_msgs/msg/TransitionEvent. */
function fromTransitionEvent(event) {
    return {
        transition: String((event && event.transition && event.transition.label) || '').trim().toLowerCase(),
        previous: cleanState(event && event.start_state),
        state: cleanState(event && event.goal_state)
    };
}

module.exports = {
    CHANGE_STATE_TYPE,
    TRANSITION_EVENT_TYPE,
    TRANSITIONS,
    TARGETS,
    getState,
    availableTransitions,
    changeState,
    reachState,
    fromTransitionEvent
};
