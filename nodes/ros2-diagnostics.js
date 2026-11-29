'use strict';

const { statusSetter, useConnection } = require('../lib/node-common');
const { TYPE, RANK, DiagnosticsTable } = require('../lib/diagnostics');

const MIN_LEVELS = { ok: 0, warn: 1, error: 2 };
const STATUS_LEVEL = { ok: 'ok', warn: 'warn', stale: 'warn', error: 'error' };

module.exports = function (RED) {
    function Ros2DiagnosticsNode(config) {
        RED.nodes.createNode(this, config);
        const node = this;
        const setStatus = statusSetter(node);
        const conn = RED.nodes.getNode(config.connection);
        const topic = (config.topic || '').trim() || '/diagnostics';
        const emitAll = config.emit === 'all';
        const minRank = MIN_LEVELS[config.minLevel] ?? 0;
        const staleSec = Number(config.staleAfter);
        const staleAfter = Number.isFinite(staleSec) && staleSec >= 0 && config.staleAfter !== '' && config.staleAfter !== undefined
            ? staleSec * 1000
            : 10000;

        if (!conn) {
            setStatus('error', 'no connection configured');
            return;
        }

        const table = new DiagnosticsTable({ staleAfter, filter: config.filter });
        let received = false;
        let closed = false;

        /** Does a report concern the levels the flow asked for? A recovery from such a level does. */
        function relevant(r) {
            return RANK[r.level] >= minRank || (r.changed && r.previous !== null && RANK[r.previous] >= minRank);
        }

        function showSummary(summary) {
            if (!summary.total) {
                setStatus('wait', table.filter.length ? 'no component matches the filter yet' : 'subscribed · waiting for diagnostics');
                return;
            }
            const c = summary.counts;
            const parts = [`${c.ok} ok`];
            for (const level of ['warn', 'error', 'stale']) if (c[level]) parts.push(`${c[level]} ${level}`);
            setStatus(STATUS_LEVEL[summary.level], parts.join(' · '));
        }

        function publish(reports, receivedAt) {
            if (closed || !reports.length) return;
            const out = [];
            for (const r of reports) {
                if (!(emitAll || r.changed) || !relevant(r)) continue;
                const { changed, ...payload } = r;
                out.push({ payload, topic: r.name, ros: { topic, type: TYPE, changed, receivedAt } });
            }
            let overall = null;
            if (reports.some((r) => r.changed)) {
                const summary = table.summary();
                showSummary(summary);
                overall = { payload: summary, topic, ros: { topic, type: TYPE, receivedAt } };
            }
            if (out.length || overall) node.send([out, overall]);
        }

        function onMessage(message) {
            const now = Date.now();
            const reports = table.update(message && message.status, now);
            if (!received) {
                received = true;
                if (!reports.length) showSummary(table.summary());
            }
            publish(reports, now);
        }

        // the type is fixed, so this needs no rosapi; the client keeps the subscription across reconnects
        const unsubscribe = conn.client.subscribe(topic, onMessage, { type: TYPE });

        const sweepTimer = staleAfter > 0
            ? setInterval(() => {
                if (conn.client.connected) publish(table.sweep(), Date.now());
            }, Math.min(1000, staleAfter))
            : null;

        const onStatus = (level, text, id) => {
            if (id !== unsubscribe.id) return;
            if (level === 'error' || level === 'err') {
                setStatus('error', text);
                node.error(`rosbridge refused the subscription to ${topic}: ${text}`);
            } else if (level === 'warning' || level === 'warn') {
                node.warn(`rosbridge: ${text}`);
            }
        };
        conn.client.on('status', onStatus);

        const release = useConnection(node, conn, setStatus, (state) => {
            if (state !== 'connected') return;
            // while the connection was down nothing could arrive: no component went stale because of that
            table.touch();
            showSummary(table.summary());
        });

        node.on('close', (done) => {
            closed = true;
            clearInterval(sweepTimer);
            conn.client.removeListener('status', onStatus);
            unsubscribe();
            release();
            setStatus.clear();
            done();
        });
    }

    RED.nodes.registerType('ros2-diagnostics', Ros2DiagnosticsNode);
};
