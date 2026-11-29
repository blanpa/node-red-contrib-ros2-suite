'use strict';

// ROS diagnostics (diagnostic_msgs/msg/DiagnosticArray on /diagnostics): the
// latest status per component, what changed, and components that went quiet.

const TYPE = 'diagnostic_msgs/msg/DiagnosticArray';

// diagnostic_msgs/msg/DiagnosticStatus: OK=0, WARN=1, ERROR=2, STALE=3
const LEVELS = ['ok', 'warn', 'error', 'stale'];
// how bad a level is: a component without data ranks between a warning and an error
const RANK = { ok: 0, warn: 1, stale: 2, error: 3 };

/**
 * Level name for the `level` of a DiagnosticStatus. It is a `byte`: depending
 * on the rosbridge version a number, a one-character string or base64. A level
 * that cannot be read counts as an error, never as fine.
 */
function levelName(level) {
    let n = level;
    if (typeof n === 'string') {
        if (/^\d+$/.test(n)) n = Number(n);
        else if (n.length === 1) n = n.charCodeAt(0);
        else n = Buffer.from(n, 'base64')[0];
    } else if (n && typeof n === 'object' && typeof n.length === 'number') {
        n = n[0]; // Buffer (CBOR) or a one-element list
    }
    return LEVELS[n] || 'error';
}

/** "motor, /camera" -> ["motor", "/camera"] */
function parseFilter(text) {
    return String(text || '').split(',').map((s) => s.trim().toLowerCase()).filter(Boolean);
}

function keyValues(values) {
    const out = {};
    for (const kv of Array.isArray(values) ? values : []) {
        if (kv && typeof kv.key === 'string') out[kv.key] = kv.value;
    }
    return out;
}

class DiagnosticsTable {
    /** staleAfter: ms without an update until a component counts as stale (0 = never); filter: substrings of name or hardware id */
    constructor(opts = {}) {
        this.staleAfter = opts.staleAfter > 0 ? opts.staleAfter : 0;
        this.filter = Array.isArray(opts.filter) ? opts.filter : parseFilter(opts.filter);
        this.components = new Map(); // name -> {name, level, message, hardwareId, values, at, timedOut}
    }

    _wanted(name, hardwareId) {
        if (!this.filter.length) return true;
        const text = `${name}\n${hardwareId}`.toLowerCase();
        return this.filter.some((f) => text.includes(f));
    }

    /**
     * Take the `status` list of one DiagnosticArray. Returns one report per
     * component in it: {name, level, message, hardwareId, values, previous, changed}.
     * `previous` is the level before, null for a component seen for the first time.
     */
    update(statuses, now = Date.now()) {
        const reports = [];
        for (const s of Array.isArray(statuses) ? statuses : []) {
            if (!s || typeof s !== 'object') continue;
            const name = String(s.name || '').trim();
            const hardwareId = String(s.hardware_id || '');
            if (!name || !this._wanted(name, hardwareId)) continue;
            const before = this.components.get(name);
            const previous = before ? before.level : null;
            const level = levelName(s.level);
            this.components.set(name, {
                name,
                level,
                message: String(s.message || ''),
                hardwareId,
                values: keyValues(s.values),
                at: now,
                timedOut: false
            });
            reports.push(this._report(name, previous));
        }
        return reports;
    }

    /** Mark components without an update for `staleAfter` as stale; returns their reports. */
    sweep(now = Date.now()) {
        const reports = [];
        if (!this.staleAfter) return reports;
        for (const c of this.components.values()) {
            if (c.timedOut || now - c.at < this.staleAfter) continue;
            const previous = c.level;
            c.timedOut = true;
            c.level = 'stale';
            c.message = `no update for ${Math.round((now - c.at) / 1000)} s (was ${previous}${c.message ? `: ${c.message}` : ''})`;
            reports.push(this._report(c.name, previous));
        }
        return reports;
    }

    /** Give every component a fresh grace period, e.g. after the connection was down. */
    touch(now = Date.now()) {
        for (const c of this.components.values()) if (!c.timedOut) c.at = now;
    }

    _report(name, previous) {
        const c = this.components.get(name);
        return {
            name: c.name,
            level: c.level,
            message: c.message,
            hardwareId: c.hardwareId,
            values: c.values,
            previous,
            changed: previous !== c.level
        };
    }

    /** {level, counts: {ok, warn, error, stale}, total, components: [{name, level, message, hardwareId}]}, worst first. */
    summary() {
        const counts = { ok: 0, warn: 0, error: 0, stale: 0 };
        let level = 'ok';
        const components = [];
        for (const c of this.components.values()) {
            counts[c.level]++;
            if (RANK[c.level] > RANK[level]) level = c.level;
            components.push({ name: c.name, level: c.level, message: c.message, hardwareId: c.hardwareId });
        }
        components.sort((a, b) => RANK[b.level] - RANK[a.level] || a.name.localeCompare(b.name));
        return { level, counts, total: components.length, components };
    }
}

module.exports = { TYPE, LEVELS, RANK, levelName, parseFilter, DiagnosticsTable };
