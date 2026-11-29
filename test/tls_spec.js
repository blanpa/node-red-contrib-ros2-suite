'use strict';

// wss:// with a company CA and with client certificates (mutual TLS), through
// Node-RED's own tls-config node.

const assert = require('assert');
const helper = require('node-red-node-test-helper');
const { RosbridgeClient } = require('../lib/rosbridge-client');
const { MockRosbridge } = require('./mock-rosbridge');
const { makeCerts } = require('./tls-certs');

const NODES = [
    require('@node-red/nodes/core/network/05-tls.js'),
    require('../nodes/ros2-connection.js'),
    require('../nodes/ros2-subscribe.js')
];

helper.init(require.resolve('node-red'));

const delay = (ms) => new Promise((r) => setTimeout(r, ms));

async function until(fn, timeout = 3000, what = 'condition') {
    const end = Date.now() + timeout;
    while (Date.now() < end) {
        if (fn()) return;
        await delay(10);
    }
    throw new Error(`timed out waiting for ${what}`);
}

describe('TLS', function () {
    let certs;
    let server; // wss:// with a certificate of the test CA
    let mutual; // the same, and it only lets clients with a certificate of that CA in

    before(async function () {
        this.timeout(20000);
        certs = makeCerts();
        if (!certs) return this.skip(); // no openssl on this machine
        const tls = { key: certs.serverKey, cert: certs.serverCert };
        server = await new MockRosbridge({ tls }).start();
        mutual = await new MockRosbridge({ tls: { ...tls, ca: certs.ca, requestCert: true } }).start();
    });

    after(async function () {
        if (server) await server.stop();
        if (mutual) await mutual.stop();
    });

    describe('client', function () {
        let client;

        afterEach(async function () {
            if (client) await client.close();
            client = null;
        });

        function connect(url, wsOptions) {
            client = new RosbridgeClient({ url, wsOptions, reconnectMin: 50, reconnectMax: 100 });
            client.connect();
            return client;
        }

        it('connects with the CA certificate and verifies the server', async function () {
            connect(server.url, { ca: certs.ca });
            await until(() => client.connected, 3000, 'connection');
        });

        it('explains a server certificate of an unknown CA', async function () {
            connect(server.url, { ca: certs.otherCa });
            await until(() => client.lastError, 3000, 'an error');
            assert.match(client.lastError.message, /select a TLS configuration with the CA certificate, or untick "verify the server certificate"/);
            assert.strictEqual(client.connected, false);
        });

        it('explains a server that wants a client certificate', async function () {
            connect(mutual.url, { ca: certs.ca });
            await until(() => client.lastError && /client certificate/.test(client.lastError.message), 3000, 'the hint');
            assert.match(client.lastError.message, /select a TLS configuration with certificate and key/);
        });
    });

    describe('ros2-connection with a TLS configuration', function () {
        beforeEach(function (done) {
            helper.startServer(done);
        });

        afterEach(async function () {
            await helper.unload();
            await new Promise((r) => helper.stopServer(r));
        });

        const tlsConfig = (extra = {}) => ({ id: 't1', type: 'tls-config', cert: '', key: '', ca: '', verifyservercert: true, ...extra });
        const conn = (mock, extra = {}) => ({
            id: 'c1', type: 'ros2-connection', url: mock.url, tlsConfig: 't1', reconnectMin: 0.05, reconnectMax: 0.2, ...extra
        });
        const user = { id: 'sub', type: 'ros2-subscribe', connection: 'c1', topic: '/chatter', wires: [[]] };

        it('verifies the server against the CA of the configuration', async function () {
            await helper.load(NODES, [tlsConfig(), conn(server), user], { t1: { cadata: certs.ca } });
            const c = helper.getNode('c1');
            await until(() => c.client.connected, 3000, 'connection');
            assert.strictEqual(c.client.wsOptions.rejectUnauthorized, true);
        });

        it('shows its client certificate to a server that asks for one', async function () {
            await helper.load(NODES, [tlsConfig(), conn(mutual), user],
                { t1: { cadata: certs.ca, certdata: certs.clientCert, keydata: certs.clientKey } });
            const c = helper.getNode('c1');
            await until(() => c.client.connected, 3000, 'connection');
            assert.strictEqual([...mutual.sockets][0].clientName, 'node-red-test');
        });

        it('lets the configuration switch the verification off, whatever the tick box says', async function () {
            await helper.load(NODES, [tlsConfig({ verifyservercert: false }), conn(server, { verifyTls: true }), user]);
            const c = helper.getNode('c1');
            await until(() => c.client.connected, 3000, 'connection');
        });

        it('does not connect without the configuration it was told to use', async function () {
            await helper.load(NODES, [conn(server), user]);
            const c = helper.getNode('c1');
            await delay(150);
            assert.strictEqual(c.client.state, 'disconnected');
            assert.strictEqual(server.sockets.size, 0);
            assert.ok(helper.getNode('sub').status.calledWithMatch({ fill: 'red' }));
            assert.match(c.client.lastError.message, /TLS configuration of this connection is not deployed/);
            const res = await helper.request().get('/ros2-suite/c1/topics').expect(503);
            assert.match(res.body.error, /TLS configuration/);
        });

        it('uses the deployed configuration for autocomplete on an edited connection', async function () {
            await helper.load(NODES, [tlsConfig()], { t1: { cadata: certs.ca, certdata: certs.clientCert, keydata: certs.clientKey } });
            const res = await helper.request().post('/ros2-suite/probe/topics')
                .send({ url: mutual.url, tlsConfig: 't1' }).expect(200);
            assert.ok(res.body.some((t) => t.name === '/chatter'));
            const refused = await helper.request().post('/ros2-suite/probe/topics')
                .send({ url: mutual.url, tlsConfig: 'missing' }).expect(503);
            assert.match(refused.body.error, /not deployed/);
        });

        it('warns when the URL is not wss://', async function () {
            const plain = await new MockRosbridge().start();
            try {
                await helper.load(NODES, [tlsConfig(), conn(plain), user], { t1: { cadata: certs.ca } });
                const c = helper.getNode('c1');
                await until(() => c.client.connected, 3000, 'connection');
                assert.ok(c.warn.calledWithMatch(/is not a wss:\/\/ URL/));
            } finally {
                await plain.stop();
            }
        });
    });
});
