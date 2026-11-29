'use strict';

// Throwaway certificates for the TLS tests, made with the openssl command line
// tool: a CA, a server certificate for 127.0.0.1 and a client certificate.
// Returns null when openssl is not installed, so the tests can skip.

const { execFileSync } = require('child_process');
const fs = require('fs');
const os = require('os');
const path = require('path');

function makeCerts() {
    const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'ros2-suite-tls-'));
    const at = (name) => path.join(dir, name);
    const openssl = (...args) => execFileSync('openssl', args, { cwd: dir, stdio: 'pipe' });
    const key = ['-newkey', 'ec', '-pkeyopt', 'ec_paramgen_curve:prime256v1', '-nodes'];
    try {
        try {
            openssl('version');
        } catch (err) {
            if (err.code === 'ENOENT') return null;
            throw err;
        }
        const ca = (name) => openssl('req', '-x509', ...key, '-keyout', `${name}.key`, '-out', `${name}.crt`, '-days', '2',
            '-subj', `/CN=${name}`, '-addext', 'basicConstraints=critical,CA:TRUE');
        const signed = (name, cn, ext) => {
            openssl('req', '-new', ...key, '-keyout', `${name}.key`, '-out', `${name}.csr`, '-subj', `/CN=${cn}`);
            fs.writeFileSync(at(`${name}.ext`), ext);
            openssl('x509', '-req', '-in', `${name}.csr`, '-CA', 'ca.crt', '-CAkey', 'ca.key', '-CAcreateserial',
                '-out', `${name}.crt`, '-days', '2', '-extfile', `${name}.ext`);
        };
        ca('ca');
        ca('other-ca');
        signed('server', '127.0.0.1', 'subjectAltName=IP:127.0.0.1,DNS:localhost\n');
        signed('client', 'node-red-test', 'extendedKeyUsage=clientAuth\n');
        const read = (name) => fs.readFileSync(at(name), 'utf8');
        return {
            ca: read('ca.crt'),
            otherCa: read('other-ca.crt'),
            serverCert: read('server.crt'),
            serverKey: read('server.key'),
            clientCert: read('client.crt'),
            clientKey: read('client.key')
        };
    } finally {
        fs.rmSync(dir, { recursive: true, force: true });
    }
}

module.exports = { makeCerts };
