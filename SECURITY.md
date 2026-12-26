# Security policy

## Reporting a vulnerability

Please do not open a public issue. Report it privately through
[GitHub's private vulnerability reporting](https://github.com/Sparkz400/KinematicsSimulation/security/advisories/new)
with the steps to reproduce. You should get an answer within two weeks.

## Scope

Only the latest release is supported.

The part most exposed is the OPC UA server (`sim-opcua`). It listens on `127.0.0.1` unless `--host` names another
address. It offers Basic256Sha256, Aes128_Sha256_RsaOaep and Aes256_Sha256_RsaPss with Sign and SignAndEncrypt,
accepts only client certificates in its `trusted` folder (unless `--trust-all`), and can require a user name and
password or a user certificate (`--user`, `--user-cert`); without those, anonymous clients get in, and so does any
client on the endpoint without security.

Up to version 1.2.0 its OPC UA library used `rsa` 0.9, whose RSA decryption is not constant-time (RUSTSEC-2023-0071, the
"Marvin" timing side channel): someone who could reach the port and time very many handshakes might have recovered the
server's key. Since 1.2.1 it uses `rsa` 0.10, which fixes that. A server that an older version ran on a network others
could reach should get a new key with `--renew-certificate`. Keep the port off untrusted networks all the same
(loopback by default, a firewall that admits only the PLC otherwise). Details in [docs/plc.md](docs/plc.md#security).

Files from others (configs, machine files, CAD, traces, bundles) are read by the project's own readers, which are fuzzed every
week (`.github/workflows/fuzz.yml`). A file over 1 GB, or a text such as a config over 256 MB, is refused by the app and
`sim-cli` before it is read.

The simulator is not a safety function. Its results must not be used as the only check before running a real machine.
