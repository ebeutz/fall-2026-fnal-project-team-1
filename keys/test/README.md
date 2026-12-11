# Test signing key

`robocar-test-key.pem` (PKCS#8 PEM, ECDSA P-256) and `robocar-test-cert.pem` (its
self-signed certificate, "CN=Robocar debug", valid 2026–2075) sign every APK that
`scripts/build-apk.sh` builds unless it is given another key, on your machine and in CI
alike. So any build, from any machine or from a CI run, installs over any other as an
update, and the phone keeps its routes, music and settings.

Certificate SHA-256:
`d116b80ede04307e0803bf00ec51c399cf5f3d3409a2a7cfe3a90c9a83df39ee`
(the build prints it, every CI run's summary shows it, and
`apksigner verify --print-certs robocar.apk` reads it from an APK).

**This key is public: it is in the repository.** Anyone who can read the repository can
sign an APK that a phone accepts as an update of this app. That is fine for a test car;
it is not for an app handed to other people. For that, sign with a private key instead:
locally with `ROBOCAR_KEY`/`ROBOCAR_CERT`, in CI with the `ROBOCAR_SIGNING_KEY` and
`ROBOCAR_SIGNING_CERT` secrets (`scripts/ci-signing-key.sh` sets them). A phone that has a
build signed with this key installed must uninstall it before taking one signed with
another key (and the other way round).

Made with `cargo run -p apkpack -- keygen <dir>` (files renamed from `debug-key.pem` and
`debug-cert.pem`).
