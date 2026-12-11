#!/usr/bin/env bash
# Gives the GitHub CI build (.github/workflows/apk.yml) a private signing key in place of the
# public test key in keys/test/, which every build uses by default. With the test key anyone
# who can read the repository can sign an update the phone accepts; with this one only you.
# A phone switching from builds signed with one key to the other must uninstall the app
# first, which deletes its routes and settings.
#
# Run it on your own machine, once, from the repository:
#   scripts/ci-signing-key.sh [OWNER/REPO]
#
# It
#   1. makes the key with `apkpack keygen` in ~/.config/robocar (or $ROBOCAR_DEBUG_KEY_DIR),
#      unless one is there already. Sign local builds with it too
#      (ROBOCAR_DEBUG_KEY_DIR=~/.config/robocar scripts/build-apk.sh), so CI builds and your
#      own can replace each other on the phone;
#   2. stores it in the repository's Actions secrets ROBOCAR_SIGNING_KEY and
#      ROBOCAR_SIGNING_CERT with the GitHub CLI (`gh auth login` first; you need admin
#      rights on the repository);
#   3. prints the certificate's SHA-256, which every CI run's summary shows too.
#
# The private key never leaves your machine except into the encrypted secret. Keep a copy
# of the key directory somewhere safe (a password manager): GitHub cannot give it back, and
# without it a phone has to uninstall the app before taking a build signed with a new key.
#
# Needs: cargo, gh.
set -euo pipefail

die() { echo "ci-signing-key: $*" >&2; exit 1; }

case "${1:-}" in
  -h|--help) sed -n '2,25p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
esac

root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root"

command -v cargo >/dev/null || die "cargo is not installed (https://rustup.rs)"
command -v gh >/dev/null || die "the GitHub CLI (gh) is not installed (https://cli.github.com)"
gh auth status >/dev/null 2>&1 || die "gh is not logged in: run 'gh auth login' first"

repo=${1:-}
if [ -z "$repo" ]; then
  url=$(git remote get-url origin 2>/dev/null) || die "no 'origin' remote: give OWNER/REPO"
  repo=$(printf '%s\n' "$url" | sed -E 's#^(https://[^/]+/|git@[^:]+:|ssh://git@[^/]+/)##; s#\.git$##')
fi
case "$repo" in
  */*) ;;
  *) die "not OWNER/REPO: '$repo'" ;;
esac

dir=${ROBOCAR_DEBUG_KEY_DIR:-$HOME/.config/robocar}
key=$dir/debug-key.pem
cert=$dir/debug-cert.pem
if [ -f "$key" ] && [ -f "$cert" ]; then
  echo "Using the existing key in $dir."
else
  echo "Making a signing key in $dir."
fi
# Makes the pair only if it is missing, and prints the certificate's SHA-256 either way.
cargo run -q --release -p apkpack -- keygen "$dir"
[ -s "$key" ] && [ -s "$cert" ] || die "no key in $dir"
grep -q 'PRIVATE KEY' "$key" || die "$key is not a PEM private key"
grep -q 'BEGIN CERTIFICATE' "$cert" || die "$cert is not a PEM certificate"

echo "Storing it in $repo's Actions secrets."
gh secret set ROBOCAR_SIGNING_KEY --repo "$repo" < "$key"
gh secret set ROBOCAR_SIGNING_CERT --repo "$repo" < "$cert"

cat <<EOF

Done. The next CI run (a push, or "Run workflow" under Actions) signs with this key; its
summary shows the certificate's SHA-256 above. Back up $dir: the
secret cannot be read back from GitHub.
EOF
