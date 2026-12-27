#!/usr/bin/env bash
# Run a command with named secrets: from the environment when already set,
# otherwise from the OS keychain through fnox. CI and machines without fnox
# keep working by exporting the variables themselves. A secret fnox cannot
# resolve stops the script before the command runs.
#
# Usage: with-secrets.sh NAME [NAME ...] -- command [args ...]
#   tools/with-secrets.sh GEMINI_API_KEY -- uv run python generate.py ...

set -euo pipefail

names=()
while [ $# -gt 0 ] && [ "$1" != "--" ]; do
    names+=("$1")
    shift
done
# At least one name: an empty array under `set -u` is an error in bash 3.2.
[ ${#names[@]} -gt 0 ] && [ "${1:-}" = "--" ] && [ $# -ge 2 ] || {
    echo "usage: with-secrets.sh NAME [NAME ...] -- command [args ...]" >&2
    exit 2
}
shift

missing=()
for name in "${names[@]}"; do
    [ -n "${!name:-}" ] || missing+=("$name")
done
[ ${#missing[@]} -gt 0 ] || exec "$@"

if command -v fnox >/dev/null 2>&1; then
    only=()
    for name in "${missing[@]}"; do
        only+=(--only "$name")
    done
    # fnox reads Google Secret Manager with Application Default Credentials, and
    # the default ones may belong to a work account. The personal login, when
    # there is one, is for fnox alone: the command does not inherit it.
    adc="$HOME/.config/gcloud-personal/application_default_credentials.json"
    if [ -z "${GOOGLE_APPLICATION_CREDENTIALS:-}" ] && [ -f "$adc" ]; then
        export GOOGLE_APPLICATION_CREDENTIALS="$adc"
        set -- env -u GOOGLE_APPLICATION_CREDENTIALS "$@"
    fi
    exec fnox exec --if-missing error "${only[@]}" -- "$@"
fi

echo "with-secrets: ${missing[*]} not set and fnox is not installed; export them first" >&2
exit 1
