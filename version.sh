#!/bin/bash
# Raise the astra kernel's version in kernel/Cargo.toml and kernel/Cargo.lock.
# Patch by default; pass minor or major for the other parts. Makes no git commit or tag.
cd "$(dirname "$0")" || exit 1
node version.mjs "$@"
