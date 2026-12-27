@echo off
rem Raise the astra kernel's version in kernel/Cargo.toml and kernel/Cargo.lock (double-clickable Windows wrapper).
rem Patch by default; pass minor or major for the other parts. Makes no git commit or tag.
cd /d "%~dp0"
node version.mjs %*
