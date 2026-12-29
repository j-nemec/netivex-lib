# Legacy reference implementation

This directory contains the original experimental
implementations developed for the Dobot Magician
robotic arm during November and December 2026.

## Directory structure

- src/ - Original C source files
- data/ - Experimental CSV measurements
- SHA256SUMS - Original source file checksums

## Purpose

These files serve as a historical and technical
reference for the development of Netivex-lib.

The source files are preserved without modifications.

## Verified HOME operation

Date: 2026-12-29
Operating system: Kubuntu
Source file: src/06_home.c
Result: Successful homing operation

## Integrity verification

Run the following commands from this directory:

    cd src
    sha256sum -c ../SHA256SUMS

## Important

These programs are experimental implementations,
not the final Netivex-lib public API.

Motion examples may initiate physical robot movement.
Review the source code and ensure a safe workspace
before execution.
