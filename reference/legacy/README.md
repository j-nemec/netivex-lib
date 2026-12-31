# Legacy reference implementation

Research and experimental development related to
Dobot Magician communication began in July 2026.

The work initially focused on investigating available
software solutions, studying communication protocols,
and exploring direct robot control.

This directory contains original experimental C
implementations preserved from the later development
stages of November and December 2026.

These experiments formed the technical foundation
for the subsequent development of Netivex-lib.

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
