# Security policy

This repository provides serial-tone modem and 2G ALE libraries. Applications
feed them received audio and decoded protocol data, which may be malformed or
come from an untrusted transmitter. The libraries do not open a network service
or operate radio hardware on their own.

ALE linking-protection APIs accept key material. Applications own its
provisioning, storage, lifetime and access controls. Linking protection does not
provide confidentiality for message payloads. Report problems in parsing,
buffer handling, protocol state, key handling or the build and release process
privately rather than in a public issue.

## Reporting

Use GitHub's private vulnerability reporting: the **Report a vulnerability** button
on this repository's **Security** tab. I will acknowledge the report as soon as I
can and keep you posted on the fix.

## What is supported

The latest commit on `main`. The tag for each article (for example `part-2`) is a
snapshot that matches its article and is not patched; fixes land on `main`.
