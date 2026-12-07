# Security Policy

## Supported Versions

Security fixes go into the latest minor release only:

| Version | Supported          |
| ------- | ------------------ |
| 0.6.x   | :white_check_mark: |
| < 0.6   | :x:                |

To stay on a supported version, use the newest `0.6.x` release, or the Docker image
`ghcr.io/karpizin/xpi-blocks:0.6`, which follows it.

## Python dependencies

CI checks the pinned Python packages (`requirements-amd64.lock`, `requirements-arm64.lock`)
against the PyPA advisory database with `pip-audit` (`scripts/audit-python-deps.py`). A known
vulnerability fails CI unless the exact version is listed in
[`requirements-audit-exceptions.txt`](requirements-audit-exceptions.txt) with the reason. The
current exceptions (Pillow, filelock, setuptools, protobuf) are fixed only in releases that need
Python 3.11 or that ROS 2 Humble's colcon and mediapipe do not accept; the file explains the
exposure of each.

## Reporting a Vulnerability

We take the security of our project seriously. If you find a security vulnerability, please do **not** open a public issue. Instead, please report it privately.

Please send your report to **viacheslav.karpizin@gmail.com**.

In your report, please include:
- A description of the vulnerability.
- Steps to reproduce the issue.
- Any potential impact.

We will acknowledge receipt of your report within 48 hours and provide a timeline for resolution.
