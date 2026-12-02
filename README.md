# artusapi

![Banner](docs/assets/images/common/logo.svg)

**artusapi** is a Python API for controlling the Sarcomere Dynamics ARTUS family of robotic hands over ModbusRTU/ModbusTCP.

See the Sarcomere Dynamics Inc. [Software License](LICENSE) for terms and conditions of use.

For further technical support, contact <info@sarcomeredynamics.com>.

## Table of Contents

- [Supported Hardware](#supported-hardware)
- [Installation](#installation)
- [Usage Guide](#usage-guide)
- [Generated Files](#generated-files)
- [Revision Control](#revision-control)

## Supported Hardware

> [!IMPORTANT]
> Each product in the ARTUS lineup by Sarcomere Dynamics has its own unique wiring, joint maps, and calibration requirements.
>
> Please review the documentation corresponding to your ARTUS hand before powering on the device.

| Product          | Hardware README                                                                                                             |
| ---------------- | --------------------------------------------------------------------------------------------------------------------------- |
| ARTUS Lite/Lite+ | [artus_lite.md](https://github.com/Sarcomere-Dynamics/.github/blob/main/docs/hardware/artus_lite/artus_lite.md)             |
| ARTUS Talos      | [artus_talos.md](https://github.com/Sarcomere-Dynamics/.github/blob/main/docs/hardware/artus_talos/artus_talos.md)          |
| ARTUS Scorpion   | [artus_scorpion.md](https://github.com/Sarcomere-Dynamics/.github/blob/main/docs/hardware/artus_scorpion/artus_scorpion.md) |
| ARTUS Dex        | **WORK IN PROGRESS**                                                                                                        |

## Installation

**artusapi** requires Python 3.10 or newer. That covers the system Python of Ubuntu 22.04 (ROS 2 Humble)
and Ubuntu 24.04 (ROS 2 Jazzy).

Sarcomere Dynamics Inc. recommends installing **artusapi** via [**uv**](https://docs.astral.sh/uv/)

```bash
uv add artusapi
```

However, since stable releases of [**artusapi** are hosted on PyPi](https://pypi.org/project/artusapi/),
**pip** or any alternative package manager may be used instead.

```bash
pip install artusapi
```

For the latest development version of **artusapi**, this repository may be cloned directly from GitHub.

## Usage Guide

[Click here to read a guide on how to interact with **artusapi**.](/docs/guide/guide.md)

> [!WARNING]
> **Targets can be up to one communication period old when they reach the hand** (20 ms at the
> default 50 Hz). Every call that talks to the hand waits for its send slot, and `set_joint_targets()`
> packs its values before it waits. There is no queue: the call blocks, and the values it packed are
> sent when the slot comes. In a streaming loop, call `wait_for_com_freq()` first, compute the targets
> when it returns, then send them; that write goes out at once.
>
> ```python
> while streaming:
>     artus.wait_for_com_freq()          # wait for the send slot
>     targets = compute_targets()        # as late as possible
>     artus.set_joint_targets(targets)   # uses the slot, no second wait
> ```

## Generated Files

`artusapi/common/artus_protocol_robots.py` is generated from Sarcomere's protocol definitions, which the hand's firmware is built from too. Please do not edit it: a test fails if it is changed by hand. To request a change to a value in it, open an issue.

Maintainers: update it with `tools/sync_protocols.py` (run it with `--help` for details).

## Revision Control

|     Date      | Revision |                     Changelog                      | Pip Release |
| :-----------: | :------: | :------------------------------------------------: | :---------: |
| Dec. 02, 2026 |  v3.0.3  |        [2026-12.md](/changelog/2026-12.md)         |   v3.0.3    |
| Dec. 01, 2026 |  v3.0.2  |        [2026-12.md](/changelog/2026-12.md)         |   v3.0.2    |
| Nov. 30, 2026 |  v3.0.1  |        [2026-11.md](/changelog/2026-11.md)         |   v3.0.1    |
| Oct. 09, 2026 |   v3.0   |        [2026-10.md](/changelog/2026-10.md)         |     N/A     |
| Jul. 20, 2026 |   v2.1   |        [2026-07.md](/changelog/2026-07.md)         |   v2.0.0    |
| Dec. 31, 2025 |   v2.0   |        [2025-12.md](/changelog/2025-12.md)         |      -      |
| Jun. 02, 2025 | v1.3.10  |        [2025-06.md](/changelog/2025-06.md)         |   v1.3.10   |
| Apr. 22, 2025 |  v1.1.1  |           readmes/documentation updated            |      -      |
| Nov. 14, 2024 |   v1.1   |               firmware v1.1 release                |    v1.1     |
| Oct. 23, 2024 |  v1.0.2  | awake parameter added, wake up function in connect |   v1.0.1    |
| Oct. 09, 2024 |   v1.0   |                 ARTUS Lite Release                 |    v1.0     |
| Apr. 23, 2024 |  v1.1b   |           Beta release - ARTUS Lite Mk 6           |      -      |
| Nov. 14, 2023 |  v1.0b   |         Initial release - ARTUS Lite Mk 5          |      -      |
