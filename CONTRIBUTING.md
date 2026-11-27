# Contributing to Astra Quad — Tri-Mode Morphing Robot

Thank you for your interest in contributing to **Astra Quad — Tri-Mode Morphing Robot**! Whether you are improving the 3D simulation, developing companion Python scripts, writing embedded firmware, refining mechanical CAD assemblies, or improving documentation, your contributions help advance multi-modal search-and-rescue robotics.

---

## Table of Contents

- [Code of Conduct](#code-of-conduct)
- [How to Contribute](#how-to-contribute)
- [Reporting Bugs](#reporting-bugs)
- [Requesting Features](#requesting-features)
- [Code Style Guidelines](#code-style-guidelines)
- [Hardware Contribution Guidelines](#hardware-contribution-guidelines)
- [Testing Requirements](#testing-requirements)
- [Pull Request Checklist](#pull-request-checklist)

---

## Code of Conduct

This project adheres to the principles of the [Contributor Covenant Code of Conduct (v2.1)](https://www.contributor-covenant.org/version/2/1/code_of_conduct/). By participating in this project—across issues, pull requests, discussions, hardware reviews, and community channels—you are expected to uphold a respectful, welcoming, and harassment-free environment for everyone.

Unacceptable behavior may be reported directly to the project maintainers via repository contact channels. Maintainers reserve the right to remove, edit, or reject contributions that do not align with these standards.

---

## How to Contribute

We follow a standard **Fork → Branch → Pull Request (PR)** workflow:

1. **Fork the repository**
   Click **Fork** on the GitHub repository page to create your own copy under your GitHub account.

2. **Clone your fork locally**
   ```bash
   git clone https://github.com/<your-username>/Tri-Mode-Morphing-Robot.git
   cd Tri-Mode-Morphing-Robot
   ```

3. **Add the upstream remote**
   ```bash
   git remote add upstream https://github.com/lkarthik159/Tri-Mode-Morphing-Robot.git
   ```

4. **Create a descriptive feature or fix branch**
   Always branch off an up-to-date `main` branch:
   ```bash
   git checkout main
   git pull upstream main
   git checkout -b <type>/<short-description>
   ```
   Recommended branch prefixes:
   - `feat/` — new features, locomotion gaits, sensors, or hardware modules
   - `fix/` — bug fixes in firmware, kinematics, simulation, or schematics
   - `hw/` — CAD, PCB, or Bill of Materials (BOM) updates
   - `docs/` — documentation, README, or wiring diagram improvements
   - `test/` — unit tests, hardware-in-the-loop (HIL) scripts, or simulation checks

5. **Make and commit your changes**
   Keep commits focused, atomic, and well-described using [Conventional Commits](https://www.conventionalcommits.org/) style:
   ```bash
   git commit -m "feat(kinematics): clamp radial coxa sector to +-15 deg in tripod gait"
   ```

6. **Sync with upstream and push**
   ```bash
   git fetch upstream
   git rebase upstream/main
   git push -u origin <type>/<short-description>
   ```

7. **Open a Pull Request**
   - Target the `main` branch of the upstream repository.
   - Provide a clear title, summary of changes, motivation, linked issues (e.g., `Closes #42`), and test/verification evidence (screenshots, logs, bench test videos, or simulation output).

---

## Reporting Bugs

Before opening a bug report, please search existing issues to verify it has not already been reported. When filing a new bug report, include:

- **Summary:** A clear, concise description of the unexpected behavior.
- **Subsystem:** Simulation (`index.html`), companion software (Python), firmware (Arduino/ESP32/STM32), or hardware (mechanical/electrical).
- **Environment Details:**
  - OS, browser & version (for Three.js simulation issues)
  - Python version / MCU board & toolchain version (for software/firmware issues)
  - Hardware revision, servo/ESC models, and battery configuration (for physical build issues)
- **Steps to Reproduce:** Minimal, numbered steps or input commands to trigger the bug.
- **Expected vs. Actual Behavior:** What should happen and what actually occurred.
- **Evidence:** Console errors, serial monitor logs, screenshots, or telemetry traces.

> **Safety Note:** If you discover a bug that could cause uncommanded motor spin-up, Li-Po over-discharge, servo stall overheating, or unsafe flight/transition behavior, mark it clearly as **`[SAFETY CRITICAL]`** in the issue title.

---

## Requesting Features

We welcome ideas for new locomotion gaits, autonomy behaviors, sensor integrations, simulation enhancements, and mechanical upgrades. When proposing a feature:

- **Problem Statement:** Describe the operational or engineering limitation you want to solve (e.g., tunnel clearance estimation, transition damping, gas-sensor calibration).
- **Proposed Solution:** Outline how the feature should work, including affected modes (`Crawl`, `Lock & Roll`, `Transform & Fly`), APIs, or hardware interfaces.
- **Constraints & Trade-offs:** Note impacts on All-Up Weight (AUW), Thrust-to-Weight Ratio (TWR), servo torque margins, power budget, or simulation frame rate.
- **Alternatives Considered:** Briefly explain other approaches you evaluated.

For major architectural or hardware redesigns, please open an issue to discuss the design with maintainers before investing significant implementation time.

---

## Code Style Guidelines

Consistent formatting keeps kinematics, telemetry, and embedded control code safe and easy to review.

### Python (PEP 8)

All Python scripts (companion compute, kinematics validation, telemetry parsers, and test suites) must follow **[PEP 8](https://peps.python.org/pep-0008/)**:

- **Indentation & Line Length:** 4 spaces per indentation level; maximum line length of 88–100 characters (prefer 88 for Black compatibility).
- **Naming Conventions:**
  - `snake_case` for functions, methods, variables, and module names
  - `PascalCase` for classes
  - `UPPER_SNAKE_CASE` for constants (e.g., `MAX_COXA_ANGLE_DEG`)
- **Imports:** Group imports in standard PEP 8 order (standard library, third-party packages, local modules), sorted alphabetically within each group.
- **Type Annotations & Docstrings:** Use Python type hints (`typing` / built-in generics) on public functions and document parameters, return values, units (e.g., `rad`, `deg`, `mm`, `kgf`), and raised exceptions using Google- or NumPy-style docstrings.
- **Recommended Tooling:** Format with `black` or `ruff format`, and lint with `ruff` or `flake8`.

### C++ / Arduino Style (Embedded Firmware)

Firmware targeting Arduino-compatible microcontrollers (ESP32, STM32, AVR) must prioritize determinism, memory safety, and readability:

- **Formatting:**
  - 2-space or 4-space indentation (be consistent within a file; 2 spaces is standard for Arduino `.ino`/`.cpp`/`.h`, enforced via `.clang-format` where present).
  - Opening braces `{` on the same line for control statements and functions (`Attach` / K&R style).
  - Maximum line length of 100 characters.
- **Naming Conventions:**
  - `camelCase` for functions, methods, and local variables (e.g., `setServoAngleDeg()`, `coxaTargetRad`)
  - `PascalCase` for classes, structs, and enums (e.g., `HexapodKinematics`, `LocomotionMode`)
  - `UPPER_SNAKE_CASE` for `#define` macros and `constexpr` constants (prefer `constexpr` over `#define` for typed constants)
  - Prefix member variables consistently (e.g., `_jointIndex` or `m_jointIndex`)
- **Embedded Best Practices:**
  - **Avoid dynamic heap allocation** (`String`, `new`, `malloc`) inside `loop()`, ISRs, or real-time control loops; use fixed-size buffers and `snprintf`.
  - **Non-blocking timing:** Never use `delay()` in active locomotion, telemetry, or flight-control loops; use `millis()` / `micros()` state machines or RTOS timers.
  - **Explicit units & bounds:** Always include physical units in variable/function names (`Deg`, `Rad`, `Mm`, `Us`, `Ms`) and clamp actuator commands to safe mechanical hard-stop limits before writing PWM/DShot signals.
  - **Header guards:** Use `#pragma once` or standard `#ifndef ... #define ... #endif` guards in all `.h`/`.hpp` files.
  - **Documentation:** Document pinouts, I2C/SPI/UART addresses, baud rates, and hardware assumptions at the top of driver files.

### Web Simulation (HTML / CSS / JavaScript)

For changes to the Three.js browser simulation (`index.html`):
- Keep frame-loop allocations minimal to preserve real-time rendering performance.
- Use clear, descriptive identifiers, strict equality (`===`), and `const`/`let` rather than `var`.
- Verify all external script URLs are plain, valid HTTPS links (not markdown syntax) and load cleanly in modern browsers.

---

## Hardware Contribution Guidelines

Physical modifications to the Astra Quad platform directly affect structural integrity, flight stability, and safety. All hardware PRs must adhere to the following standards:

### 1. CAD & Mechanical Files
- **Neutral Formats Required:** Always include neutral interchange formats (`.step` / `.stp` for assemblies and parts, `.stl` or `.3mf` for 3D-printable components) alongside native CAD files (SolidWorks, Fusion 360, Onshape, FreeCAD).
- **Printability & Material Specs:** Specify recommended filament/material (e.g., PETG-SF, Carbon-Fiber Nylon, 6061-T6 aluminum), infill percentage, wall count, layer height, and support orientation.
- **Mechanical Constraints:**
  - Preserve **thrust hard-stop geometry** (`0°` horizontal landing stop) so rotor lift transfers into the central space-frame rather than servo gearboxes.
  - Verify **minimum arm radius and propeller clearance** against tunnel and chassis bounds (no prop strike across all leg morph angles).
  - Account for standard fasteners and bearings (e.g., M3 hardware, 695ZZ `5×13×4 mm` bearings).

### 2. Electronics, Schematics & PCBs
- Provide editable source files (KiCad `.kicad_sch` / `.kicad_pcb`) **and** exported review artifacts (PDF schematics, Gerber files, pick-and-place CSV, and 3D board renders).
- Clearly label power rails (`VBAT` 4S/6S, `5V` logic, servo buck rail), current ratings, trace widths for high-current ESC paths, and I2C/UART/PWM pin assignments.
- Include reverse-polarity, ESD, or flyback protection considerations where modifying power distribution or inductive loads.

### 3. Bill of Materials (BOM) & Weight Budget
- Update the BOM with exact part numbers, quantities, unit mass (in grams), supplier links or generic equivalents, and estimated cost.
- Document the **delta in All-Up Weight (AUW)** and recalculate the **Thrust-to-Weight Ratio (TWR)**—flight configurations must maintain a **minimum 2:1 TWR** and verify servo dynamic torque margins.

---

## Testing Requirements

All pull requests must be verified before merge. Include the exact commands run and observed results in your PR description.

### Software & Simulation
- **3D Simulation (`index.html`):**
  - Open the simulation in a modern desktop browser (Chrome/Firefox/Edge) with DevTools open and confirm **zero console errors or uncaught exceptions**.
  - Exercise all three locomotion modes (`1` Crawl, `2` Lock & Roll, `3` Transform & Fly), **Auto Mission**, camera controls, and HUD overlays.
  - Verify smooth transition animations and confirm no leg-crossing or visual geometry collisions.
- **Python Code:**
  - Run unit and kinematics tests (e.g., `pytest`) with 100% pass rate for all new and modified modules.
  - Run style/lint checks (`ruff check` / `flake8`) with zero warnings or errors.
  - Validate boundary conditions (IK sector clamping `±15°`, zero/NaN inputs, mode transition state guards).

### Embedded Firmware (C++ / Arduino)
- **Compilation:** Must compile cleanly with **zero warnings** (`-Wall -Wextra`) for all target boards (e.g., ESP32, STM32 F405) via Arduino IDE or PlatformIO (`pio run`).
- **Bench & Safety Verification:**
  - **Propellers MUST be removed** during initial ESC/motor spin-direction, PWM, and mode-transition bench tests.
  - Verify emergency stop / disarm paths and watchdog behavior.
  - Confirm servo angle limits do not exceed physical hard-stops under load or during Crawl-to-Fly morph sequences.

### Hardware & Mechanical
- **Fit & Clearance Check:** Provide CAD interference/clearance check screenshots or physical test-fit photos for modified joints, motor mounts, or sensor pods.
- **Load & Endurance Verification:** For structural or actuator changes, document static load test results, thermal checks (servo/ESC/buck temperature), or tethered hover stability observations.

---

## Pull Request Checklist

Before submitting your PR, confirm that:

- [ ] Your branch is rebased onto the latest `upstream/main`.
- [ ] Code conforms to the [Python PEP 8](#python-pep-8) or [C++ / Arduino](#c--arduino-style-embedded-firmware) style guidelines.
- [ ] All relevant simulation, unit, compilation, or hardware bench tests pass (and safety notes are included if hardware/firmware is affected).
- [ ] Documentation (`README.md`, comments, pinouts, or BOM tables) is updated to reflect your changes.
- [ ] Hardware PRs include neutral CAD/schematic exports (`.step`/`.stl`/PDF/Gerbers) and updated mass/TWR impact.
- [ ] Your PR description clearly explains **what** changed, **why**, and **how it was tested**.
