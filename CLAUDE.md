# Ward Runner — Claude Context

## Project

Single-tier embedded system: ATmega328P (Arduino) handles everything — line following, junction detection, turn execution, routing, onboard terminal. No Raspberry Pi, no networking in the base build (that's Phase 2, see brief). Full spec in `ward_runner_project_brief.md`.

## Directory Layout

```
Ward-Runner/
├── ward_runner_project_brief.md   ← full hardware/software spec
└── AVR/                           ← Arduino-side code (ATmega328P, bare-metal avr-libc)
    ├── .bare-metal.json           ← arch=avr, mcu=atmega328p, board=arduino-uno
    ├── .clangd                    ← auto-generated
    └── src/
        ├── UART/main.c            ← stub — will hold sensor/terminal test sketches
        └── main.c                 ← stub — combined entrypoint written here later
```

## Bare-Metal NeoVim Mode

Config: `~/.config/nvim/lua/plugins/bare-metal.lua`

Activates when `.bare-metal.json` found walking up from cwd. Key behaviours:
- HAL (drivers) live globally at `~/Bare_Metal/hal/<arch>/<board>/drivers/<name>.h` — NOT inside project
- "Sketch" = first subdir under `src/` (e.g. `src/UART/`) — builds only that dir's `.c` files
- `src/main.c` at top level = combined binary (compiled when buffer is there, not in a sketch)

### Keybinds (`<leader>m` prefix)

| Key | Action |
|-----|--------|
| `<leader>mb` | Build (compile only) |
| `<leader>mu` | Upload (compile → flash AVR) |
| `<leader>mf` | Find/set board port (AVR) |
| `<leader>mh` | HAL browser (telescope) |
| `<leader>mD` | Driver manager (load/unload from HAL) |
| `<leader>mN` | New driver (scaffold in HAL) |
| `<leader>ml` | View build log |

## Global HAL Drivers (reused from Self-drive project)

| Driver | Path | Used by |
|--------|------|---------|
| `uart.h` (USART0) | `~/Bare_Metal/hal/avr/arduino-uno/drivers/uart.h` | Debug/terminal UART |
| `hcsr04.h` | `~/Bare_Metal/hal/avr/arduino-uno/drivers/hcsr04.h` | Obstacle detection |
| `lcd_i2c.h` | `~/Bare_Metal/hal/avr/arduino-uno/drivers/lcd_i2c.h` | Onboard LCD terminal |

New drivers needed for this project (not yet in HAL): IR reflectance line sensor array, MPU6050 (may already exist from Self-drive — check HAL first), L298N motor driver, EEPROM (internal + external 24LC256), button input.

## Hardware

- **AVR:** Arduino Uno (ATmega328P), 16MHz, programmed bare-metal via avr-libc
- **No Raspberry Pi, no WiFi module** in the base build — see brief Section 5 and 14 (Roadmap) for why, and when that changes (Phase 2).

## Current Status

- Project skeleton created, mirrored from Self-drive layout, single-tier (AVR only)
- Next: motor driver + line-following firmware — see `ward_runner_project_brief.md` §15 for full build order
