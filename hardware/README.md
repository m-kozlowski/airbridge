# Hardware sources

User documentation: [docs/hardware.md](../docs/hardware.md).

| Path | Content |
|------|---------|
| `wiring/{xiao_sd,xiao,pico}/` | hand-wired variants (schematic only, local symbol library) |
| `pcb/board_interface/` | interface board (edge card) |
| `pcb/board_main_xiao/` | XIAO main board and BAT slots variant |
| `pcb/gerbers/` | gerbers, per board as a directory and a ZIP |
| `pcb/assembly/` | JLCPCB BOM/CPL |
| `schematics/` | PDF and PNG export of each schematic |
| `renders/` | 3D renders of the boards |
| `enclosure/xiao/` | STL for the PCB variant |

## XIAO main board

| Variant | PCB layout | Gerbers and drill files |
|---------|------------|-------------------------|
| Standard, with SMD BAT pads | [main.kicad_pcb](pcb/board_main_xiao/main.kicad_pcb) | [main_xiao.zip](pcb/gerbers/main_xiao.zip) |
| BAT slots, with 0.8 × 1.8 mm plated slots for soldering BAT+ and BAT− from below | [main_bat_slots.kicad_pcb](pcb/board_main_xiao/main_bat_slots.kicad_pcb) | [main_xiao_bat_slots.zip](pcb/gerbers/main_xiao_bat_slots.zip) |

