# Driver Station hardware configuration

These names must match `Config.Names` in [Config.java](Config.java).

Ports come from the team's older port list. Check each one against the real wiring.

| Device | Name | Type | Hub | Port |
|---|---|---|---|---|
| Front left drive | `fl` | Motor | Control | 0 |
| Front right drive | `fr` | Motor | Control | 1 |
| Back left drive | `bl` | Motor | Control | 2 |
| Back right drive | `br` | Motor | Control | 3 |
| Pinpoint | `pinpoint` | goBILDA Pinpoint | Control | I2C 2 |
| Backup IMU | `imu` | REV hub IMU | whichever hub has it set up | I2C 0 (built in) |
| Upper shooter | `upper_shooter_motor` (old `nec_shooter`) | Motor | Expansion | 0 |
| Lower shooter | `lower_shooter_motor` (old `pol_shooter`) | Motor | Expansion | 1 |
| Intake | `intake` (old `in`) | Motor | Expansion | 2 |
| Turret | `turret_rotator` | Motor with encoder | **not known** | **not known** |
| Flower bar right | `flower_bar_r` | Servo | Control | 0 |
| Flower bar left | `flower_bar_l` | Servo | Expansion | 0 |
| Hood left | `hood_l` | Servo | **not known** | **not known** |
| Hood right | `hood_r` | Servo | **not known** | **not known** |
| Gate | `gate` | Servo | **not known** | **not known** |

- The old names still work for the two shooters and the intake. Every other name must match exactly.
- Find the turret, hood and gate ports by following the wires, then fill in this table.
- The turret needs its encoder cable plugged in next to its motor port.
- `sort` (Control Hub servo 1) is the old sorter. If it is still configured, the code parks it out of
  the way. If it is gone, leave it out.
- The old colour sensor `col_sens` is not used.
