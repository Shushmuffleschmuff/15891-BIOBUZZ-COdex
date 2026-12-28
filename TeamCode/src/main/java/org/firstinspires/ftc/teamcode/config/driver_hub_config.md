# Driver Hub hardware configuration

These are the names expected by the current BioBuzz pollen-robot code. Keep the
Control Hub / Expansion Hub port assignments in the Driver Station configuration
matched to the actual wiring on the robot.

## Control Hub
- Drive motors: `fl`, `fr`, `bl`, `br` (existing port assignments retained)
- Pinpoint I2C: `pinpoint` (I2C port 2, retained)
- Flower plunger right servo: `flower_bar_r` (existing servo port retained)

## Expansion Hub
- Lower shooter motor: `lower_shooter_motor` (replaces old `pol_shooter`; old port 1)
- Upper shooter motor: `upper_shooter_motor` (replaces old `nec_shooter`; old port 0)
- Intake motor: `intake` (replaces old `in`; old port 2)
- Flower plunger left servo: `flower_bar_l` (existing servo port retained)
- Turret motor: `turret_rotator` (assign the actual wired motor port)
- Hood left servo: `hood_l` (assign the actual wired servo port)
- Hood right servo: `hood_r` (assign the actual wired servo port)

The old color-sensor / sorter / gate entries are intentionally omitted because the
current robot has one intake and no sorter/gate mechanism. The hood names are
provisional and must match the names configured on the Driver Station.


The hood servo ports and turret motor port still need to be assigned to match the actual wiring.
