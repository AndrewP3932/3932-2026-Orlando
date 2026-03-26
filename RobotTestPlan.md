Test plan:

- Connect to robot radio
- Deploy current branch to robot for testing.
- Verify Joysticks are connected, powered, and configured
  - Driver = 0
  - Test box = 1
- ENABLE robot
- Ensure turret is facing forward
- Home turret (Dpad Down)
- Fwd turret (Dpad Up)
- Shooter Slow/Fast.
  - Confirm shooter is spinning correct direction
- Toggle Flap button
  - Verify Flap toggles back and forth
- Intake In/Out button
  - Verify corret direction.
- Delta In/Out -
  -Verify intake movement.
- Indexer On/Off
  0 Veruft
- Agitator On/Off


- Push Start on Driver Controller (homes to 1.2, 1.2, -180 on Blue side pointing )
 - facing 180* (0* is facing the red direction)
- press shoot
  - observe the turret points at the Hub (CCW toward Hub) and speeds up.
- Dpad Down - Home Turret
- Dpad Up - Forward
- Dpad Left - -45* (rotate CCW)
- Dpad Right - +45* (rotate CW)
- Drive to center field (2, 4) in meters
  - Press shoot
    - observe the turret faces center (toward the hub) and speeds up.
- Drive to right field (4, 4) in meters
  - Press shoot, observe the turret faces (CW toward Hub) at the Hub and speeds up
- Hold shoot, drive and observe the turret follows the target
- Validate that Netral Zone and Transition Zone flags are correct as robot moves -- look to log

- REPEAT for opposite alliance
  - set alliance
  - restart robot code to get new alliance

- Validate that Netral Zone and Transition Zone flags are correct as robot moves -- look to log

## KNOWN PROBLEMS:
- Turret Homing is off by a couple degrees


## TODO:
- Add visualization to AdvScope to see Turret direction

- Verify Speeds
  - Tachometer?
- Verify movement
  - Forward 1m, backward 1m, confirm no drift from origin.
  - Rotate 360 CW, then 360 CCW and confirm no drift from origin
