# Driver Game Pad:
- Left Joy Stick - Forward / Backwards Right / Left
- Right Joy Stick - Turn Robot Clockwise or Counter Clockwise
- Right Trigger - Spin In - Pickup balls
- Left Trigger - Shoot
- A Button - Zero Gyro
- Back -- Home All devices
- Start - Force move to blue x=1.2 y=1.2 - only for testing
- Turret to 0 - POV UP
- Turret to -45 - POV Right
- Home Turret - POV Down
- Turret to 45 - POV Left

# Operator Box Buttons for:
- Intake Tilt Out  - Hit Button 1
- Intake Tilt In - Hit Button 2
- Intake Spinner On - Hit Button 3
- Intake Spinner Off - Hit Button 4
- Climber Deploy - Hit Button 5
- Climber Climb - Hit Button 6
- Climber Down - Retract - Home - Hit Button 7
- Shoot - Turns on shooter waits, then turns on indexer and agitator - Hold Button 9
- Override shot - When in netural zone shot to oposite side - Hold Button 10
- Reverse Indexer - WHile Holding 11
- Intake Spinner Reverse - Hold Button 13
- Turn Off the Shooter - Hit Button 14
- Center turret - Hit Button 15
- Flush Hopper - Hold Button 16

# Test Box Buttons:
- Shooter Fast - Button 1
- Shooter Medium - Button 2
- Shooter Off - Button 3
- Toggle Flap Low to High to Low - Button 4
- Intake Spin In - Button 5
- Intake Spin Out - Button 6
- Intake Spin Stop - Button 7
- Intake Tilt Home - Button 8
- Intake Tilt Delta Out 10 degrees - Button 9
- Intake Tilt Delta In 10 degrees - Button 10
- Indexer On - Button 11
- Indexer Off - Button 12
- Climb Extend a small delta when Pressed - Button 13
- Home Climber - Bytton 14
- Shoot - Button 15
- Lower Flap -- will change to AutoChooser at some point - Button 16


# Automation:
- Turret Angle - Always calculated based upon Odometry - update turret angle constantly - update while shooting
- Flap Level - Always calculated based upon Odometry - update flap position only upon shoot?
- Flap will lower automatically near trench
- Agitator, Indexer and shooter on when shoot button pressed
- Shooter should run at an idle speed while robot runs
- LEDs on side of Robot
     - Green when valid shoot condition
     - Red shoot unavailable
     - Blue Robot in transition zone - near trench or ramp
     - Yellow Shoot valid no scoring possible
- If Robot in alliance zone shoot to two points on own zone
- If target override is held will shot to alternative side

# Motor IDs:
- Front Left: Drive: 1 Encoder: 2 Angle: 3
- Front Right: Drive: 6 Encoder: 5 Angle: 4
- Back Right: Drive: 10 Encoder: 11 Angle: 12
- Back Left: Drive: 9 Encoder: 8 Angle: 7
- Pigeon2: 14
- Shooter Motor: 11 Follow Motor: 10
- Intake Spin Motor: 31 Tilt Motor: 32
- Indexer Motor: 20
- Agitator Motor: 21
- Turret Spin Motor: 22
- PowerHub: 19
- Climber: 34

# Limelight Coordinate Definition 
- +X points forward
- +Y Points to the right
- +Z Points upward 

# Camera Parameters for right facing camera from 3-15-26
|Parameter  |CAD Brady  |CAD Ryan  |JD Measure  |
|---|---:|---:|---:|
Forward or X|-0.2768|-0.2781|
Right or Y|0.0984|0.0984|
Up or Z|0.2056|0.2129|
Pitch|37.5|
Yaw|-90.0|
Roll|0.0|

# Camera Parameters for rear facing camera from 3-15-26
|Parameter  |CAD Brady  |CAD Ryan  |JD Measure  |
|---|---:|---:|---:|
Forward or X|-0.2562|-0.2577|-0.245|
Right or Y|-0.2385|-0.2385|-0.235|
Up or Z|0.2121|0.219|0.221|
Pitch|30.0|
Yaw|180.0|
Roll|0.0|

# You can run spotless in many ways:
- In the command line you can type   ./gradlew spotlessApply
- You can also type shift-crtl p and then find Run Task hit enter and then click on "Format with Spotless"

# Help with java items
- In VSCode Settings: {"[java]": {"spotlessGradle.diagnostics.enable": false}}
- In java to convert degrees to an angle use -> Degrees.of(90)
- In java to convert an RPM value to an angular velocity use -> RPM.of(-500)
