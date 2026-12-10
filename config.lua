-- ============================================================================
-- SHARK UAV Configuration
-- Hardware layout:
--   Computer FRONT -> Tail (Cable Hub on "front")
--   Computer BACK  -> Nose / Flight trajectory (Forward LiDAR on "back")
--   Computer BOTTOM -> Downward LiDAR on "bottom"
--   CEE Signal 1 -> Radio Modem / Antenna
--   CEE Signal 2 -> Fuel Tank Signal Port (0..15)
--   CEE Signal 3 -> Battery Signal Port (0..15)
-- ============================================================================

local config = {}

-- Peripheral sides on the CEE Computer
config.sides = {
    hub       = "front",
    lidarFwd  = "back",
    lidarDown = "bottom",
}

-- Cable Hub (CC ReLinked) analog channels (0..15)
config.channels = {
    rollRight = 0,
    rollLeft  = 1,
    pitchUp   = 2,
    pitchDown = 3,
    throttle  = 4,
}

-- CEE Signal pins
config.cee = {
    radioPin   = 1,
    fuelPin    = 2,
    batteryPin = 3,
    radioChannel = 42,     -- Radio frequency channel for telemetry
    radioLevel   = 15,     -- Radio transmit power level (max)
    telemetryHz  = 2,      -- Telemetry packets per second
}

-- Orientation: back of computer points toward nose (flight direction)
config.computerBackIsForward = true

-- Control polarity multipliers (flip to -1 if an axis acts inverted in flight)
config.invert = {
    roll  = 1,
    pitch = 1,
}

-- Flight envelope & targets (tuned for 22.25 mass, 400 thrust, 64-block LiDAR)
config.flight = {
    tickRate           = 20,       -- Flight loop Hz (dt = 0.05s)
    cruiseAGL          = 40,       -- Target cruise altitude (blocks, inside 64m LiDAR cone)
    minSafeAGL         = 22,       -- Auto climb floor (blocks)
    cruiseSpeed        = 24,       -- Realistic jet airspeed so speed PID never cuts throttle
    takeoffRotateSpeed = 9,        -- Airspeed to start pitching up on takeoff (blocks/s)
    takeoffPitch       = 14,       -- Steady climb-out angle (deg)
    takeoffDoneAGL     = 32,       -- Climb high before transitioning to PATROL
    maxPitchUp         = 18,       -- Nose-up limit (deg)
    maxPitchDown       = -8,       -- Very shallow nose-down limit so it never dives
    maxBank            = 15,       -- Gentle max bank (deg)
    autoLevelBank      = 24,       -- If |roll| exceeds this, drop turning & level wings immediately!
    bankPitchBoost     = 0.30,     -- Extra pitch deg per deg of |bank| to hold altitude in turns
    cruiseThrottle     = 11 / 15,  -- Solid cruise throttle (11/15) so it never loses lift
    minFlightThrottle  = 9 / 15,   -- Safe minimum flight throttle (9/15) - never stalls!
    maxFlightThrottle  = 13 / 15,  -- HARD CAP: max signal 13/15 on thruster!
    maxThrottleSignal  = 13,       -- Absolute hardware clamp (0..15)
}

-- Patrol & SHARK Tracking parameters
config.mission = {
    patrolRadius      = 70,    -- Wider gentle search orbit around home (blocks)
    orbitRadius       = 38,    -- Smooth tracking orbit around player (matches 15 deg bank)
    orbitDirection    = 1,     -- 1 = clockwise, -1 = counter-clockwise
    targetTimeout     = 8.0,   -- Seconds before dropping lost target back to PATROL
    targetTrackShips  = false, -- Set true to also track enemy Sable vehicles/ships
    ignorePlayers     = {      -- Add your own Minecraft username here if you don't want it to track you!
        -- ["YourName"] = true,
    },
    obstacleDist      = 28,    -- Forward LiDAR trigger distance (blocks)
    obstacleClear     = 38,    -- Distance to exit avoidance
    enableResourceRTH = false, -- Disabled until CEE fuel/battery signal ranges are calibrated
    rthFuelLevel      = 2,     -- Auto-RTH when fuel signal <= this (0..15)
    rthBatteryLevel   = 2,     -- Auto-RTH when battery signal <= this (0..15)
    autoLaunch        = false, -- Set true to auto-takeoff on computer boot
}

-- LiDAR scan tuning (Create Propulsion 2.1 max range = 64, max angle = 90)
config.lidar = {
    downRange     = 64,
    downAngle     = 70,       -- Wide cone (deg) for player search
    downRays      = 240,      -- High coverage for player detection
    fwdRange      = 55,
    fwdAngle      = 50,       -- Wide forward cone for 3-sector (L/C/R) smart avoidance + hill detection
    fwdRays       = 64,
}

-- PID Controller gains
-- Outputs are normalized [-1, 1] -> mapped to 0..15 on Cable Hub
config.pid = {
    deadband       = 1.0,  -- Tight deadband so roll leveling kicks in immediately
    maxRollOut     = 0.80, -- Strong leveling authority (up to 12/15) so wings always self-level
    maxPitchOut    = 0.45, -- Smooth elevator cap (max 7/15), no pitch porpoising
    pitchSmooth    = 0.18, -- Low-pass smoothing for rear elevator
    rollSmooth     = 0.30, -- Responsive yet smooth aileron leveling
    throttleSmooth = 0.25, -- Smooth throttle ramp

    -- Inner loop: Roll angle (deg) + Roll rate (deg/s) -> Ailerons
    roll = {
        kp   = 0.025,  -- Firm self-leveling when tilted left or right
        ki   = 0.008,  -- Auto-trims constant roll drift
        kd   = 0.015,  -- Strong gyro damping stops roll overshoot
        iMax = 0.35,
    },
    -- Inner loop: Pitch angle (deg) + Pitch rate (deg/s) -> Rear Elevators (heavily damped!)
    pitch = {
        kp   = 0.011,
        ki   = 0.005,
        kd   = 0.016,  -- Strong gyro damping kills up/down oscillation
        iMax = 0.25,
    },
    -- Outer loop: Altitude error (blocks) -> Target pitch (deg)
    altitude = {
        kp   = 0.45,
        ki   = 0.015,
        kd   = 0.40,
        iMax = 5.0,
    },
    -- Outer loop: Heading error (deg) -> Target bank (deg)
    heading = {
        kp   = 0.35,   -- Gentle turn-in so it never snaps into steep bank
    },
    -- Speed loop: Airspeed error (blocks/s) -> Throttle offset
    speed = {
        kp   = 0.025,
        ki   = 0.006,
        iMax = 0.20,
    },
}

return config
