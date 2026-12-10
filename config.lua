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
    cruiseAGL          = 28,       -- Target height above ground (blocks)
    minSafeAGL         = 14,       -- Emergency pull-up floor (blocks)
    cruiseSpeed        = 14,       -- Calm, controllable airspeed (blocks/s)
    takeoffRotateSpeed = 9,        -- Airspeed to start pitching up on takeoff (blocks/s)
    takeoffPitch       = 10,       -- Gentle climb-out angle (deg)
    takeoffDoneAGL     = 18,       -- AGL at which TAKEOFF switches to PATROL
    maxPitchUp         = 15,       -- Gentle max nose-up command (deg)
    maxPitchDown       = -12,      -- Gentle max nose-down command (deg)
    maxBank            = 28,       -- Smooth max bank angle for turns (deg)
    bankPitchBoost     = 0.10,     -- Extra pitch deg per deg of |bank|
    cruiseThrottle     = 6 / 15,   -- Baseline cruise throttle (6/15)
    minFlightThrottle  = 3 / 15,   -- Minimum flight throttle (3/15, keeps jet lit)
    maxFlightThrottle  = 8 / 15,   -- HARD CAP: max signal 8/15 on thruster!
}

-- Patrol & SHARK Tracking parameters
config.mission = {
    patrolRadius     = 55,    -- Search orbit radius around home (blocks)
    orbitRadius      = 26,    -- Tracking orbit radius around player (blocks)
    orbitDirection   = 1,     -- 1 = clockwise, -1 = counter-clockwise
    targetTimeout    = 8.0,   -- Seconds before dropping lost target back to PATROL
    targetTrackShips = false, -- Set true to also track enemy Sable vehicles/ships
    ignorePlayers    = {      -- Add your own Minecraft username here if you don't want it to track you!
        -- ["YourName"] = true,
    },
    obstacleDist     = 28,    -- Forward LiDAR trigger distance (blocks)
    obstacleClear    = 38,    -- Distance to exit avoidance
    rthFuelLevel     = 2,     -- Auto-RTH when fuel signal <= this (0..15)
    rthBatteryLevel  = 2,     -- Auto-RTH when battery signal <= this (0..15)
    autoLaunch       = false, -- Set true to auto-takeoff on computer boot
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
    deadband      = 1.5,  -- Ignore tiny angle jitter < 1.5 deg
    maxRollOut    = 0.75, -- Aileron authority (~11/15)
    maxPitchOut   = 0.35, -- VERY gentle elevator cap (max 5/15) to prevent pitch porpoising
    pitchSmooth   = 0.18, -- Low-pass smoothing factor for rear elevator (0.1=ultra smooth, 1.0=instant)
    rollSmooth    = 0.35, -- Smoothness for ailerons
    throttleSmooth= 0.20, -- Smooth throttle ramp

    -- Inner loop: Roll angle (deg) + Roll rate (deg/s) -> Ailerons
    roll = {
        kp   = 0.022,
        ki   = 0.012,  -- Auto-trims constant roll drift
        kd   = 0.010,
        iMax = 0.40,
    },
    -- Inner loop: Pitch angle (deg) + Pitch rate (deg/s) -> Rear Elevators (heavily damped!)
    pitch = {
        kp   = 0.009,  -- Soft proportional gain so it never jerks up/down
        ki   = 0.004,  -- Smooth auto-trim
        kd   = 0.014,  -- Strong gyro damping kills up/down oscillation
        iMax = 0.20,
    },
    -- Outer loop: Altitude error (blocks) -> Target pitch (deg)
    altitude = {
        kp   = 0.35,
        ki   = 0.01,
        kd   = 0.45,
        iMax = 4.0,
    },
    -- Outer loop: Heading error (deg) -> Target bank (deg)
    heading = {
        kp   = 0.65,
    },
    -- Speed loop: Airspeed error (blocks/s) -> Throttle offset
    speed = {
        kp   = 0.025,
        ki   = 0.006,
        iMax = 0.20,
    },
}

return config
