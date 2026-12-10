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
    tickRate           = 20,    -- Flight loop Hz (dt = 0.05s)
    cruiseAGL          = 30,    -- Target height above ground (blocks, well inside 64m LiDAR)
    minSafeAGL         = 14,    -- Emergency pull-up floor (blocks)
    cruiseSpeed        = 20,    -- Target airspeed (blocks/s)
    takeoffRotateSpeed = 12,    -- Airspeed to start pitching up on takeoff (blocks/s)
    takeoffPitch       = 14,    -- Pitch angle during climb-out (deg)
    takeoffDoneAGL     = 20,    -- AGL at which TAKEOFF switches to PATROL
    maxPitchUp         = 22,    -- Max nose-up command (deg)
    maxPitchDown       = -18,   -- Max nose-down command (deg)
    maxBank            = 34,    -- Max bank angle for turns (deg)
    bankPitchBoost     = 0.14,  -- Extra pitch deg per deg of |bank| to hold altitude in turns
    cruiseThrottle     = 0.65,  -- Baseline throttle (~10/15) for level cruise
    minFlightThrottle  = 0.27,  -- Minimum throttle in flight (~4/15, keeps jet lit >= 1)
    maxFlightThrottle  = 1.00,  -- Max throttle (15/15)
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
    deadband    = 1.0,  -- Ignore tiny angle jitter < 1 deg
    maxRollOut  = 0.95, -- Full authority (~14/15) to counter wing asymmetry and hold crisp bank
    maxPitchOut = 0.90, -- Strong elevator authority (~14/15) for climb & terrain avoidance

    -- Inner loop: Roll angle (deg) + Roll rate (deg/s) -> Ailerons
    roll = {
        kp   = 0.025,
        ki   = 0.015,  -- Auto-trims any constant roll drift (e.g. asymmetric wing weight)
        kd   = 0.008,
        iMax = 0.50,
    },
    -- Inner loop: Pitch angle (deg) + Pitch rate (deg/s) -> Elevators
    pitch = {
        kp   = 0.028,
        ki   = 0.015,  -- Auto-trims thrust-above-CoM pitch moment
        kd   = 0.009,
        iMax = 0.50,
    },
    -- Outer loop: Altitude error (blocks) -> Target pitch (deg)
    altitude = {
        kp   = 0.70,
        ki   = 0.02,
        kd   = 0.35,
        iMax = 6.0,
    },
    -- Outer loop: Heading error (deg) -> Target bank (deg)
    heading = {
        kp   = 0.80,
    },
    -- Speed loop: Airspeed error (blocks/s) -> Throttle offset
    speed = {
        kp   = 0.035,
        ki   = 0.010,
        iMax = 0.35,
    },
}

return config
