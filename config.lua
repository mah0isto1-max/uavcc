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

-- Flight envelope & targets (Air-launched KAB / High-altitude Guided UAV)
config.flight = {
    tickRate           = 20,       -- Flight loop Hz (dt = 0.05s)
    cruiseAltY         = 150,      -- Default high-altitude cruise Y (blocks)
    dropClearSec       = 0.8,      -- Delay after release before igniting jet to clear fighter
    dropRecoverSec     = 2.0,      -- Seconds of wings-level pull-out right after drop
    dropAutoTriggerVy  = -3.0,     -- Auto-detect release if ARMED and falling faster than -3 m/s
    cruiseSpeed        = 26,       -- Cruise airspeed (blocks/s)
    maxPitchUp         = 20,       -- Max climb pitch (deg)
    maxPitchDown       = -10,      -- Cruise descent limit (deg)
    terminalMaxDive    = -22,      -- Smooth max descent angle in TERMINAL (deg)
    maxBank            = 26,       -- Crisp bank angle for accurate target tracking (deg)
    autoLevelBank      = 38,       -- Anti-spiral recovery threshold (above maxBank so turns work!)
    bankPitchBoost     = 0.25,     -- Extra pitch deg per deg of |bank| to hold altitude in turns
    cruiseThrottle     = 11 / 15,  -- Solid cruise throttle (11/15)
    minFlightThrottle  = 9 / 15,   -- Safe minimum flight throttle (9/15)
    maxFlightThrottle  = 13 / 15,  -- HARD CAP: max signal 13/15 on thruster!
    maxThrottleSignal  = 13,       -- Absolute hardware clamp (0..15)
}

-- Mission / KAB parameters
config.mission = {
    defaultMode       = "STRIKE", -- "STRIKE" (KAB smooth glide onto X,Z) or "LOITER" (orbit X,Z at alt 150)
    defaultTargetY    = 64,       -- Fallback ground Y before bottom LiDAR sees the ground
    diveStartSlope    = 2.1,      -- Start smooth descent ~180m out from alt 150
    terminalThrottle  = 7 / 15,   -- Steady glide throttle (7/15) so it doesn't stall & drop early
    terminalCutoffDist= 15,       -- Cut engine to 0 only in the final 15m before target
    cruiseMinAGL      = 25,       -- Bottom LiDAR terrain clearance floor during CRUISE
    loiterRadius      = 45,       -- Orbit radius when in LOITER mode (blocks)
    orbitDirection    = 1,        -- 1 = clockwise, -1 = counter-clockwise
    targetTimeout     = 8.0,
    targetTrackShips  = false,
    ignorePlayers     = {},
    obstacleDist      = 28,
    obstacleClear     = 38,
    enableResourceRTH = false,
    rthFuelLevel      = 2,
    rthBatteryLevel   = 2,
    autoLaunch        = false,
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
        kp   = 0.90,   -- Crisp lateral tracking onto target bearing
    },
    -- Speed loop: Airspeed error (blocks/s) -> Throttle offset
    speed = {
        kp   = 0.025,
        ki   = 0.006,
        iMax = 0.20,
    },
}

return config
