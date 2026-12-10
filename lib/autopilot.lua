-- ============================================================================
-- KAB / Air-Launched Guided Munition & High-Altitude UAV Autopilot (v2.0)
-- Modes:
--   STANDBY   - Safe on pylon / ground (engine = 0, flaps = 0)
--   ARMED     - Waiting for drop from fighter (auto-triggers on fall or SPACE)
--   DROP      - Brief 0.8s clear + 2.0s wings-level recovery after release
--   CRUISE    - Fly straight to target (X, Z) at high altitude (default Y=150)
--   TERMINAL  - KAB dive guidance directly into (X, Y, Z)
--   LOITER    - High-altitude circular orbit over (X, Z) at Y=150
--   STABILIZE - Pure wings-level + altitude hold test mode
-- ============================================================================

local M = require("lib.math3d")

local Autopilot = {}
Autopilot.__index = Autopilot

function Autopilot.new(cfg)
    local self = setmetatable({}, Autopilot)
    self.cfg = cfg

    self.mode       = "STANDBY"
    self.endAction  = cfg.mission.defaultMode or "STRIKE" -- "STRIKE" or "LOITER"
    self.target     = {
        x       = 0,
        y       = cfg.mission.defaultTargetY or 64,
        z       = 0,
        cruiseY = cfg.flight.cruiseAltY or 150,
    }
    self.hasTarget  = false
    self.dropStartT = 0

    -- PID Controllers
    self.pidRoll  = M.newPID(cfg.pid.roll)
    self.pidPitch = M.newPID(cfg.pid.pitch)
    self.pidAlt   = M.newPID(cfg.pid.altitude)
    self.pidSpeed = M.newPID(cfg.pid.speed)

    -- Smoothed outputs
    self.smoothRoll  = 0
    self.smoothPitch = 0
    self.smoothThr   = 0

    -- Live telemetry / HUD debug info
    self.debug = {
        targetPitch   = 0,
        targetRoll    = 0,
        targetHeading = 0,
        targetAltY    = self.target.cruiseY,
        distXZ        = 0,
        rollCmd       = 0,
        pitchCmd      = 0,
        throttleCmd   = 0,
    }

    return self
end

function Autopilot:resetPIDs()
    self.pidRoll:reset()
    self.pidPitch:reset()
    self.pidAlt:reset()
    self.pidSpeed:reset()
    self.smoothRoll  = 0
    self.smoothPitch = 0
    self.smoothThr   = 0
end

function Autopilot:setTarget(x, z, cruiseY, targetY, endAction)
    self.target.x       = x
    self.target.z       = z
    self.target.cruiseY = cruiseY or self.cfg.flight.cruiseAltY or 150
    self.target.y       = targetY or self.cfg.mission.defaultTargetY or 64
    if endAction then
        self.endAction = endAction
    end
    self.hasTarget = true
end

function Autopilot:standby()
    self:resetPIDs()
    self.mode = "STANDBY"
end

function Autopilot:armForDrop()
    self:resetPIDs()
    self.mode = "ARMED"
end

function Autopilot:launchNow()
    self:resetPIDs()
    self.dropStartT = os.epoch("utc") / 1000.0
    self.mode = "DROP"
end

function Autopilot:setMode(newMode)
    if newMode == self.mode then return end
    self.mode = newMode
end

-- Vector-field orbit heading for LOITER mode
local function computeOrbitHeading(ux, uz, cx, cz, radius, dir)
    local rx = ux - cx
    local rz = uz - cz
    local dist = M.lenXZ(rx, rz)
    if dist < 1.0 then return 0 end
    local bearingFromCenter = M.headingDeg(rx, rz)
    local approach = math.deg(math.atan2(2.0 * (dist - radius), radius))
    return M.wrapDeg(bearingFromCenter + dir * (90.0 + approach))
end

-- Main 20 Hz flight update
function Autopilot:update(state, tracker, fuel, battery, dt)
    local fl  = self.cfg.flight
    local ms  = self.cfg.mission
    local now = os.epoch("utc") / 1000.0

    -- Distance & bearing to target (X, Z)
    local dx     = self.target.x - state.pos.x
    local dz     = self.target.z - state.pos.z
    local distXZ = M.lenXZ(dx, dz)
    local brg    = M.headingDeg(dx, dz)
    self.debug.distXZ = distXZ

    -- STANDBY: completely safe
    if self.mode == "STANDBY" then
        self.debug.targetPitch   = 0
        self.debug.targetRoll    = 0
        self.debug.targetHeading = state.heading
        self.debug.targetAltY    = self.target.cruiseY
        self.debug.rollCmd       = 0
        self.debug.pitchCmd      = 0
        self.debug.throttleCmd   = 0
        return 0, 0, 0
    end

    -- ARMED on fighter pylon: wait for drop (auto-detect fall) with engine OFF
    if self.mode == "ARMED" then
        if state.verticalSpeed <= (fl.dropAutoTriggerVy or -3.0) then
            self:launchNow()
        else
            self.debug.targetPitch   = 0
            self.debug.targetRoll    = 0
            self.debug.targetHeading = brg
            self.debug.targetAltY    = self.target.cruiseY
            return 0, 0, 0
        end
    end

    local targetRoll    = 0
    local targetPitch   = 0
    local targetHeading = brg
    local targetAltY    = self.target.cruiseY
    local throttleCmd   = fl.cruiseThrottle

    -- DROP: clear the fighter pylon first, then level wings and ignite jet
    if self.mode == "DROP" then
        local elapsed = now - self.dropStartT
        if elapsed < (fl.dropClearSec or 0.8) then
            -- Clearing the fighter wing: flaps neutral, engine off
            self.debug.targetPitch   = 0
            self.debug.targetRoll    = 0
            self.debug.targetHeading = state.heading
            return 0, 0, 0
        elseif elapsed < (fl.dropClearSec or 0.8) + (fl.dropRecoverSec or 2.0) then
            -- Wings-level stabilization & jet ignition
            targetRoll    = 0
            targetPitch   = 8.0
            targetHeading = state.heading
            throttleCmd   = fl.maxFlightThrottle
        else
            self.mode = "CRUISE"
        end
    end

    if self.mode == "STABILIZE" then
        -- Pure wings-level flight at cruiseAltY (150)
        targetRoll    = 0
        targetHeading = state.heading
        targetAltY    = self.target.cruiseY
        local altErr  = targetAltY - state.pos.y
        targetPitch   = M.clamp(self.pidAlt:update(altErr, dt, state.verticalSpeed), fl.maxPitchDown, fl.maxPitchUp)
        local climbBoost = math.max(0, altErr) * 0.015
        throttleCmd   = M.clamp(fl.cruiseThrottle + climbBoost, fl.minFlightThrottle, fl.maxFlightThrottle)

    elseif self.mode == "CRUISE" then
        -- Fly directly to target (X, Z) at high altitude (e.g. 150)
        targetHeading = brg
        targetAltY    = self.target.cruiseY

        local hdgErr = M.wrapDeg(targetHeading - state.heading)
        targetRoll   = M.clamp(hdgErr * self.cfg.pid.heading.kp, -fl.maxBank, fl.maxBank)

        local altErr    = targetAltY - state.pos.y
        local basePitch = self.pidAlt:update(altErr, dt, state.verticalSpeed)
        local bankBoost = math.abs(state.roll) * fl.bankPitchBoost
        targetPitch     = M.clamp(basePitch + bankBoost, fl.maxPitchDown, fl.maxPitchUp)

        local speedErr   = fl.cruiseSpeed - state.forwardAirSpeed
        local thrOffset  = self.pidSpeed:update(speedErr, dt)
        local climbBoost = math.max(0, altErr) * 0.012 + math.max(0, targetPitch) * 0.012
        throttleCmd      = M.clamp(fl.cruiseThrottle + thrOffset + climbBoost, fl.minFlightThrottle, fl.maxFlightThrottle)

        -- Check arrival / terminal dive trigger
        local altAboveTgt = math.max(10, state.pos.y - self.target.y)
        if self.endAction == "STRIKE" then
            local diveDist = altAboveTgt * (ms.diveStartSlope or 1.4)
            if distXZ <= diveDist then
                self.mode = "TERMINAL"
            end
        else -- LOITER
            if distXZ <= (ms.loiterRadius or 45) * 1.4 then
                self.mode = "LOITER"
            end
        end

    elseif self.mode == "TERMINAL" then
        -- Smooth Glide-Slope Descent with Flight-Path Inertia Compensation
        targetHeading = brg
        local hdgErr  = M.wrapDeg(targetHeading - state.heading)
        targetRoll    = M.clamp(hdgErr * (self.cfg.pid.heading.kp * 1.1), -fl.maxBank, fl.maxBank)

        -- Desired glide angle vs ACTUAL velocity trajectory angle (compensates lift & inertia!)
        local dy = self.target.y - state.pos.y
        local desiredGlide = math.deg(math.atan2(dy, math.max(1.0, distXZ)))
        local actualGlide  = math.deg(math.atan2(state.verticalSpeed, math.max(2.0, state.groundSpeed)))
        local glideErr     = desiredGlide - actualGlide

        targetPitch = M.clamp(desiredGlide + glideErr * 0.65, fl.terminalMaxDive or -45, 5)
        targetAltY  = self.target.y

        -- Bleed speed smoothly so forward inertia doesn't carry UAV past the target
        local cutDist = ms.terminalCutoffDist or 45
        if distXZ <= cutDist and state.groundSpeed > 10 then
            throttleCmd = 0 -- Glide in cleanly on remaining momentum
        elseif state.groundSpeed > 18 then
            throttleCmd = 2 / 15 -- Brake excess speed
        else
            throttleCmd = ms.terminalThrottle or (4 / 15)
        end

    elseif self.mode == "LOITER" then
        -- High-altitude circular loiter over target (X, Z) at cruiseY (150)
        targetHeading = computeOrbitHeading(
            state.pos.x, state.pos.z,
            self.target.x, self.target.z,
            ms.loiterRadius or 45,
            ms.orbitDirection or 1
        )
        local hdgErr  = M.wrapDeg(targetHeading - state.heading)
        targetRoll    = M.clamp(hdgErr * self.cfg.pid.heading.kp, -fl.maxBank, fl.maxBank)

        targetAltY    = self.target.cruiseY
        local altErr  = targetAltY - state.pos.y
        local basePitch = self.pidAlt:update(altErr, dt, state.verticalSpeed)
        local bankBoost = math.abs(state.roll) * fl.bankPitchBoost
        targetPitch   = M.clamp(basePitch + bankBoost, fl.maxPitchDown, fl.maxPitchUp)
        throttleCmd   = M.clamp(fl.cruiseThrottle + math.max(0, altErr) * 0.012, fl.minFlightThrottle, fl.maxFlightThrottle)
    end

    -- Anti-spiral auto-leveling protection
    if math.abs(state.roll) > (fl.autoLevelBank or 28) then
        targetRoll = 0
    end

    -- Inner attitude + gyro-damped PID loops
    local db = self.cfg.pid.deadband or 1.0
    local rollErr  = M.wrapDeg(targetRoll - state.roll)
    local pitchErr = targetPitch - state.pitch
    if math.abs(rollErr)  < db then rollErr  = 0 end
    if math.abs(pitchErr) < db then pitchErr = 0 end

    local maxR = self.cfg.pid.maxRollOut  or 0.80
    local maxP = self.cfg.pid.maxPitchOut or 0.45
    local rawRoll  = M.clamp(self.pidRoll:update(rollErr, dt, state.rollRate), -maxR, maxR)
    local rawPitch = M.clamp(self.pidPitch:update(pitchErr, dt, state.pitchRate), -maxP, maxP)
    local rawThr   = M.clamp(throttleCmd, 0, fl.maxFlightThrottle)

    -- Smooth actuator filtering
    local aR = self.cfg.pid.rollSmooth     or 0.30
    local aP = self.cfg.pid.pitchSmooth    or 0.18
    local aT = self.cfg.pid.throttleSmooth or 0.25
    self.smoothRoll  = self.smoothRoll  + (rawRoll  - self.smoothRoll)  * aR
    self.smoothPitch = self.smoothPitch + (rawPitch - self.smoothPitch) * aP
    self.smoothThr   = self.smoothThr   + (rawThr   - self.smoothThr)   * aT

    self.debug.targetPitch   = targetPitch
    self.debug.targetRoll    = targetRoll
    self.debug.targetHeading = targetHeading
    self.debug.targetAltY    = targetAltY
    self.debug.rollCmd       = self.smoothRoll
    self.debug.pitchCmd      = self.smoothPitch
    self.debug.throttleCmd   = self.smoothThr

    return self.smoothRoll, self.smoothPitch, self.smoothThr
end

return Autopilot
