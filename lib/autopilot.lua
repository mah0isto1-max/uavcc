-- ============================================================================
-- SHARK Fixed-Wing Autopilot & Mission State Machine
-- States: STANDBY -> TAKEOFF -> PATROL <-> TRACK -> AVOID / RTH
-- ============================================================================

local M = require("lib.math3d")

local Autopilot = {}
Autopilot.__index = Autopilot

function Autopilot.new(cfg)
    local self = setmetatable({}, Autopilot)
    self.cfg = cfg

    self.mode = "STANDBY" -- STANDBY, TAKEOFF, PATROL, TRACK, AVOID, RTH
    self.prevMode = "PATROL"
    self.home = nil       -- { x, y, z, heading }
    self.targetAltY = nil -- Desired world Y altitude

    -- Controllers
    self.pidRoll  = M.newPID(cfg.pid.roll)
    self.pidPitch = M.newPID(cfg.pid.pitch)
    self.pidAlt   = M.newPID(cfg.pid.altitude)
    self.pidSpeed = M.newPID(cfg.pid.speed)

    -- Smoothed actuator outputs (prevents jerky elevator/aileron oscillations)
    self.smoothRoll  = 0
    self.smoothPitch = 0
    self.smoothThr   = 0

    -- Debug / HUD outputs
    self.debug = {
        targetPitch    = 0,
        targetRoll     = 0,
        targetHeading  = 0,
        targetAltY     = 0,
        rollCmd        = 0,
        pitchCmd       = 0,
        throttleCmd    = 0,
        rthReason      = nil,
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

function Autopilot:setHome(state)
    self.home = {
        x       = state.pos.x,
        y       = state.pos.y,
        z       = state.pos.z,
        heading = state.heading,
    }
    self.targetAltY = state.pos.y + self.cfg.flight.cruiseAGL
end

function Autopilot:armTakeoff(state)
    self:resetPIDs()
    if state then
        self:setHome(state)
    end
    self.debug.rthReason = nil
    self.mode = "TAKEOFF"
end

function Autopilot:standby()
    self:resetPIDs()
    self.mode = "STANDBY"
end

function Autopilot:setMode(newMode, reason)
    if newMode == self.mode then return end
    self.mode = newMode
    if newMode == "RTH" then
        self.debug.rthReason = reason or "MANUAL"
    end
end

-- Vector-field orbit guidance: smoothly approaches and circles (cx, cz) at radius R
local function computeOrbitHeading(ux, uz, cx, cz, radius, dir)
    local rx = ux - cx
    local rz = uz - cz
    local dist = M.lenXZ(rx, rz)
    if dist < 1.0 then
        return 0
    end
    local bearingFromCenter = M.headingDeg(rx, rz)
    local approach = math.deg(math.atan2(2.0 * (dist - radius), radius))
    return M.wrapDeg(bearingFromCenter + dir * (90.0 + approach))
end

-- Main 20 Hz update: returns rollCmd [-1..1], pitchCmd [-1..1], throttleCmd [0..1]
function Autopilot:update(state, tracker, fuel, battery, dt)
    local fl = self.cfg.flight
    local ms = self.cfg.mission

    if not self.home then
        self:setHome(state)
    end

    -- STANDBY: engine off, surfaces neutral
    if self.mode == "STANDBY" then
        self.debug.targetPitch   = 0
        self.debug.targetRoll    = 0
        self.debug.targetHeading = state.heading
        self.debug.targetAltY    = self.targetAltY or state.pos.y
        self.debug.rollCmd       = 0
        self.debug.pitchCmd      = 0
        self.debug.throttleCmd   = 0
        return 0, 0, 0
    end

    -- Estimate current AGL (prefer fresh bottom LiDAR, fallback to home.y)
    local agl = tracker.agl
    if agl == nil then
        agl = math.max(0, state.pos.y - self.home.y)
    end

    -- Resource failsafe -> Auto-RTH (only if enabled in config and not in TAKEOFF/STABILIZE/RTH)
    if ms.enableResourceRTH and self.mode ~= "TAKEOFF" and self.mode ~= "STABILIZE" and self.mode ~= "RTH" then
        if fuel ~= nil and fuel <= ms.rthFuelLevel then
            self:setMode("RTH", "LOW_FUEL")
        elseif battery ~= nil and battery <= ms.rthBatteryLevel then
            self:setMode("RTH", "LOW_BATT")
        end
    end

    -- Forward obstacle avoidance check (only when well above ground and not in STABILIZE)
    if self.mode ~= "TAKEOFF" and self.mode ~= "STABILIZE" and agl >= fl.minSafeAGL then
        local obs = tracker.obstacleDist
        if self.mode ~= "AVOID" and obs ~= nil and obs < ms.obstacleDist then
            self.prevMode = self.mode
            self.mode = "AVOID"
        elseif self.mode == "AVOID" and (obs == nil or obs > ms.obstacleClear) then
            self.mode = self.prevMode or "PATROL"
        end
    end

    -- Target lock / unlock transitions between PATROL and TRACK
    local target = tracker:getPredictedTarget()
    if self.mode == "PATROL" and target ~= nil then
        self.mode = "TRACK"
    elseif self.mode == "TRACK" and target == nil then
        self.mode = "PATROL"
    end

    -- ========================================================================
    -- Compute desired attitude (targetRoll, targetPitch) and throttle per mode
    -- ========================================================================
    local targetRoll    = 0
    local targetPitch   = 0
    local targetHeading = state.heading
    local targetAltY    = self.home.y + fl.cruiseAGL
    local throttleCmd   = fl.cruiseThrottle

    if self.mode == "STABILIZE" then
        -- Pure wings-level stabilization + solid altitude hold at cruiseAGL
        targetRoll  = 0
        targetAltY  = (tracker.groundY or self.home.y) + fl.cruiseAGL
        local altErr = targetAltY - state.pos.y
        targetPitch = M.clamp(self.pidAlt:update(altErr, dt, state.verticalSpeed), fl.maxPitchDown, fl.maxPitchUp)
        -- Boost throttle toward max when climbing, hold solid cruise throttle when level
        local climbBoost = math.max(0, altErr) * 0.015
        throttleCmd = M.clamp(fl.cruiseThrottle + climbBoost, fl.minFlightThrottle, fl.maxFlightThrottle)

    elseif self.mode == "TAKEOFF" then
        -- Ground run & climb-out (capped at maxFlightThrottle = 8/15)
        targetHeading = self.home.heading
        targetRoll    = 0
        throttleCmd   = fl.maxFlightThrottle

        if state.forwardAirSpeed < fl.takeoffRotateSpeed then
            -- Keep nose level/slightly light on the ground during acceleration
            targetPitch = 2.0
        else
            -- Rotate & climb smoothly
            targetPitch = fl.takeoffPitch
        end

        -- Transition to PATROL once safely airborne
        if agl >= fl.takeoffDoneAGL then
            self.mode = "PATROL"
        end

    elseif self.mode == "AVOID" then
        -- Smart 3D LiDAR avoidance: climb and turn toward the MORE OPEN side (Left vs Right)
        local dir = tracker.avoidDir or ms.orbitDirection
        targetAltY  = state.pos.y + 18
        targetPitch = fl.maxPitchUp * 0.85
        targetRoll  = fl.maxBank * 0.80 * dir
        throttleCmd = fl.maxFlightThrottle

    else
        -- Airborne cruise modes: PATROL, TRACK, RTH
        local cx, cz, radius

        if self.mode == "TRACK" and target ~= nil then
            cx = target.x
            cz = target.z
            radius = ms.orbitRadius
            targetAltY = target.y + fl.cruiseAGL
        elseif self.mode == "RTH" then
            cx = self.home.x
            cz = self.home.z
            radius = ms.orbitRadius
            targetAltY = self.home.y + fl.cruiseAGL
        else -- PATROL
            cx = self.home.x
            cz = self.home.z
            radius = ms.patrolRadius
            if tracker.groundY then
                targetAltY = tracker.groundY + fl.cruiseAGL
            else
                targetAltY = self.home.y + fl.cruiseAGL
            end
        end

        -- Predictive LiDAR terrain following: climb smoothly BEFORE reaching hills ahead
        if tracker.terrainAheadY then
            local hillSafeY = tracker.terrainAheadY + fl.cruiseAGL * 0.85
            if hillSafeY > targetAltY then
                targetAltY = hillSafeY
            end
        end

        -- Terrain floor protection
        if agl < fl.minSafeAGL then
            targetAltY = math.max(targetAltY, state.pos.y + (fl.cruiseAGL - agl))
        end

        -- Lateral guidance: orbit heading + continuous LiDAR obstacle bias
        targetHeading = computeOrbitHeading(state.pos.x, state.pos.z, cx, cz, radius, ms.orbitDirection)
        local hdgErr  = M.wrapDeg(targetHeading - state.heading)
        local lidarBiasBank = 0
        if tracker.clearCenter < 42 then
            -- Gently steer toward the clearer side even before emergency AVOID triggers
            local urgency = M.clamp((42 - tracker.clearCenter) / 20, 0, 1)
            lidarBiasBank = (tracker.avoidDir or 1) * fl.maxBank * 0.6 * urgency
        end
        targetRoll = M.clamp(hdgErr * self.cfg.pid.heading.kp + lidarBiasBank, -fl.maxBank, fl.maxBank)

        -- Vertical guidance: altitude error -> pitch angle (+ bank compensation)
        local altErr = targetAltY - state.pos.y
        local basePitch = self.pidAlt:update(altErr, dt, state.verticalSpeed)
        local bankBoost = math.abs(state.roll) * fl.bankPitchBoost
        targetPitch = M.clamp(basePitch + bankBoost, fl.maxPitchDown, fl.maxPitchUp)

        -- Speed & climb throttle: never cut thrust below safe flying power!
        local speedErr = fl.cruiseSpeed - state.forwardAirSpeed
        local thrOffset = self.pidSpeed:update(speedErr, dt)
        local climbBoost = math.max(0, altErr) * 0.012 + math.max(0, targetPitch) * 0.012
        throttleCmd = M.clamp(
            fl.cruiseThrottle + thrOffset + climbBoost,
            fl.minFlightThrottle,
            fl.maxFlightThrottle
        )
    end

    -- ========================================================================
    -- Anti-Spiral / Auto-Level Protection:
    -- If the UAV ever banks beyond autoLevelBank (24 deg), immediately command
    -- wings level (0 deg) so it always recovers instead of spiraling!
    -- ========================================================================
    if math.abs(state.roll) > (fl.autoLevelBank or 24) then
        targetRoll = 0
    end

    -- ========================================================================
    -- Inner Stabilization Loops (Attitude + Gyro Rate Damping -> Flaps)
    -- ========================================================================
    local db = self.cfg.pid.deadband or 0
    local rollErr  = M.wrapDeg(targetRoll - state.roll)
    local pitchErr = targetPitch - state.pitch
    if math.abs(rollErr)  < db then rollErr  = 0 end
    if math.abs(pitchErr) < db then pitchErr = 0 end

    local maxR = self.cfg.pid.maxRollOut  or 1.0
    local maxP = self.cfg.pid.maxPitchOut or 1.0
    local rawRoll  = M.clamp(self.pidRoll:update(rollErr, dt, state.rollRate), -maxR, maxR)
    local rawPitch = M.clamp(self.pidPitch:update(pitchErr, dt, state.pitchRate), -maxP, maxP)
    local rawThr   = M.clamp(throttleCmd, 0, fl.maxFlightThrottle)

    -- Exponential smoothing filter for silky-smooth elevator, aileron & throttle movement
    local aR = self.cfg.pid.rollSmooth     or 0.35
    local aP = self.cfg.pid.pitchSmooth    or 0.18
    local aT = self.cfg.pid.throttleSmooth or 0.20
    self.smoothRoll  = self.smoothRoll  + (rawRoll  - self.smoothRoll)  * aR
    self.smoothPitch = self.smoothPitch + (rawPitch - self.smoothPitch) * aP
    self.smoothThr   = self.smoothThr   + (rawThr   - self.smoothThr)   * aT

    local rollCmd  = self.smoothRoll
    local pitchCmd = self.smoothPitch
    throttleCmd    = self.smoothThr

    -- Save debug info for HUD & radio telemetry
    self.debug.targetPitch   = targetPitch
    self.debug.targetRoll    = targetRoll
    self.debug.targetHeading = targetHeading
    self.debug.targetAltY    = targetAltY
    self.debug.rollCmd       = rollCmd
    self.debug.pitchCmd      = pitchCmd
    self.debug.throttleCmd   = throttleCmd

    return rollCmd, pitchCmd, throttleCmd
end

return Autopilot
