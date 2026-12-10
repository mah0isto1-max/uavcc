-- ============================================================================
-- Hardware Abstraction Layer (ShipAPI, CableHub, CEE Signals & Radio, LiDARs)
-- ============================================================================

local M = require("lib.math3d")

local Hardware = {}
Hardware.__index = Hardware

function Hardware.new(cfg)
    local self = setmetatable({}, Hardware)
    self.cfg = cfg

    -- Wrap Cable Hub on front side
    self.hub = peripheral.wrap(cfg.sides.hub)
    if not self.hub or not self.hub.setAnalogChannel then
        error("Cable Hub not found on side '" .. tostring(cfg.sides.hub) .. "'")
    end

    -- Wrap LiDARs (optional graceful fallback if temporarily missing)
    self.lidarFwd  = peripheral.wrap(cfg.sides.lidarFwd)
    self.lidarDown = peripheral.wrap(cfg.sides.lidarDown)

    -- Setup CEE Radio Modem on signal pin 1 (if present)
    self.radio = nil
    self.hasCEE = (type(cee) == "table")
    if self.hasCEE then
        local ok, modem = pcall(cee.getModem, cfg.cee.radioPin)
        if ok and modem then
            self.radio = modem
            pcall(modem.setChannel, cfg.cee.radioChannel)
            pcall(modem.setLevel, cfg.cee.radioLevel)
        end
    end

    self.lastCmd = {
        rollRight = 0, rollLeft = 0,
        pitchUp = 0, pitchDown = 0,
        throttle = 0,
    }

    return self
end

-- Check if computer is currently assembled on a Create Aeronautics / Sable ship
function Hardware:isOnShip()
    if type(ship) ~= "table" then return false end
    local ok, res = pcall(ship.isOnShip)
    return ok and res == true
end

-- Read complete flight telemetry state from Create Propulsion ShipAPI
function Hardware:readShipState()
    if not self:isOnShip() then
        return nil, "Not on an assembled ship"
    end

    local pos     = ship.getPosition()
    local vel     = ship.getVelocity("world")
    local airVel  = ship.getAirVelocity("world")
    local angVel  = ship.getAngularVelocity("world") -- degrees/s in world frame
    local comp    = ship.getComputerAxes("world")    -- {forward, right, up}

    if not pos or not vel or not comp or not comp.forward then
        return nil, "Incomplete ship telemetry"
    end

    -- Transform computer axes -> UAV axes
    -- User's computer BACK faces forward along flight trajectory
    local fwd, right, up
    if self.cfg.computerBackIsForward then
        fwd   = M.neg(comp.forward)
        right = M.neg(comp.right)
        up    = comp.up
    else
        fwd   = comp.forward
        right = comp.right
        up    = comp.up
    end

    -- Euler attitude in degrees (aircraft convention):
    --   pitch > 0: nose UP
    --   roll  > 0: right wing DOWN (banking right)
    --   heading:   0 = North (-Z), +90 = East (+X), 180 = South (+Z), -90 = West (-X)
    local pitch   = math.deg(math.asin(M.clamp(fwd.y, -1, 1)))
    local roll    = math.deg(math.atan2(-right.y, up.y))
    local heading = M.headingDeg(fwd.x, fwd.z)

    -- Body angular rates (deg/s) using exact right-handed triad (fwd x up = right):
    --   +angVel along +right -> nose pitches UP   (+pitchRate)
    --   +angVel along +fwd   -> banks RIGHT       (+rollRate)
    --   +angVel along +up    -> yaws LEFT         (-yawRate)
    local pitchRate =  M.dot(angVel, right)
    local rollRate  =  M.dot(angVel, fwd)
    local yawRate   = -M.dot(angVel, up)

    -- Speeds
    local groundSpeed   = M.lenXZ(vel.x, vel.z)
    local verticalSpeed = vel.y
    local airSpeedVec   = airVel or vel
    -- Forward airspeed component (how fast air flows over the wings)
    local forwardAirSpeed = M.dot(airSpeedVec, fwd)
    local totalAirSpeed   = M.len(airSpeedVec)

    return {
        pos             = pos,
        vel             = vel,
        airVel          = airSpeedVec,
        fwd             = fwd,
        right           = right,
        up              = up,
        pitch           = pitch,
        roll            = roll,
        heading         = heading,
        pitchRate       = pitchRate,
        rollRate        = rollRate,
        yawRate         = yawRate,
        groundSpeed     = groundSpeed,
        verticalSpeed   = verticalSpeed,
        forwardAirSpeed = forwardAirSpeed,
        airSpeed        = totalAirSpeed,
    }
end

-- Drive Cable Hub channels safely (roll/pitch in [-1, 1], throttle in [0, 1])
--   rollCmd  > 0 -> roll right (ch 0), rollCmd  < 0 -> roll left (ch 1)
--   pitchCmd > 0 -> pitch up   (ch 2), pitchCmd < 0 -> pitch down (ch 3)
--   throttleCmd in [0, 1] -> ch 4 (0..15)
function Hardware:setControls(rollCmd, pitchCmd, throttleCmd)
    local ch = self.cfg.channels
    rollCmd  = M.clamp(rollCmd  * self.cfg.invert.roll,  -1, 1)
    pitchCmd = M.clamp(pitchCmd * self.cfg.invert.pitch, -1, 1)
    throttleCmd = M.clamp(throttleCmd, 0, 1)

    local rr, rl = 0, 0
    if rollCmd >= 0 then
        rr = M.round(rollCmd * 15)
    else
        rl = M.round(-rollCmd * 15)
    end

    local pu, pd = 0, 0
    if pitchCmd >= 0 then
        pu = M.round(pitchCmd * 15)
    else
        pd = M.round(-pitchCmd * 15)
    end

    local thr = M.round(throttleCmd * 15)

    -- Only transmit changed channels to minimize overhead
    local lc = self.lastCmd
    if rr ~= lc.rollRight then self.hub.setAnalogChannel(ch.rollRight, rr); lc.rollRight = rr end
    if rl ~= lc.rollLeft  then self.hub.setAnalogChannel(ch.rollLeft,  rl); lc.rollLeft  = rl end
    if pu ~= lc.pitchUp   then self.hub.setAnalogChannel(ch.pitchUp,   pu); lc.pitchUp   = pu end
    if pd ~= lc.pitchDown then self.hub.setAnalogChannel(ch.pitchDown, pd); lc.pitchDown = pd end
    if thr ~= lc.throttle then self.hub.setAnalogChannel(ch.throttle,  thr); lc.throttle = thr end
end

-- Set all surfaces neutral and cut engine
function Hardware:neutral()
    local ch = self.cfg.channels
    pcall(self.hub.setAnalogChannel, ch.rollRight, 0)
    pcall(self.hub.setAnalogChannel, ch.rollLeft,  0)
    pcall(self.hub.setAnalogChannel, ch.pitchUp,   0)
    pcall(self.hub.setAnalogChannel, ch.pitchDown, 0)
    pcall(self.hub.setAnalogChannel, ch.throttle,  0)
    self.lastCmd = { rollRight = 0, rollLeft = 0, pitchUp = 0, pitchDown = 0, throttle = 0 }
end

-- Read fuel (pin 2) and battery (pin 3) analog levels (0..15) from CEE Signal Ports
function Hardware:readResources()
    local fuel, battery = nil, nil
    if self.hasCEE then
        local okF, valF = pcall(cee.getAnalog, self.cfg.cee.fuelPin)
        if okF and type(valF) == "number" then fuel = valF end

        local okB, valB = pcall(cee.getAnalog, self.cfg.cee.batteryPin)
        if okB and type(valB) == "number" then battery = valB end
    end
    return fuel, battery
end

-- Broadcast telemetry packet over CEE Radio Modem (ready for ground station / web UI)
function Hardware:sendTelemetry(packet)
    if not self.radio then return false end
    -- Prefer publish("uav_telemetry", packet) and fall back to transmit(packet)
    local ok = pcall(self.radio.transmit, packet)
    return ok
end

return Hardware
