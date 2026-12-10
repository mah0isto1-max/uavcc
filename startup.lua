-- ============================================================================
-- SHARK UAV Onboard Flight Computer (Main Entry Point)
-- Runs 3 parallel coroutines:
--   1) 20 Hz Flight Control & Stabilization Loop (never blocked by LiDAR)
--   2) Async LiDAR Scanner (Player Tracker + AGL + Obstacles) & CEE Telemetry
--   3) Live Terminal HUD & Keyboard Controls
-- ============================================================================

local cfg       = require("config")
local Hardware  = require("lib.hardware")
local Tracker   = require("lib.lidar_tracker")
local Autopilot = require("lib.autopilot")

local hw      = Hardware.new(cfg)
local tracker = Tracker.new(cfg, hw)
local ap      = Autopilot.new(cfg)

-- Shared live state between coroutines
local shared = {
    running    = true,
    shipState  = nil,
    shipError  = nil,
    fuel       = nil,
    battery    = nil,
    lastTelemT = 0,
}

-- Safety wrapper: always neutralize controls on exit or error
local function safeShutdown(errMsg)
    hw:neutral()
    term.setBackgroundColor(colors.black)
    term.setTextColor(colors.white)
    term.clear()
    term.setCursorPos(1, 1)
    if errMsg then
        printError("UAV STOPPED: " .. tostring(errMsg))
    else
        print("SHARK UAV safely disarmed (controls = 0).")
    end
end

-- ============================================================================
-- Coroutine 1: 20 Hz Flight Controller
-- ============================================================================
local function flightLoop()
    local dtTarget = 1.0 / cfg.flight.tickRate
    local lastT = os.epoch("utc") / 1000.0
    local didAutoLaunch = false

    while shared.running do
        local nowT = os.epoch("utc") / 1000.0
        local dt = nowT - lastT
        if dt < 0.01 or dt > 0.5 then dt = dtTarget end
        lastT = nowT

        local st, err = hw:readShipState()
        shared.shipState = st
        shared.shipError = err

        if st then
            if cfg.mission.autoLaunch and not didAutoLaunch then
                didAutoLaunch = true
                ap:armTakeoff(st)
            end

            local rollCmd, pitchCmd, thrCmd = ap:update(
                st, tracker, shared.fuel, shared.battery, dt
            )
            hw:setControls(rollCmd, pitchCmd, thrCmd)
        else
            hw:neutral()
        end

        sleep(dtTarget)
    end
end

-- ============================================================================
-- Coroutine 2: LiDAR Scanning & CEE Radio Telemetry
-- ============================================================================
local function sensorLoop()
    local telemInterval = 1.0 / math.max(0.5, cfg.cee.telemetryHz)
    local step = 0

    while shared.running do
        -- Read CEE Fuel (pin 2) and Battery (pin 3)
        shared.fuel, shared.battery = hw:readResources()

        local st = shared.shipState
        if st then
            -- 1) Fast AGL raycast
            tracker:updateAGL(st)

            -- 2) Downward cone scan for players
            tracker:updateTargetScan()

            -- 3) Forward 3-sector obstacle & terrain scan
            step = step + 1
            if step % 2 == 0 then
                tracker:updateForwardObstacles(st)
            end

            -- 4) Broadcast telemetry packet over CEE Radio (ready for future web dashboard)
            local nowT = os.epoch("utc") / 1000.0
            if (nowT - shared.lastTelemT) >= telemInterval then
                shared.lastTelemT = nowT
                local tgt = tracker:getPredictedTarget()
                hw:sendTelemetry({
                    type     = "shark_telemetry",
                    t        = nowT,
                    mode     = ap.mode,
                    pos      = { x = st.pos.x, y = st.pos.y, z = st.pos.z },
                    vel      = { x = st.vel.x, y = st.vel.y, z = st.vel.z },
                    att      = { pitch = st.pitch, roll = st.roll, heading = st.heading },
                    speed    = st.forwardAirSpeed,
                    agl      = tracker.agl,
                    obstacle = tracker.obstacleDist,
                    fuel     = shared.fuel,
                    battery  = shared.battery,
                    throttle = hw.lastCmd.throttle,
                    target   = tgt,
                })
            end
        end

        sleep(0.1)
    end
end

-- ============================================================================
-- Coroutine 3: Terminal HUD & Key Controls
-- ============================================================================
local function fmt(v, dec)
    if v == nil then return " -- " end
    return string.format("%." .. (dec or 1) .. "f", v)
end

local function drawHUD()
    term.setBackgroundColor(colors.black)
    term.clear()
    term.setCursorPos(1, 1)

    -- Header
    term.setTextColor(colors.cyan)
    write("=== SHARK UAV v1.6 ===")
    term.setCursorPos(26, 1)
    if ap.mode == "TRACK" then
        term.setTextColor(colors.lime)
    elseif ap.mode == "AVOID" or ap.mode == "RTH" then
        term.setTextColor(colors.orange)
    elseif ap.mode == "STANDBY" then
        term.setTextColor(colors.lightGray)
    else
        term.setTextColor(colors.yellow)
    end
    print("[" .. ap.mode .. "]")

    term.setTextColor(colors.white)
    local st = shared.shipState
    if not st then
        term.setTextColor(colors.red)
        print("Ship: " .. tostring(shared.shipError or "WAITING..."))
        term.setTextColor(colors.lightGray)
        print("Assemble ship to enable autopilot.")
    else
        print(string.format("POS: %.1f, %.1f, %.1f", st.pos.x, st.pos.y, st.pos.z))
        print(string.format("ATT: P:%+5.1f R:%+5.1f H:%5.1f", st.pitch, st.roll, st.heading))
        print(string.format("SPD: %5.1f m/s | AGL: %s m", st.forwardAirSpeed, fmt(tracker.agl, 1)))
        print(string.format("TGT: P:%+5.1f R:%+5.1f Y:%.1f",
            ap.debug.targetPitch, ap.debug.targetRoll, ap.debug.targetAltY))
        print(string.format("OUT: RR:%2d RL:%2d PU:%2d PD:%2d THR:%2d",
            hw.lastCmd.rollRight, hw.lastCmd.rollLeft,
            hw.lastCmd.pitchUp, hw.lastCmd.pitchDown, hw.lastCmd.throttle))
    end

    -- Resources & 3-Sector LiDAR status
    term.setTextColor(colors.lightBlue)
    print(string.format("FUEL:%s BATT:%s INV:R%s P%s",
        tostring(shared.fuel or "?"),
        tostring(shared.battery or "?"),
        cfg.invert.roll > 0 and "+" or "-",
        cfg.invert.pitch > 0 and "+" or "-"))
    print(string.format("LIDAR L:%2.0f C:%2.0f R:%2.0f",
        tracker.clearLeft or 0,
        tracker.clearCenter or 0,
        tracker.clearRight or 0))

    -- Tracked Player
    local tgt = tracker:getPredictedTarget()
    if tgt then
        term.setTextColor(colors.lime)
        print(string.format("LOCK: %s (%.1fm, age %.1fs)", tgt.name, tgt.distance, tgt.age))
        print(string.format("  XYZ: %.1f, %.1f, %.1f", tgt.x, tgt.y, tgt.z))
    else
        term.setTextColor(colors.gray)
        print("LOCK: Scanning for players...")
    end

    -- Footer controls
    local _, h = term.getSize()
    term.setCursorPos(1, h - 1)
    term.setTextColor(colors.yellow)
    write("[SPC]Launch/Stop [S]Stab [P]Patrol [H]RTH")
    term.setCursorPos(1, h)
    write("[R]FlipRoll [T]FlipPitch [Q]Quit")
end

local function uiLoop()
    local timer = os.startTimer(0.2)
    while shared.running do
        local ev, p1 = os.pullEvent()
        if ev == "timer" and p1 == timer then
            drawHUD()
            timer = os.startTimer(0.2)
        elseif ev == "key" then
            if p1 == keys.space then
                if ap.mode == "STANDBY" then
                    ap:armTakeoff(shared.shipState)
                else
                    ap:standby()
                end
                drawHUD()
            elseif p1 == keys.s then
                ap:resetPIDs()
                if shared.shipState and not ap.home then
                    ap:setHome(shared.shipState)
                end
                ap:setMode("STABILIZE")
                drawHUD()
            elseif p1 == keys.p then
                if shared.shipState then
                    ap:setMode("PATROL")
                    drawHUD()
                end
            elseif p1 == keys.h then
                ap:setMode("RTH", "MANUAL")
                drawHUD()
            elseif p1 == keys.r then
                cfg.invert.roll = -cfg.invert.roll
                ap:resetPIDs()
                drawHUD()
            elseif p1 == keys.t then
                cfg.invert.pitch = -cfg.invert.pitch
                ap:resetPIDs()
                drawHUD()
            elseif p1 == keys.q then
                shared.running = false
            end
        end
    end
end

-- ============================================================================
-- Start all loops under pcall failsafe
-- ============================================================================
local ok, err = pcall(function()
    parallel.waitForAny(flightLoop, sensorLoop, uiLoop)
end)

safeShutdown(not ok and err or nil)
