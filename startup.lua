-- ============================================================================
-- KAB / High-Altitude Guided Air-Launched UAV (v2.0)
-- Workflow:
--   1) Enter target coordinates X, Z (and Cruise Altitude Y, default 150)
--   2) Choose mode: [1] STRIKE (KAB dive onto target) or [2] LOITER (orbit at 150)
--   3) Press [A] to ARM on fighter pylon (auto-launches on drop!) or [SPACE] to launch now
-- ============================================================================

local cfg       = require("config")
local Hardware  = require("lib.hardware")
local Tracker   = require("lib.lidar_tracker")
local Autopilot = require("lib.autopilot")

local hw      = Hardware.new(cfg)
local tracker = Tracker.new(cfg, hw)
local ap      = Autopilot.new(cfg)

local TARGET_FILE = "target.dat"

-- Load last saved target coordinates if present
local function loadSavedTarget()
    if not fs.exists(TARGET_FILE) then return end
    local f = fs.open(TARGET_FILE, "r")
    if not f then return end
    local data = textutils.unserialize(f.readAll())
    f.close()
    if type(data) == "table" and data.x and data.z then
        ap:setTarget(data.x, data.z, data.cruiseY, data.y, data.endAction)
    end
end

local function saveTarget()
    local f = fs.open(TARGET_FILE, "w")
    if not f then return end
    f.write(textutils.serialize({
        x         = ap.target.x,
        y         = ap.target.y,
        z         = ap.target.z,
        cruiseY   = ap.target.cruiseY,
        endAction = ap.endAction,
    }))
    f.close()
end

local function promptNumber(label, defaultVal)
    write(label .. " [" .. tostring(defaultVal) .. "]: ")
    local s = read()
    if s == nil or s == "" then return defaultVal end
    local n = tonumber(s)
    return n or defaultVal
end

local function editTargetUI()
    hw:neutral()
    ap:standby()
    term.setBackgroundColor(colors.black)
    term.setTextColor(colors.cyan)
    term.clear()
    term.setCursorPos(1, 1)
    print("=== KAB TARGET SETUP (v2.0) ===")
    term.setTextColor(colors.white)
    print("Enter target coordinates (Enter = keep):")
    print("")

    local tx = promptNumber("Target X", ap.target.x)
    local tz = promptNumber("Target Z", ap.target.z)
    local cy = promptNumber("Cruise Alt Y", ap.target.cruiseY)
    local ty = promptNumber("Ground/Impact Y", ap.target.y)

    print("")
    print("End mode: [1] STRIKE (KAB dive)  [2] LOITER")
    write("Choice [" .. (ap.endAction == "STRIKE" and "1" or "2") .. "]: ")
    local m = read()
    local endMode = ap.endAction
    if m == "1" then endMode = "STRIKE"
    elseif m == "2" then endMode = "LOITER" end

    ap:setTarget(tx, tz, cy, ty, endMode)
    saveTarget()
end

-- Load saved target or ask on first run
loadSavedTarget()
if not ap.hasTarget then
    editTargetUI()
end

-- Shared live state
local shared = {
    running    = true,
    editing    = false,
    shipState  = nil,
    shipError  = nil,
    fuel       = nil,
    battery    = nil,
    lastTelemT = 0,
}

local function safeShutdown(errMsg)
    hw:neutral()
    term.setBackgroundColor(colors.black)
    term.setTextColor(colors.white)
    term.clear()
    term.setCursorPos(1, 1)
    if errMsg then
        printError("KAB STOPPED: " .. tostring(errMsg))
    else
        print("KAB safely disarmed (controls = 0).")
    end
end

-- ============================================================================
-- Coroutine 1: 20 Hz Flight Controller
-- ============================================================================
local function flightLoop()
    local dtTarget = 1.0 / cfg.flight.tickRate
    local lastT = os.epoch("utc") / 1000.0

    while shared.running do
        local nowT = os.epoch("utc") / 1000.0
        local dt = nowT - lastT
        if dt < 0.01 or dt > 0.5 then dt = dtTarget end
        lastT = nowT

        if not shared.editing then
            local st, err = hw:readShipState()
            shared.shipState = st
            shared.shipError = err

            if st then
                local rollCmd, pitchCmd, thrCmd = ap:update(
                    st, tracker, shared.fuel, shared.battery, dt
                )
                hw:setControls(rollCmd, pitchCmd, thrCmd)
            else
                hw:neutral()
            end
        end

        sleep(dtTarget)
    end
end

-- ============================================================================
-- Coroutine 2: Telemetry & Sensors
-- ============================================================================
local function sensorLoop()
    local telemInterval = 1.0 / math.max(0.5, cfg.cee.telemetryHz)
    local step = 0
    while shared.running do
        if not shared.editing then
            shared.fuel, shared.battery = hw:readResources()
            local st = shared.shipState
            if st then
                -- Bottom LiDAR radar altimeter (AGL to ground)
                tracker:updateAGL(st)

                -- Forward LiDAR hill/obstacle check every 2nd cycle
                step = step + 1
                if step % 2 == 0 then
                    tracker:updateForwardObstacles(st)
                end

                local nowT = os.epoch("utc") / 1000.0
                if (nowT - shared.lastTelemT) >= telemInterval then
                    shared.lastTelemT = nowT
                    hw:sendTelemetry({
                        type     = "kab_telemetry",
                        t        = nowT,
                        mode     = ap.mode,
                        endMode  = ap.endAction,
                        pos      = { x = st.pos.x, y = st.pos.y, z = st.pos.z },
                        att      = { pitch = st.pitch, roll = st.roll, heading = st.heading },
                        speed    = st.forwardAirSpeed,
                        agl      = tracker.agl,
                        distXZ   = ap.debug.distXZ,
                        target   = ap.target,
                        fuel     = shared.fuel,
                        battery  = shared.battery,
                        throttle = hw.lastCmd.throttle,
                    })
                end
            end
        end
        sleep(0.15)
    end
end

-- ============================================================================
-- Coroutine 3: HUD & Key Controls
-- ============================================================================
local function drawHUD()
    if shared.editing then return end
    term.setBackgroundColor(colors.black)
    term.clear()
    term.setCursorPos(1, 1)

    term.setTextColor(colors.cyan)
    write("=== KAB GUIDED v2.3 ===")
    term.setCursorPos(26, 1)
    if ap.mode == "TERMINAL" then
        term.setTextColor(colors.red)
    elseif ap.mode == "CRUISE" or ap.mode == "LOITER" then
        term.setTextColor(colors.lime)
    elseif ap.mode == "ARMED" or ap.mode == "DROP" then
        term.setTextColor(colors.orange)
    else
        term.setTextColor(colors.yellow)
    end
    print("[" .. ap.mode .. "]")

    term.setTextColor(colors.yellow)
    print(string.format("DST: X:%.0f Z:%.0f Alt:%.0f (%s)",
        ap.target.x, ap.target.z, ap.target.cruiseY, ap.endAction))

    term.setTextColor(colors.white)
    local st = shared.shipState
    if not st then
        term.setTextColor(colors.red)
        print("Ship: " .. tostring(shared.shipError or "WAITING..."))
    else
        print(string.format("POS: %.0f, %.0f, %.0f | DIST: %.0fm",
            st.pos.x, st.pos.y, st.pos.z, ap.debug.distXZ))
        print(string.format("ATT: P:%+5.1f R:%+5.1f H:%5.1f",
            st.pitch, st.roll, st.heading))
        print(string.format("TGT: P:%+5.1f R:%+5.1f H:%5.1f",
            ap.debug.targetPitch, ap.debug.targetRoll, ap.debug.targetHeading))
        local aglStr = tracker.agl and string.format("%.1fm", tracker.agl) or ">64m"
        print(string.format("SPD:%4.1f | AGL:%s | Vy:%+4.1f",
            st.forwardAirSpeed, aglStr, st.verticalSpeed))
        print(string.format("OUT: RR:%2d RL:%2d PU:%2d PD:%2d THR:%2d",
            hw.lastCmd.rollRight, hw.lastCmd.rollLeft,
            hw.lastCmd.pitchUp, hw.lastCmd.pitchDown, hw.lastCmd.throttle))
    end

    term.setTextColor(colors.lightBlue)
    print(string.format("FUEL:%s BATT:%s INV:R%s P%s",
        tostring(shared.fuel or "?"),
        tostring(shared.battery or "?"),
        cfg.invert.roll > 0 and "+" or "-",
        cfg.invert.pitch > 0 and "+" or "-"))

    local _, h = term.getSize()
    term.setCursorPos(1, h - 1)
    term.setTextColor(colors.yellow)
    write("[A]ArmDrop [SPC]Launch/Stop [S]Stab")
    term.setCursorPos(1, h)
    write("[E]EditXYZ [R]FlipR [T]FlipP [Q]Quit")
end

local function uiLoop()
    local timer = os.startTimer(0.2)
    while shared.running do
        local ev, p1 = os.pullEvent()
        if ev == "timer" and p1 == timer then
            drawHUD()
            timer = os.startTimer(0.2)
        elseif ev == "key" and not shared.editing then
            if p1 == keys.a then
                ap:armForDrop()
                drawHUD()
            elseif p1 == keys.space then
                if ap.mode == "STANDBY" or ap.mode == "ARMED" then
                    ap:launchNow()
                else
                    ap:standby()
                end
                drawHUD()
            elseif p1 == keys.s then
                ap:resetPIDs()
                ap:setMode("STABILIZE")
                drawHUD()
            elseif p1 == keys.e then
                shared.editing = true
                editTargetUI()
                shared.editing = false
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

local ok, err = pcall(function()
    parallel.waitForAny(flightLoop, sensorLoop, uiLoop)
end)

safeShutdown(not ok and err or nil)
