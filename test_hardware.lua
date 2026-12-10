-- ============================================================================
-- SHARK UAV Ground Hardware Self-Test
-- Run this BEFORE first flight to verify flaps, engine, CEE pins, and LiDARs!
-- ============================================================================

local cfg      = require("config")
local Hardware = require("lib.hardware")

local hw = Hardware.new(cfg)

print("=== SHARK UAV HARDWARE SELF-TEST ===")
print("1. ShipAPI:")
if hw:isOnShip() then
    local st = hw:readShipState()
    print(string.format("   OK! Pos=(%.1f, %.1f, %.1f)", st.pos.x, st.pos.y, st.pos.z))
    print(string.format("   Pitch=%.1f  Roll=%.1f  Heading=%.1f", st.pitch, st.roll, st.heading))
    print(string.format("   Fwd=(%.2f, %.2f, %.2f)", st.fwd.x, st.fwd.y, st.fwd.z))
else
    print("   NOT on assembled ship (assemble first for attitude check)")
end

print("2. CEE Signals:")
local fuel, batt = hw:readResources()
print("   Fuel  (pin " .. cfg.cee.fuelPin .. "): " .. tostring(fuel))
print("   Batt  (pin " .. cfg.cee.batteryPin .. "): " .. tostring(batt))
print("   Radio (pin " .. cfg.cee.radioPin .. "): " .. (hw.radio and "CONNECTED" or "NOT FOUND"))

print("3. LiDARs:")
print("   Forward (" .. cfg.sides.lidarFwd .. "): " .. (hw.lidarFwd and "OK" or "MISSING"))
print("   Bottom  (" .. cfg.sides.lidarDown .. "): " .. (hw.lidarDown and "OK" or "MISSING"))
if hw.lidarDown and hw.lidarDown.raycast then
    local ok, hit = pcall(hw.lidarDown.raycast, { range = 64, blocks = true, ownShip = false })
    if ok and hit then
        print(string.format("   Bottom raycast dist = %.1f blocks", hit.distance or -1))
    else
        print("   Bottom raycast: no hit within 64 blocks")
    end
end

print("4. Cable Hub Flap & Thruster Test:")
local tests = {
    { "Roll RIGHT  (ch 0)",  0.7,  0.0, 0.0 },
    { "Roll LEFT   (ch 1)", -0.7,  0.0, 0.0 },
    { "Pitch UP    (ch 2)",  0.0,  0.7, 0.0 },
    { "Pitch DOWN  (ch 3)",  0.0, -0.7, 0.0 },
    { "Thruster    (ch 4, lvl 5)", 0.0, 0.0, 5 / 15 },
}

for _, t in ipairs(tests) do
    print("   Testing " .. t[1] .. "...")
    hw:setControls(t[2], t[3], t[4])
    sleep(0.8)
    hw:neutral()
    sleep(0.3)
end

hw:neutral()
print("=== TEST COMPLETE (all channels set to 0) ===")
