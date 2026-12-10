-- ============================================================================
-- SHARK UAV One-Command Installer & Updater for CC:Tweaked
-- Usage in CraftOS:
--   wget run https://raw.githubusercontent.com/mah0isto1-max/uavcc/main/install.lua
--   wget run https://raw.githubusercontent.com/mah0isto1-max/uavcc/main/install.lua run
--   wget run https://raw.githubusercontent.com/mah0isto1-max/uavcc/main/install.lua test
-- ============================================================================

local BASE_URL = "https://raw.githubusercontent.com/mah0isto1-max/uavcc/main/"

local FILES = {
    "config.lua",
    "startup.lua",
    "test_hardware.lua",
    "install.lua",
    "lib/math3d.lua",
    "lib/hardware.lua",
    "lib/lidar_tracker.lua",
    "lib/autopilot.lua",
}

local args = { ... }
local mode = args[1] or "run" -- "run" | "test" | "only"

if not http then
    error("HTTP API is disabled in CC:Tweaked config! Enable http.enabled = true.")
end

-- Ensure lib directory exists
if not fs.exists("lib") then
    fs.makeDir("lib")
end

local cacheBust = "?t=" .. tostring(os.epoch("utc"))

print("=== KAB Guided UAV Updater v2.1 ===")
for _, path in ipairs(FILES) do
    local url = BASE_URL .. path .. cacheBust
    write("Downloading " .. path .. "... ")
    local res, err = http.get(url)
    if not res then
        print("FAILED!")
        error("Could not download " .. path .. ": " .. tostring(err))
    end
    local content = res.readAll()
    res.close()

    local f = fs.open(path, "w")
    f.write(content)
    f.close()
    print("OK (" .. #content .. " B)")
end

print("=== Update Complete! ===")

if mode == "test" then
    shell.run("test_hardware.lua")
elseif mode == "run" then
    shell.run("startup.lua")
else
    print("Run 'test_hardware' or 'startup' when ready.")
end
