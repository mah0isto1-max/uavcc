-- ============================================================================
-- KAB Guided UAV One-Command Installer & Updater for CC:Tweaked (Zero-Cache!)
-- Automatically fetches latest commit SHA from GitHub API so raw CDN never
-- serves stale cached files!
-- ============================================================================

local OWNER = "mah0isto1-max"
local REPO  = "uavcc"
local BRANCH = "main"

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

if not fs.exists("lib") then
    fs.makeDir("lib")
end

-- Resolve exact latest commit SHA from GitHub API to completely bypass raw CDN cache
local ref = BRANCH
local apiUrl = "https://api.github.com/repos/" .. OWNER .. "/" .. REPO .. "/commits/" .. BRANCH
local apiRes = http.get(apiUrl, { ["User-Agent"] = "CC-Tweaked-KAB-Updater", ["Cache-Control"] = "no-cache" })
if apiRes then
    local body = apiRes.readAll()
    apiRes.close()
    local sha = body and body:match('"sha"%s*:%s*"([0-9a-f]+)"')
    if sha and #sha >= 7 then
        ref = sha
    end
end

local BASE_URL = "https://raw.githubusercontent.com/" .. OWNER .. "/" .. REPO .. "/" .. ref .. "/"
local cacheBust = "?t=" .. tostring(os.epoch("utc"))

print("=== KAB Updater v2.2 (" .. ref:sub(1, 7) .. ") ===")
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
