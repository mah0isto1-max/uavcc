-- ============================================================================
-- LiDAR Sensor Fusion & SHARK Target Tracker
--   Downward LiDAR ("bottom"):
--     1) Single straight-down raycast -> accurate AGL (height above ground)
--     2) Cone scan (players = true, optionally subLevels) -> target lock & velocity
--   Forward LiDAR ("back"):
--     Narrow forward cone scan (blocks = true) -> obstacle avoidance distance
-- ============================================================================

local M = require("lib.math3d")

local Tracker = {}
Tracker.__index = Tracker

function Tracker.new(cfg, hw)
    local self = setmetatable({}, Tracker)
    self.cfg = cfg
    self.hw  = hw

    -- Altitude above ground (AGL)
    self.agl         = nil
    self.groundY     = nil
    self.aglTime     = 0

    -- Forward obstacle distance
    self.obstacleDist = nil
    self.obstacleTime = 0

    -- Currently tracked target (player or ship)
    self.target = nil
    -- target = {
    --   id, name, kind,
    --   x, y, z,
    --   vx, vy, vz,
    --   lastSeen, distance
    -- }

    self.lastScanHits = 0
    return self
end

local function nowSec()
    return os.epoch("utc") / 1000.0
end

-- Update AGL via fast straight-down raycast on bottom LiDAR
function Tracker:updateAGL(shipState)
    local lidar = self.hw.lidarDown
    if not lidar or not lidar.raycast then return end

    local ok, hit = pcall(lidar.raycast, {
        range     = self.cfg.lidar.downRange,
        blocks    = true,
        fluids    = true,
        entities  = false,
        players   = false,
        subLevels = false,
        ownShip   = false,
    })

    if ok and type(hit) == "table" and hit.position and shipState then
        -- Vertical distance from UAV to hit point (accurate even when banked!)
        local dy = shipState.pos.y - hit.position.y
        if dy >= 0 and dy <= 100 then
            self.agl     = dy
            self.groundY = hit.position.y
            self.aglTime = nowSec()
        end
    end
end

-- Update forward obstacle distance via narrow cone scan on forward ("back") LiDAR
function Tracker:updateForwardObstacles()
    local lidar = self.hw.lidarFwd
    if not lidar or not lidar.scan then return end

    local ok, hits = pcall(lidar.scan, {
        range     = self.cfg.lidar.fwdRange,
        angle     = self.cfg.lidar.fwdAngle,
        rays      = self.cfg.lidar.fwdRays,
        blocks    = true,
        fluids    = false,
        entities  = false,
        players   = false,
        subLevels = true,
        ownShip   = false,
    })

    local minDist = nil
    if ok and type(hits) == "table" then
        for _, h in ipairs(hits) do
            if type(h) == "table" and type(h.distance) == "number" then
                if not minDist or h.distance < minDist then
                    minDist = h.distance
                end
            end
        end
    end

    self.obstacleDist = minDist
    self.obstacleTime = nowSec()
end

-- Scan downward cone for players (and optionally Sable ships)
function Tracker:updateTargetScan()
    local lidar = self.hw.lidarDown
    if not lidar or not lidar.scan then return end

    local ok, hits = pcall(lidar.scan, {
        range     = self.cfg.lidar.downRange,
        angle     = self.cfg.lidar.downAngle,
        rays      = self.cfg.lidar.downRays,
        blocks    = false,
        fluids    = false,
        entities  = false,
        players   = true,
        subLevels = self.cfg.mission.targetTrackShips == true,
        ownShip   = false,
    })

    local tNow = nowSec()

    if not ok or type(hits) ~= "table" then
        self:expireTarget(tNow)
        return
    end

    self.lastScanHits = #hits

    -- Pick best candidate: prefer currently locked target ID, else nearest valid player
    local best = nil
    local ignore = self.cfg.mission.ignorePlayers or {}

    for _, h in ipairs(hits) do
        if type(h) == "table" and h.position then
            local ent = h.entity
            local cand = nil

            if type(ent) == "table" then
                local name = ent.name or "Player"
                if not ignore[name] then
                    cand = {
                        id       = tostring(ent.id or name),
                        name     = name,
                        kind     = ent.kind or "player",
                        x        = (ent.position and ent.position.x) or h.position.x,
                        y        = (ent.position and ent.position.y) or h.position.y,
                        z        = (ent.position and ent.position.z) or h.position.z,
                        distance = h.distance or 999,
                    }
                end
            elseif h.ship and self.cfg.mission.targetTrackShips then
                local sid = tostring(h.id or "ship")
                cand = {
                    id       = sid,
                    name     = "Ship:" .. sid:sub(1, 6),
                    kind     = "ship",
                    x        = h.position.x,
                    y        = h.position.y,
                    z        = h.position.z,
                    distance = h.distance or 999,
                }
            end

            if cand then
                if not best then
                    best = cand
                elseif self.target and cand.id == self.target.id then
                    -- Strongly prefer staying locked on our current target
                    best = cand
                    break
                elseif cand.distance < best.distance then
                    best = cand
                end
            end
        end
    end

    if best then
        if self.target and self.target.id == best.id then
            -- Alpha-beta velocity estimation for smooth tracking of moving players
            local dt = tNow - self.target.lastSeen
            if dt > 0.05 and dt < 3.0 then
                local rawVx = (best.x - self.target.x) / dt
                local rawVy = (best.y - self.target.y) / dt
                local rawVz = (best.z - self.target.z) / dt
                -- Clamp unrealistic spikes (e.g. teleport)
                local alpha = 0.45
                self.target.vx = self.target.vx * (1 - alpha) + M.clamp(rawVx, -25, 25) * alpha
                self.target.vy = self.target.vy * (1 - alpha) + M.clamp(rawVy, -15, 15) * alpha
                self.target.vz = self.target.vz * (1 - alpha) + M.clamp(rawVz, -25, 25) * alpha
            end
            self.target.x        = best.x
            self.target.y        = best.y
            self.target.z        = best.z
            self.target.distance = best.distance
            self.target.lastSeen = tNow
        else
            -- New target lock!
            self.target = {
                id       = best.id,
                name     = best.name,
                kind     = best.kind,
                x        = best.x,
                y        = best.y,
                z        = best.z,
                vx       = 0,
                vy       = 0,
                vz       = 0,
                distance = best.distance,
                lastSeen = tNow,
            }
        end
    else
        self:expireTarget(tNow)
    end
end

function Tracker:expireTarget(tNow)
    if self.target and (tNow - self.target.lastSeen) > self.cfg.mission.targetTimeout then
        self.target = nil
    end
end

-- Get predicted target position at current time (smoothly bridges brief occlusions)
function Tracker:getPredictedTarget()
    if not self.target then return nil end
    local age = nowSec() - self.target.lastSeen
    if age > self.cfg.mission.targetTimeout then
        self.target = nil
        return nil
    end
    -- Extrapolate up to 2 seconds ahead
    local predT = math.min(age, 2.0)
    return {
        id       = self.target.id,
        name     = self.target.name,
        kind     = self.target.kind,
        x        = self.target.x + self.target.vx * predT,
        y        = self.target.y + self.target.vy * predT,
        z        = self.target.z + self.target.vz * predT,
        vx       = self.target.vx,
        vy       = self.target.vy,
        vz       = self.target.vz,
        distance = self.target.distance,
        age      = age,
    }
end

return Tracker
