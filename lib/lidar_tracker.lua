-- ============================================================================
-- LiDAR 3D Perception & SHARK Target Tracker
--   Forward LiDAR ("back"):
--     Wide cone scan -> splits hits into Left / Center / Right clearance sectors
--     plus Terrain-Ahead elevation for predictive hill-climbing!
--   Downward LiDAR ("bottom"):
--     1) Straight-down raycast -> accurate AGL & ground Y
--     2) Wide cone scan (players = true) -> target lock, 3D coords & velocity
-- ============================================================================

local M = require("lib.math3d")

local Tracker = {}
Tracker.__index = Tracker

function Tracker.new(cfg, hw)
    local self = setmetatable({}, Tracker)
    self.cfg = cfg
    self.hw  = hw

    -- Altitude above ground (AGL)
    self.agl     = nil
    self.groundY = nil
    self.aglTime = 0

    -- Forward 3-sector LiDAR perception (blocks)
    local maxFwd = cfg.lidar.fwdRange
    self.clearLeft     = maxFwd
    self.clearCenter   = maxFwd
    self.clearRight    = maxFwd
    self.obstacleDist  = nil    -- Closest obstacle in center/forward cone
    self.terrainAheadY = nil    -- Highest ground/obstacle Y detected ahead
    self.avoidDir      = 1      -- +1 = right is clearer, -1 = left is clearer
    self.obstacleTime  = 0

    -- Currently tracked target (player or ship)
    self.target = nil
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
        local dy = shipState.pos.y - hit.position.y
        if dy >= 0 and dy <= 100 then
            self.agl     = dy
            self.groundY = hit.position.y
            self.aglTime = nowSec()
        end
    end
end

-- 3D Multi-sector forward LiDAR scan: Left / Center / Right clearance + Terrain ahead
function Tracker:updateForwardObstacles(shipState)
    local lidar = self.hw.lidarFwd
    if not lidar or not lidar.scan or not shipState then return end

    local maxR = self.cfg.lidar.fwdRange
    local ok, hits = pcall(lidar.scan, {
        range     = maxR,
        angle     = self.cfg.lidar.fwdAngle,
        rays      = self.cfg.lidar.fwdRays,
        blocks    = true,
        fluids    = false,
        entities  = false,
        players   = false,
        subLevels = true,
        ownShip   = false,
    })

    local minL, minC, minR = maxR, maxR, maxR
    local maxTerrainY = nil

    if ok and type(hits) == "table" then
        local pos   = shipState.pos
        local right = shipState.right
        local up    = shipState.up

        for _, h in ipairs(hits) do
            if type(h) == "table" and type(h.distance) == "number" and h.position then
                local dx = h.position.x - pos.x
                local dy = h.position.y - pos.y
                local dz = h.position.z - pos.z
                local rel = { x = dx, y = dy, z = dz }

                -- Project into UAV body frame: lateral (+right / -left) and vertical (+up / -down)
                local lat  = M.dot(rel, right)
                local vert = M.dot(rel, up)
                local dist = h.distance

                -- Track terrain elevation ahead (anything within +-10m laterally)
                if math.abs(lat) <= 12 then
                    if not maxTerrainY or h.position.y > maxTerrainY then
                        maxTerrainY = h.position.y
                    end
                end

                -- Only count obstacles near our flight level (not ground far below us)
                if vert > -8.0 then
                    if lat < -4.0 then
                        if dist < minL then minL = dist end
                    elseif lat > 4.0 then
                        if dist < minR then minR = dist end
                    else
                        if dist < minC then minC = dist end
                    end
                end
            end
        end
    end

    self.clearLeft     = minL
    self.clearCenter   = minC
    self.clearRight    = minR
    self.obstacleDist  = (minC < maxR) and minC or nil
    self.terrainAheadY = maxTerrainY

    -- Choose steering direction toward whichever side has more open space
    if minR >= minL then
        self.avoidDir = 1   -- Turn right
    else
        self.avoidDir = -1  -- Turn left
    end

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
            local dt = tNow - self.target.lastSeen
            if dt > 0.05 and dt < 3.0 then
                local rawVx = (best.x - self.target.x) / dt
                local rawVy = (best.y - self.target.y) / dt
                local rawVz = (best.z - self.target.z) / dt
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

function Tracker:getPredictedTarget()
    if not self.target then return nil end
    local age = nowSec() - self.target.lastSeen
    if age > self.cfg.mission.targetTimeout then
        self.target = nil
        return nil
    end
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
