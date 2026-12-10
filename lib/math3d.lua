-- ============================================================================
-- 3D Math, Angle Helpers & PID Controller
-- ============================================================================

local M = {}

function M.clamp(v, lo, hi)
    if v < lo then return lo end
    if v > hi then return hi end
    return v
end

function M.round(v)
    return math.floor(v + 0.5)
end

-- Wrap angle in degrees to (-180, 180]
function M.wrapDeg(deg)
    deg = (deg + 180) % 360 - 180
    if deg <= -180 then deg = deg + 360 end
    return deg
end

-- Vector operations on {x, y, z}
function M.vec(x, y, z)
    return { x = x or 0, y = y or 0, z = z or 0 }
end

function M.neg(a)
    return { x = -a.x, y = -a.y, z = -a.z }
end

function M.dot(a, b)
    return a.x * b.x + a.y * b.y + a.z * b.z
end

function M.len(a)
    return math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
end

function M.lenXZ(dx, dz)
    return math.sqrt(dx * dx + dz * dz)
end

-- Compute compass heading in degrees from a horizontal vector (dx, dz).
-- Uses Minecraft convention: +Z = South (0/180), -Z = North, +X = East.
-- Specifically: atan2(dx, -dz) -> North (-Z) = 0 deg, East (+X) = +90 deg,
-- South (+Z) = 180 deg, West (-X) = -90 deg.
-- Turning RIGHT increases heading!
function M.headingDeg(dx, dz)
    return math.deg(math.atan2(dx, -dz))
end

-- PID controller with anti-windup and optional external rate measurement (gyro)
function M.newPID(cfg)
    local pid = {
        kp       = cfg.kp or 0,
        ki       = cfg.ki or 0,
        kd       = cfg.kd or 0,
        iMax     = cfg.iMax or 1.0,
        integral = 0,
        prevErr  = nil,
    }

    function pid:reset()
        self.integral = 0
        self.prevErr  = nil
    end

    -- err: target - measured
    -- dt: timestep in seconds
    -- measuredRate (optional): d(measured)/dt; if provided, D term = -kd * measuredRate
    function pid:update(err, dt, measuredRate)
        if dt <= 0 then dt = 0.05 end

        -- Proportional
        local p = self.kp * err

        -- Integral with clamping
        if self.ki ~= 0 then
            self.integral = M.clamp(self.integral + err * dt * self.ki, -self.iMax, self.iMax)
        end

        -- Derivative
        local d = 0
        if measuredRate ~= nil then
            d = -self.kd * measuredRate
        elseif self.prevErr ~= nil then
            d = self.kd * ((err - self.prevErr) / dt)
        end
        self.prevErr = err

        return p + self.integral + d
    end

    return pid
end

return M
