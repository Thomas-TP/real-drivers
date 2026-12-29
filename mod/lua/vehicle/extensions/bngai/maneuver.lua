-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- Trying a move in the head before making it: how the car steers along a planned way, and what it would pass how closely.
-- The same steering law turns the real wheel and the imagined one, so what fits here fits on the road.
local M = {}
local min, max, abs, sqrt = math.min, math.max, math.abs, math.sqrt
local track = extensions.bngai_track
local turning = extensions.bngai_turning

-- the car itself; axles in metres before and behind its centre
local car = {front = 1.4, rear = 1.35, wb = 2.75, lag = 0.2, kmax = 0.17, half = 2.3, w = 1.9}
M.car = car
function M.measure(me)
  local f, r = -99, 99
  local o = obj:getPosition()
  for i = 0, (wheels.wheelCount or 0) - 1 do
    local p = (vec3(obj:getNodePosition(wheels.wheels[i].node1)) + o - me.pos):dot(me.dir)
    f, r = max(f, p), min(r, p)
  end
  car.half, car.w = me.len * 0.5, me.w
  if f - r > 1.2 and f - r < me.len then car.front, car.rear = f, -r else car.front, car.rear = me.len * 0.3, me.len * 0.3 end
  car.wb = car.front + car.rear
  car.lag = clamp(0.2 + (car.wb - 2.9) * 0.1, 0.18, 0.45)
  car.heavy = clamp((car.wb - 3.2) / 1.6, 0, 1) -- 0 a car, 1 a lorry
  -- how tightly it turns: measured in the game for each vehicle of the traffic, else guessed carefully from its length
  local file = v.config and v.config.partConfigFilename
  local known = file and turning[file:match('vehicles/(.-)%.pc$') or '']
  car.half_, car.full = known and known[1] or 0.26 / car.wb, known and known[2] or 0.53 / car.wb
  car.kmax = car.full * 0.96
  local tall = obj:getInitialHeight()
  car.tall = tall > 2.2 and tall or nil -- a tall box meets rocks, arches and branches that a car passes under
end

------------------------------------------------------------------ the way aside: metres left of the line over distance
-- from place y0 with slope d0 and bend a0 to y1, straight again after `len` metres
function M.curve(p, y0, d0, a0, y1, len)
  local L, h = len, y1 - y0
  p.y0, p.y1, p.d0, p.len = y0, y1, d0, len
  p.c2 = a0 * 0.5
  p.c3 = (20 * h - 12 * d0 * L - 3 * a0 * L * L) / (2 * L ^ 3)
  p.c4 = (-30 * h + 16 * d0 * L + 3 * a0 * L * L) / (2 * L ^ 4)
  p.c5 = (12 * h - 6 * d0 * L - a0 * L * L) / (2 * L ^ 5)
  return p
end
function M.at(p, x)
  if x >= p.len then return p.y1 end
  if x <= 0 then return p.y0 + p.d0 * max(x, -8) end
  return p.y0 + x * (p.d0 + x * (p.c2 + x * (p.c3 + x * (p.c4 + x * p.c5))))
end
function M.slope(p, x)
  if x >= p.len then return 0, 0 end
  x = max(x, 0)
  return p.d0 + x * (2 * p.c2 + x * (3 * p.c3 + x * (4 * p.c4 + x * 5 * p.c5))), 2 * p.c2 + x * (6 * p.c3 + x * (12 * p.c4 + x * 20 * p.c5))
end

------------------------------------------------------------------ steering
M.T = {lead = 0, half = 1.4, size = 0.7, time = 0.2, damp = 1, ahead = 0} -- found by trying in the small world: sim/follow.lua
local function lineAt(s, p, x) return track.point(clamp(s, 0, track.length - 0.05), M.at(p, x)) end

-- Curvature for a car whose rear axle is at (ax, ay), pointing along (fx, fy), `s` metres along the line, following way `p`
-- on which it has come `x` metres. A place some way ahead is aimed at; what aiming ahead cuts off a bend is given back.
function M.steer(ax, ay, fx, fy, s, x, p, v, quick, aside, led)
  -- where it is so tight that the way had to be worked out it is followed exactly: the bend that comes, and back to the line at once
  if track.laid[track.index(max(0, s))] and s > 1.5 and s < track.length - 4 and not quick then
    local T = M.T
    local m, h = s + v * T.lead, T.half
    local x0, y0 = lineAt(m - h, p, x + m - s - h)
    local x1, y1 = lineAt(m, p, x + m - s)
    local x2, y2 = lineAt(m + h, p, x + m - s + h)
    local ux, uy, wx, wy = x1 - x0, y1 - y0, x2 - x1, y2 - y1
    local bend = math.atan2(ux * wy - uy * wx, ux * wx + uy * wy) / ((sqrt(ux * ux + uy * uy) + sqrt(wx * wx + wy * wy)) * 0.5 + 1e-6)
    local bx, by = lineAt(s - 0.8, p, x - 0.8)
    local cx, cy = lineAt(s + 0.8, p, x + 0.8)
    local px, py = lineAt(s, p, x)
    local hx, hy = cx - bx, cy - by
    local n = sqrt(hx * hx + hy * hy) + 1e-9
    hx, hy = hx / n, hy / n
    local off = -(ax - px) * hy + (ay - py) * hx                   -- metres left of the line
    local turned = math.atan2(hx * fy - hy * fx, hx * fx + hy * fy) -- pointing left of it
    local reach = T.size * car.wb + T.time * v                       -- a long car, and a fast one, needs more way to come back
    return bend - 2 / (reach * reach) * off - 2 * T.damp / reach * turned, max(4, v * 0.72)
  end
  local look = max(clamp(v * (quick and 0.55 or 0.72), 4, 26), car.wb * 1.2 + v * (quick and 0.35 or 0.5))
  local tx, ty = track.point(min(track.length, s + look), M.at(p, x + look) + (aside or 0))
  local dx, dy = tx - ax, ty - ay
  local ahead, left = dx * fx + dy * fy, -dx * fy + dy * fx
  local k = ahead > 0 and 2 * left / max(4, dx * dx + dy * dy) or (left > 0 and 0.2 or -0.2)
  if s < 1 or s + look > track.length - 1 then return k, look end
  -- the way itself here, and how much bend aiming ahead would ask of a car that is exactly on it
  local h = clamp(v * 0.28, 1.6, 7)
  local m = s + v * car.lag - (led or 0)
  local x0, y0 = lineAt(m - h, p, x + m - s - h)
  local x1, y1 = lineAt(m, p, x + m - s)
  local x2, y2 = lineAt(m + h, p, x + m - s + h)
  local ux, uy, wx, wy = x1 - x0, y1 - y0, x2 - x1, y2 - y1
  local lu, lw = sqrt(ux * ux + uy * uy), sqrt(wx * wx + wy * wy)
  if lu < 0.5 or lw < 0.5 then return k, look end
  local bend = math.atan2(ux * wy - uy * wx, ux * wx + uy * wy) / ((lu + lw) * 0.5)
  local share = 1 - clamp((max(abs(bend), abs(k)) - 0.03) / 0.04, 0, 1) -- in tight corners cutting in is what one does
  if share > 0 then
    local e = min(h, 1.5)
    local bx, by = lineAt(s - e, p, x - e)
    local cx, cy = lineAt(s + e, p, x + e)
    local px, py = lineAt(s, p, x)
    local hx, hy = cx - bx, cy - by
    local n = sqrt(hx * hx + hy * hy) + 1e-9
    hx, hy = hx / n, hy / n
    local gx, gy = tx - px, ty - py
    local ideal = 2 * (-gx * hy + gy * hx) / max(4, gx * gx + gy * gy)
    k = k + (bend - ideal) * share
  end
  return k, look
end

------------------------------------------------------------------ trying it out
-- Distance between two rectangles (centre, direction, half length, half width), never overstated; negative: they overlap.
local function apart(x1, y1, ux, uy, l1, w1, x2, y2, vx, vy, l2, w2)
  local dx, dy = x2 - x1, y2 - y1
  local c, s = abs(ux * vx + uy * vy), abs(ux * vy - uy * vx)
  local a = abs(dx * ux + dy * uy) - l1 - l2 * c - w2 * s
  local b = abs(-dx * uy + dy * ux) - w1 - l2 * s - w2 * c
  local d = abs(dx * vx + dy * vy) - l2 - l1 * c - w1 * s
  local e = abs(-dx * vy + dy * vx) - w2 - l1 * s - w1 * c
  local first = a > 0 and b > 0 and sqrt(a * a + b * b) or max(a, b)
  local second = d > 0 and e > 0 and sqrt(d * d + e * e) or max(d, e)
  return max(first, second)
end
M.apart = apart

local out = {}
-- Drives way `p` from where the car is now. o = {s, x (metres already done on p), v, to (metres to look at), cap (speed), acc,
-- things (list of tracks), quick, wheels (note where they roll)}. Returns a table that is used again next time:
-- near, who, whereS (closest passage), right, left (metres over either edge), T, side (most sideways acceleration), last
function M.try(me, p, o)
  local v, s, x = max(me.v, 0.8), o.s - car.rear, o.x - car.rear
  local fx, fy = me.dir.x, me.dir.y
  local n = sqrt(fx * fx + fy * fy) + 1e-9
  fx, fy = fx / n, fy / n
  local ax, ay = me.pos.x - fx * car.rear, me.pos.y - fy * car.rear
  if o.back then s, x, ax, ay = s - o.back, x - o.back, ax - fx * o.back, ay - fy * o.back v = 0.8 end
  local k, T, gone = o.k or 0, 0, 0
  local STEP = clamp(v * 0.06, 0.7, 1.7)
  local acc, cap = o.acc or 1.8, o.cap or 99
  local near, who, whereS, whenT, right, left, side = 99, nil, nil, nil, -9, -9, 0
  local deep = 0 -- how squarely it would be hit: metres of overlap across its way, a graze or the full front
  local count = 0
  local W, L = car.w * 0.5, car.half
  while gone < o.to and s < track.length - 3 do
    local want = M.steer(ax, ay, fx, fy, max(0, s), x, p, v, o.quick)
    local dt = STEP / v
    want = clamp(want, -car.kmax, car.kmax)
    k = k + (want - k) * min(1, dt / car.lag)
    local turn = k * STEP
    local c, d = 1 - turn * turn * 0.5, turn
    fx, fy = fx * c - fy * d, fy * c + fx * d
    n = sqrt(fx * fx + fy * fy) fx, fy = fx / n, fy / n
    ax, ay = ax + fx * STEP, ay + fy * STEP
    local lx, ly, _, dx, dy, i = track.point(clamp(s, 0, track.length - 0.1), 0)
    local y = -(ax - lx) * dy + (ay - ly) * dx
    local along = STEP * (fx * dx + fy * dy) / max(0.4, 1 - (track.k[i] or 0) * y)
    s, x, gone, T = s + along, x + along, gone + STEP, T + dt
    if o.brake then v = max(min(v, o.floor or 0.8), v - o.brake * dt) elseif v < cap then v = min(cap, sqrt(v * v + 2 * acc * STEP)) else v = max(cap, v - 2 * dt) end
    side = max(side, abs(k) * v * v)
    local cx, cy = ax + fx * car.rear, ay + fy * car.rear
    -- the edges, at the four corners
    if count % 2 == 0 then
      for a = -1, 1, 2 do
        local ex, ey, _, tx, ty, j = track.point(clamp(s + car.rear + a * L, 0, track.length - 0.1), 0)
        local qx, qy = cx + fx * a * L - ex, cy + fy * a * L - ey
        local yy = -qx * ty + qy * tx
        local wide = W * abs(fx * tx + fy * ty)
        right, left = max(right, -yy + wide - track.right[j]), max(left, yy + wide - track.left[j])
      end
    end
    for _, t in ipairs(o.things) do
      local ox, oy, ux, uy = t.pos.x, t.pos.y, t.dir.x, t.dir.y
      if t.speed > 0.5 then
        if abs(t.along or 0) > 0.6 and t.s and not t.free then -- it follows the road, bends included
          local px, py, _, tx, ty = track.point(clamp(t.s + t.vs * T, 0, track.length - 0.1), t.y + clamp(t.vy or 0, -1.5, 1.5) * min(T, t.drift or 0.8))
          ox, oy = px, py
          local g = t.along > 0 and 1 or -1
          ux, uy = tx * g, ty * g
          if t.s + t.vs * T > track.length - 0.5 or t.s + t.vs * T < 0 then ox = 1e6 end
        else ox, oy = ox + t.vel.x * T, oy + t.vel.y * T end
      end
      if abs(ox - cx) < 30 and abs(oy - cy) < 30 then
        local g = apart(cx, cy, fx, fy, L, W, ox, oy, ux, uy, t.length * 0.5, t.width * 0.5)
        if g < near then
          near, who, whereS, whenT = g, t, s + car.rear, T
          deep = g < 0.2 and max(0, W + t.width * 0.5 - abs((ox - cx) * uy - (oy - cy) * ux)) or 0
        end
      end
    end
    count = count + 1
    if o.wheels then
      local list = o.wheels
      list[#list + 1] = {ax, ay, fx, fy, s}
    end
    if near < -0.2 and not o.full then break end
  end
  out.deep = deep
  out.near, out.who, out.whereS, out.whenT, out.right, out.left, out.T, out.side, out.s, out.v, out.gone = near, who, whereS, whenT, right, left, T, side, s + car.rear, v, gone
  return out
end

-- Would a wheel climb a kerb on the way noted in `list`? Steps in the ground under each wheel that the road itself does not have.
function M.kerb(list, z0)
  local W = car.w * 0.5 - 0.1
  for a = 0, 1 do for side = -1, 1, 2 do
    local last, lastRoad
    for q = 1, #list do
      local r = list[q]
      local reach = a * car.wb
      local x, y = r[1] + r[3] * reach - r[4] * side * W, r[2] + r[4] * reach + r[3] * side * W
      local lx, ly, lz = track.point(clamp(r[5] + reach, 0, track.length - 0.1), 0)
      local h = obj:getSurfaceHeightBelow(vec3(x, y, lz + 1.2))
      if last and abs(h - last - (lz - lastRoad)) > 0.075 and abs(h - lz) < 1 then return r[5] + reach, side, h - last - (lz - lastRoad) end
      last, lastRoad = h, lz
    end
  end end
end

return M
