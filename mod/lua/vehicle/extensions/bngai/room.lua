-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- The road as it is, not as the map draws it: where our line asks for a tighter bend than this car can take, or leads its bodywork into
-- something solid, a way is searched through the room there really is, out of bends this car can drive (hybrid A*, as driverless cars do it in
-- tight places). A long car swings out before a corner by itself that way. The search is spread over many frames.
local M = {}
local track = extensions.bngai_track
local floor, min, max, abs, sqrt, sin, cos = math.floor, math.min, math.max, math.abs, math.sqrt, math.sin, math.cos
local atan2, pi = math.atan2, math.pi

local STEP = 1.4          -- metres of one move
local PACE = 1800         -- moves looked at per second
local LOOKS = 14000       -- and rays and heights per second
local MOST = 2500         -- moves in all, then it is given up
local MARGIN = {0.4, 0.22, 0.12}
M.stats = {found = 0, none = 0, looked = 0, jobs = 0, casts = 0}

local car
------------------------------------------------------------------ the ground around, in squares of one metre
-- Each square is looked at once: five rays along it and five across, so that no post slips through, and the height of the ground every half metre.
-- What is kept are the places where something solid stands. Asking whether a car fits somewhere costs no more rays then.
local tiles, tileCount, heights = {}, 0, {}
local from, dir, down = vec3(), vec3(), vec3(0, 0, -1)
local BODY = 1.15
local LOW = 0.42 -- height of the rays above the ground: over kerbs, under bumpers
local function height(i, j, z) -- of the ground at (i/2, j/2)
  local key = (i % 65536) * 65536 + j % 65536
  local h = heights[key]
  if h and abs(h - z) < 3 then return h end
  from:set(i * 0.5, j * 0.5, z + 1)
  h = obj:getSurfaceHeightBelow(from)
  M.stats.casts = M.stats.casts + 1
  if h > z + 0.15 then -- at the mouth of a tunnel the hillside is still there for that function, though it has a hole: a ray goes through
    local d = obj:castRayStatic(from, down, 4)
    M.stats.casts = M.stats.casts + 1
    if d < 4 and from.z - d < h - 0.05 then h = from.z - d end
  end
  if abs(h - z) > 6 then h = z - 6 end -- a hole
  heights[key] = h
  return h
end
local function cast(pts, x0, y0, z0, x1, y1, z1, up)
  local dx, dy, dz = x1 - x0, y1 - y0, z1 - z0
  local len = sqrt(dx * dx + dy * dy + dz * dz)
  from:set(x0, y0, z0 + up) dir:set(dx / len, dy / len, dz / len)
  M.stats.casts = M.stats.casts + 1
  local d = obj:castRayStatic(from, dir, len)
  if d < len then pts = pts or {} pts[#pts + 1], pts[#pts + 2] = x0 + dx * d / len, y0 + dy * d / len end
  -- and back: nearly every wall is only there for who looks at its face
  from:set(x1, y1, z1 + up) dir:set(-dx / len, -dy / len, -dz / len)
  M.stats.casts = M.stats.casts + 1
  d = obj:castRayStatic(from, dir, len)
  if d < len then pts = pts or {} pts[#pts + 1], pts[#pts + 2] = x1 - dx * d / len, y1 - dy * d / len end
  return pts
end
local function tile(i, j, z)
  local key = (i % 65536) * 65536 + j % 65536
  local t = tiles[key]
  if t and abs(t.z - z) < 3 then return t end
  local a, b = i * 2, j * 2
  local h00 = height(a, b, z)
  local h10, h20 = height(a + 1, b, h00), height(a + 2, b, h00)
  local h01, h11, h21 = height(a, b + 1, h00), height(a + 1, b + 1, h00), height(a + 2, b + 1, h00)
  local h02, h12, h22 = height(a, b + 2, h00), height(a + 1, b + 2, h00), height(a + 2, b + 2, h00)
  t = {z = h11, kerb = 0, pts = false}
  local pts
  for q = 0, 4 do
    local o = 0.1 + q * 0.2
    local f = o * 2
    local l, r, d, u -- heights where the ray comes in and goes out
    if f < 1 then l, r, d, u = h00 + (h01 - h00) * f, h20 + (h21 - h20) * f, h00 + (h10 - h00) * f, h02 + (h12 - h02) * f
    else f = f - 1 l, r, d, u = h01 + (h02 - h01) * f, h21 + (h22 - h21) * f, h10 + (h20 - h10) * f, h12 + (h22 - h12) * f end
    pts = cast(pts, i, j + o, l, i + 1, j + o, r, LOW)
    pts = cast(pts, i + o, j, d, i + o, j + 1, u, LOW)
    if q % 2 == 0 then -- rails, ledges and balconies without a foot on the ground, at the height of doors and mirrors
      pts = cast(pts, i, j + o, l, i + 1, j + o, r, BODY)
      pts = cast(pts, i + o, j, d, i + o, j + 1, u, BODY)
    end
    if car.tall and q % 2 == 0 then for up = 0.6, 0.93, 0.33 do
      pts = cast(pts, i, j + o, l, i + 1, j + o, r, car.tall * up)
      pts = cast(pts, i + o, j, d, i + o, j + 1, u, car.tall * up)
    end end
  end
  -- ledges, ditches and banks nobody drives over; kerbs are only disliked
  local function edge(p, q, x, y, ux, uy)
    local step = abs(p - q)
    if step > 0.27 then -- a bank can be driven up, a ledge cannot: does it rise at once?
      local most, last = 0, p
      for a = -0.125, 0.25, 0.125 do
        from:set(x + ux * a, y + uy * a, max(p, q) + 0.5)
        local h = a < 0.2 and obj:getSurfaceHeightBelow(from) or q
        most, last = max(most, abs(h - last)), h
      end
      M.stats.casts = M.stats.casts + 3
      if step > 0.45 or most > 0.2 then pts = pts or {} pts[#pts + 1], pts[#pts + 2] = x, y else t.kerb = max(t.kerb, 0.16) end
    elseif step > t.kerb then t.kerb = step end
  end
  edge(h00, h10, i + 0.25, j, 1, 0) edge(h10, h20, i + 0.75, j, 1, 0) edge(h01, h11, i + 0.25, j + 0.5, 1, 0) edge(h11, h21, i + 0.75, j + 0.5, 1, 0)
  edge(h00, h01, i, j + 0.25, 0, 1) edge(h01, h02, i, j + 0.75, 0, 1) edge(h10, h11, i + 0.5, j + 0.25, 0, 1) edge(h11, h12, i + 0.5, j + 0.75, 0, 1)
  t.pts = pts or false
  if tileCount > 6000 then table.clear(tiles) table.clear(heights) tileCount = 0 end -- far behind us, most of it
  tiles[key], tileCount = t, tileCount + 1
  return t
end

local function ground(x, y, z) return height(floor(x * 2 + 0.5), floor(y * 2 + 0.5), z) end
-- Does the car touch anything with its rear axle at (x, y) on ground of height z, pointing along (fx, fy)?
local function touches(x, y, z, fx, fy, margin)
  local back, ahead, w = car.half - car.rear, car.rear + car.half + margin * 0.5, car.w * 0.5 + margin
  local cx, cy, hl = x + fx * (ahead - back) * 0.5, y + fy * (ahead - back) * 0.5, (ahead + back) * 0.5
  local ex, ey = abs(fx) * hl + abs(fy) * w, abs(fy) * hl + abs(fx) * w
  for i = floor(cx - ex), floor(cx + ex) do for j = floor(cy - ey), floor(cy + ey) do
    local dx, dy = i + 0.5 - cx, j + 0.5 - cy
    if abs(dx * fx + dy * fy) < hl + 0.7 and abs(-dx * fy + dy * fx) < w + 0.7 then
      local pts = tile(i, j, z).pts
      if pts then for q = 1, #pts, 2 do
        local px, py = pts[q] - cx, pts[q + 1] - cy
        if abs(px * fx + py * fy) < hl and abs(-px * fy + py * fx) < w then return true end
      end end
    end
  end end
  if M.extra then for q = 1, #M.extra, 2 do -- cars that stand about
    local px, py = M.extra[q] - cx, M.extra[q + 1] - cy
    if abs(px * fx + py * fy) < hl and abs(-px * fy + py * fx) < w then return true end
  end end
  -- the ground itself: do the corners ahead of the front wheels, or behind the rear ones, go into a bank?
  local wb, nose, tail, side, clear = car.wb, car.half + car.rear - car.wb, car.half - car.rear, car.w * 0.5, car.tall and 0.4 or 0.3
  for q = -1, 1, 2 do
    local sx, sy = x - fy * (side - 0.2) * q, y + fx * (side - 0.2) * q
    local h1 = ground(sx, sy, z)
    local h2 = ground(sx + fx * wb, sy + fy * wb, h1)
    local up = (h2 - h1) / wb
    if nose > 0.5 and ground(sx + fx * (wb + nose) - fy * 0.2 * q, sy + fy * (wb + nose) + fx * 0.2 * q, h2) - h2 - up * nose > clear then return true end
    if tail > 0.5 and ground(sx - fx * tail - fy * 0.2 * q, sy - fy * tail + fx * 0.2 * q, h1) - h1 + up * tail > clear then return true end
  end
  return false
end

------------------------------------------------------------------ the search
local nx, ny, nz, nh, nk, ng, ni, np = {}, {}, {}, {}, {}, {}, {}, {} -- place, height, heading, bend, cost so far, nearest point of the line, where from
local heapF, heapN, size = {}, {}, 0
local function push(f, n)
  size = size + 1
  local i = size
  while i > 1 do
    local p = floor(i / 2)
    if heapF[p] <= f then break end
    heapF[i], heapN[i], i = heapF[p], heapN[p], p
  end
  heapF[i], heapN[i] = f, n
end
local function pop()
  local n, f, m = heapN[1], heapF[size], heapN[size]
  size = size - 1
  local i = 1
  while true do
    local c = i * 2
    if c > size then break end
    if c < size and heapF[c + 1] < heapF[c] then c = c + 1 end
    if heapF[c] >= f then break end
    heapF[i], heapN[i], i = heapF[c], heapN[c], c
  end
  heapF[i], heapN[i] = f, m
  return n
end

local job
local lx, ly, ls = {}, {}, {} -- the line the search keeps to: its own copy, the real one may be made longer meanwhile
-- lays the line from point i1 to point i2 anew
local function begin(i1, i2, margin)
  local X, Y, S = track.x, track.y, track.s
  local fx, fy = X[i1 + 1] - X[i1 - 1], Y[i1 + 1] - Y[i1 - 1]
  M.stats.jobs = M.stats.jobs + 1
  local n = min(track.n, i2 + 8) - i1 + 1
  for i = 1, n do lx[i], ly[i], ls[i] = X[i1 + i - 1], Y[i1 + i - 1], S[i1 + i - 1] end
  job = {i1 = i1, i2 = i2, last = n, goalAt = i2 - i1 + 1, margin = margin, n = 1, seen = {}, looked = 0}
  nx[1], ny[1], nz[1], nh[1], nk[1], ng[1], ni[1], np[1] = X[i1], Y[i1], ground(X[i1], Y[i1], track.z[i1]), atan2(fy, fx), 0, 0, 1, 0
  size = 0
  push(0, 1)
end

-- looks at some more moves. Returns true when the job is over: job.goal is the last move, or nil
local function search(moves)
  local tight = car.kmax * (0.8 + 0.05 * job.margin) -- some of the wheel is kept to put right what goes wrong on the way
  local i2, last, margin, seen = job.goalAt, job.last, MARGIN[job.margin], job.seen
  while moves > 0 and M.stats.casts < M.stop do
    if size == 0 or job.looked >= MOST then return true end
    local n = pop()
    local x, y, z, h, k0, g, at = nx[n], ny[n], nz[n], nh[n], nk[n], ng[n], ni[n]
    if at > (job.best or 0) then job.best = at job.far = max(at, job.before or 0) end
    if at >= i2 then
      local a = min(at, last - 1)
      local ux, uy = lx[a + 1] - lx[a - 1], ly[a + 1] - ly[a - 1]
      local l = sqrt(ux * ux + uy * uy) + 1e-9
      local off = abs(-(x - lx[a]) * uy + (y - ly[a]) * ux) / l
      local turn = abs((atan2(uy, ux) - h + pi) % (2 * pi) - pi)
      if off < 0.45 and turn < 0.2 then job.goal = n return true end
    end
    moves, job.looked = moves - 1, job.looked + 1
    local q0 = floor(k0 / tight * 2 + 0.5)
    for q = max(-2, q0 - 2), min(2, q0 + 2) do -- the wheel needs time to turn
      local k = q * 0.5 * tight
      local h1 = h + k * STEP
      local hm = h + k * STEP * 0.5
      local x1, y1 = x + cos(hm) * STEP, y + sin(hm) * STEP
      local key = (floor(x1 * 2) % 4096) * 4096 * 48 + (floor(y1 * 2) % 4096) * 48 + floor((h1 % (2 * pi)) / (2 * pi) * 48)
      -- the nearest point of the line, never far back
      local a, gap = at, 1e9
      for j = max(1, at - 1), min(last, at + 5) do local d = (lx[j] - x1) ^ 2 + (ly[j] - y1) ^ 2 if d < gap then a, gap = j, d end end
      if gap < 49 then
        local g1 = g + STEP * (1 + 0.12 * abs(q) + 0.22 * min(sqrt(gap), 4)) + 0.5 * abs(k - k0) / tight + (abs(q - q0) > 1 and 0.8 or 0)
        local old = seen[key]
        if not old or g1 < old - 0.05 then
          local fx, fy = cos(h1), sin(h1)
          local z1 = ground(x1, y1, z)
          if abs(z1 - z) < 0.6 then
            if not touches(x1, y1, z1, fx, fy, margin) then
              local kerb = tile(floor(x1 + fx * car.wb), floor(y1 + fy * car.wb), z1).kerb
              if kerb > 0.13 then g1 = g1 + (kerb - 0.08) * 8 end -- under the front wheels
              seen[key] = g1
              local m = job.n + 1
              job.n = m
              nx[m], ny[m], nz[m], nh[m], nk[m], ng[m], ni[m], np[m] = x1, y1, z1, h1, k, g1, a, n
              local b, c = max(1, a - 1), min(last, a + 1)
              local turn = abs((atan2(ly[c] - ly[b], lx[c] - lx[b]) - h1 + pi) % (2 * pi) - pi) -- pointing elsewhere than the line has to be made good
              push(g1 + max(0, ls[last] - ls[a]) * 1.15 + sqrt(gap) * 0.3 + turn, m) -- drawn on to where it has straightened up again
            end
          else seen[key] = -1 end
        end
      end
    end
  end
  return false
end

------------------------------------------------------------------ manoeuvres
-- Where no way leads through forwards: back and forth in as few moves as it takes, on along the line or back the other way.
local gear, plan = {}, nil
M.legs = nil
M.H = {1.3, 1, 1}
-- kind: 'on' or 'back'. others: outlines of the cars that stand about {x, y, x, y, ...}. Returns false when there is nothing to aim for.
function M.think(me, measured, near, kind, others)
  car, M.legs, plan = measured, nil, nil
  local X, Y, n = track.x, track.y, track.n
  local l = sqrt(me.dir.x ^ 2 + me.dir.y ^ 2) + 1e-9
  local fx, fy = me.dir.x / l, me.dir.y / l
  local x, y = me.pos.x - fx * car.rear, me.pos.y - fy * car.rear
  local z, c = ground(x, y, me.pos.z - 0.3), 0
  if kind == 'on' then
    for i = max(2, near - 5), min(n - 1, near + 28) do c = c + 1 lx[c], ly[c] = X[i], Y[i] end
  else -- back: the lane opposite, which is ours then; from a little ahead of us
    for i = min(n - 1, near + 8), max(2, near - 28), -1 do
      local ux, uy = X[i + 1] - X[i - 1], Y[i + 1] - Y[i - 1]
      local s = sqrt(ux * ux + uy * uy) + 1e-9
      local o = max(0, track.left[i] - track.right[i])
      c = c + 1
      lx[c], ly[c] = X[i] - uy / s * o, Y[i] + ux / s * o
    end
  end
  if c < 8 then return false end
  ls[1] = 0
  for i = 2, c do ls[i] = ls[i - 1] + sqrt((lx[i] - lx[i - 1]) ^ 2 + (ly[i] - ly[i - 1]) ^ 2) end
  local at, gap = 1, 1e9
  for i = 1, c do local d = (lx[i] - x) ^ 2 + (ly[i] - y) ^ 2 if d < gap then at, gap = i, d end end
  M.extra = others
  local tight = 0.12 -- how much room there is around us now: the first metres may be as close as that
  while tight > -0.3 and touches(x, y, z, fx, fy, tight) do tight = tight - 0.04 end
  -- from where on the car would stand on the line without touching anything, for a few metres
  local good, goal = 0, nil
  for i = max(2, at + 2), c - 1 do
    local ux, uy = lx[i + 1] - lx[i - 1], ly[i + 1] - ly[i - 1]
    local s = sqrt(ux * ux + uy * uy) + 1e-9
    good = not touches(lx[i], ly[i], ground(lx[i], ly[i], z), ux / s, uy / s, 0.1) and good + 1 or 0
    if good >= 3 then goal = i - 1 break end
  end
  M.extra = nil
  if not goal then return false end
  plan = {kind = kind, goalAt = goal, last = c, looked = 0, n = 1, seen = {}, tight = tight, x = x, y = y, others = others}
  nx[1], ny[1], nz[1], nh[1], nk[1], ng[1], ni[1], np[1], gear[1] = x, y, z, atan2(fy, fx), 0, 0, at, 0, 0
  size = 0
  job = nil
  push(0, 1)
  return true
end
function M.thinking() return plan ~= nil end
function M.tried() return nx, ny, nh, plan, lx, ly end -- for looking at a search

-- Some more of it. Returns nil while thinking, true when M.legs is ready, false when there is no way.
function M.thinkOn(dt)
  local moves = max(1, floor(PACE * min(dt, 0.05) + 0.5))
  local bend, i2 = car.kmax * 0.94, plan.goalAt
  M.extra = plan.others
  while moves > 0 do
    if size == 0 or plan.looked > (car.kmax < 0.16 and 14000 or 7000) then if M.log then M.log(string.format('manoeuvre %s: nothing after %d moves, %d left, got to %d of %d', plan.kind, plan.looked, size, plan.best or 0, plan.goalAt)) end plan, M.extra = nil, nil return false end
    local n = pop()
    local x, y, z, h, g, at, way0 = nx[n], ny[n], nz[n], nh[n], ng[n], ni[n], gear[n]
    if at > (plan.best or 0) then plan.best = at end
    if at >= i2 and way0 == 1 then
      local a = min(at, plan.last - 1)
      local ux, uy = lx[a + 1] - lx[a - 1], ly[a + 1] - ly[a - 1]
      local l = sqrt(ux * ux + uy * uy) + 1e-9
      if abs(-(x - lx[a]) * uy + (y - ly[a]) * ux) / l < 0.4 and abs((atan2(uy, ux) - h + pi) % (2 * pi) - pi) < 0.17 then
        -- there: the moves from first to last, cut where the gear changes
        local order, legs = {}, {}
        while n > 0 do table.insert(order, 1, n) n = np[n] end
        for q = 2, #order do
          local m = order[q]
          local leg = legs[#legs]
          if not leg or leg.way ~= gear[m] then local p = order[q - 1] leg = {way = gear[m], x = {nx[p]}, y = {ny[p]}, hs = {nh[p]}, k = {}} legs[#legs + 1] = leg end
          leg.x[#leg.x + 1], leg.y[#leg.y + 1], leg.hs[#leg.hs + 1], leg.k[#leg.k + 1], leg.h = nx[m], ny[m], nh[m], nk[m], nh[m]
        end
        legs.kind, legs.at, legs.near = plan.kind, 1, 1
        plan, M.extra, M.legs = nil, nil, legs
        return true
      end
    end
    moves, plan.looked = moves - 1, plan.looked + 1
    for way = -1, 1, 2 do for q = -1, 1 do
      local k = q * bend
      local step = STEP * 0.75
      local h1, hm = h + k * step * way, h + k * step * way * 0.5
      local x1, y1 = x + cos(hm) * step * way, y + sin(hm) * step * way
      local key = ((floor(x1 * 2.5) % 4096) * 4096 * 48 + (floor(y1 * 2.5) % 4096) * 48 + floor((h1 % (2 * pi)) / (2 * pi) * 48)) * 2 + (way > 0 and 1 or 0)
      local a, gap = at, 1e9
      for j = max(1, at - 3), min(plan.last, at + 4) do local d = (lx[j] - x1) ^ 2 + (ly[j] - y1) ^ 2 if d < gap then a, gap = j, d end end
      if gap < 81 then
        local g1 = g + step * (way > 0 and 1 or 1.5) * (1 + 0.05 * min(sqrt(gap), 6)) + (way0 ~= 0 and way ~= way0 and 3 or 0) + (way0 == way and k ~= nk[n] and 0.3 or 0)
        local old = plan.seen[key]
        if not old or g1 < old - 0.05 then
          local z1 = ground(x1, y1, z)
          local start = (x1 - plan.x) ^ 2 + (y1 - plan.y) ^ 2 < 6
          local near = start and min(0.12, plan.tight > 0.06 and 0.04 or plan.tight - 0.03) or 0.12
          local free_ = abs(z1 - z) < 0.5 and not touches(x1, y1, z1, cos(h1), sin(h1), near)
          if free_ and start then -- right beside something the nose must not swing into it on the way either
            for part = 0.2, 0.6, 0.4 do
              local s_ = step * part
              if touches(x + cos(h + k * s_ * way * 0.5) * s_ * way, y + sin(h + k * s_ * way * 0.5) * s_ * way, z, cos(h + k * s_ * way), sin(h + k * s_ * way), near) then free_ = false break end
            end
          end
          if free_ and start and way > 0 and near < 0.1 and touches(x1, y1, z1, cos(h1), sin(h1), 0.25) then g1 = g1 + 2.5 end -- past it by a hair's breadth: rather back a little first
          if free_ then
            plan.seen[key] = g1
            local m = plan.n + 1
            plan.n = m
            nx[m], ny[m], nz[m], nh[m], nk[m], ng[m], ni[m], np[m], gear[m] = x1, y1, z1, h1, k, g1, a, n, way
            local turn = abs((atan2(ly[min(a + 1, plan.last)] - ly[max(1, a - 1)], lx[min(a + 1, plan.last)] - lx[max(1, a - 1)]) - h1 + pi) % (2 * pi) - pi)
            push(g1 + M.H[1] * max(0, ls[i2] - ls[a]) + M.H[2] * turn / car.kmax + M.H[3] * sqrt(sqrt(gap) / car.kmax), m) -- so far still, and what it takes to turn and to come over to the line
          end
        end
      end
    end end
  end
  M.extra = nil
end

-- Driving it: returns the bend (> 0 left), the speed along the leg and its direction; nil when it is done, false when something is in the way
function M.follow(me, measured, v)
  car = measured
  local legs = M.legs
  local leg = legs[legs.at]
  local l = sqrt(me.dir.x ^ 2 + me.dir.y ^ 2) + 1e-9
  local fx, fy = me.dir.x / l, me.dir.y / l
  local x, y = me.pos.x - fx * car.rear, me.pos.y - fy * car.rear
  local c = #leg.x
  -- where on it are we?
  local best, part, off = nil, 0, 1e9
  for i = legs.near, min(c - 1, legs.near + 3) do
    local ux, uy = leg.x[i + 1] - leg.x[i], leg.y[i + 1] - leg.y[i]
    local t = max(0, min(1, ((x - leg.x[i]) * ux + (y - leg.y[i]) * uy) / (ux * ux + uy * uy + 1e-9)))
    local d = sqrt((leg.x[i] + ux * t - x) ^ 2 + (leg.y[i] + uy * t - y) ^ 2)
    if d < off - 1e-3 then best, part, off = i, t, d end
  end
  legs.near = best or legs.near
  if off > 0.8 then return false end
  local step = STEP * 0.75
  local left = (c - legs.near - part) * step
  if left < 0.12 or left < 0.35 and v * leg.way < 0.1 then
    if legs.at == #legs then M.legs = nil return nil end
    if abs(v) < 0.12 then legs.at, legs.near = legs.at + 1, 1 end
    return 0, 0, leg.way
  end
  -- the bend it was worked out with, a hand's breadth ahead, and what puts right being beside it or askew
  local i = legs.near
  local on = min(c - 1, i + floor(part + 0.35))
  local kp, h = leg.k[on], leg.hs[i] + leg.k[i] * step * part * leg.way
  local ux, uy = cos(h), sin(h)
  local px, py = leg.x[i] + (leg.x[i + 1] - leg.x[i]) * part, leg.y[i] + (leg.y[i + 1] - leg.y[i]) * part
  local side = -(x - px) * uy + (y - py) * ux
  local askew = (atan2(fy, fx) - h + pi) % (2 * pi) - pi
  local k = kp - 0.36 * side - 1.2 * askew * leg.way
  k = max(-car.kmax, min(car.kmax, k))
  local need = 0.15 + abs(v) * 0.3 + v * v / 5
  local speed = min(2, sqrt(2 * 0.5 * left))
  local soon = leg.k[min(c - 1, on + 1)]
  if abs(soon - kp) > car.kmax * 0.4 or abs(kp - (legs.k or kp)) > car.kmax * 0.4 then speed = min(speed, 0.7) end -- the wheel has to follow
  legs.k = kp
  do -- closer than planned to something: slower, a hand's breadth if need be, and given up only when it really does not go on
    local far = min(need, left + 0.1) -- to the end of this move at most: many of them end right in front of a wall
    local open = M.free(me, measured, k, far, leg.way)
    if open < far - 0.02 then
      speed = min(speed, open > 0.1 and 0.25 + open * 0.8 or 0)
      if speed == 0 and abs(v) < 0.1 then
        legs.held = (legs.held or 0) + 1
        if legs.held > 25 then
          if legs.at < #legs then legs.at, legs.near, legs.held = legs.at + 1, 1, 0 return 0, 0, leg.way end -- far enough perhaps: the next move
          return false
        end
      end
    else legs.held = 0 end
  end
  return k, speed, leg.way
end

------------------------------------------------------------------ the ways found
-- They are kept as they were found and put onto the line again each time it is built: taken over from line to line they would get flatter and flatter.
local bx, by, bs = {}, {}, {}  -- the line as the map has it, and the metres along it
local ways = {} M.ways = ways
local done = {}                -- true: looked at. track.laid: laid anew; track.shut: no way through found
local was = {n = 0, x = {}, y = {}, done = {}, shut = {}, ramp = {}} -- of the last line, by the places of its points on the map

-- Where the ground breaks, down a bank or up a ramp: how fast can one go over it? Heights one wheelbase before and behind; bodywork that would touch: at a crawl.
local function ramp(i, x, y, ux, uy, h1)
  local half = car.wb * 0.5
  local h0 = ground(x - ux * car.wb, y - uy * car.wb, ground(x - ux * half, y - uy * half, h1))
  local h2 = ground(x + ux * car.wb, y + uy * car.wb, ground(x + ux * half, y + uy * half, h1))
  local change = abs(h2 - 2 * h1 + h0) / car.wb
  local v = change > 0.12 and sqrt(1 + 1.5 * car.wb / (change - 0.12)) or nil
  local nose = car.half + car.rear - car.wb -- ahead of the front wheels
  if change > 0.12 and nose > 0.3 then
    local up = ground(x + ux * (car.wb + nose), y + uy * (car.wb + nose), h2) - h2 - (h2 - h1) * nose / car.wb
    if up > (car.tall and 0.32 or 0.2) then v = min(v, 1.3) end
  end
  track.ramp[i] = v and v < 15 and v or nil
end
-- Puts a way onto the line; false when that piece of road is not on it any more.
local function lay(w)
  local X, Y, n = track.x, track.y, track.n
  local sa, sb
  local gap = 2.2
  for i = 1, n do local d = (bx[i] - w.bx) ^ 2 + (by[i] - w.by) ^ 2 if d < gap then -- its end; the beginning may be behind us and gone
    local len = w.len
    if not sb or abs(bs[i] - sb) < 6 then gap, sb = d, bs[i] + ((w.bx - bx[i]) * w.tx + (w.by - by[i]) * w.ty) sa = sb - len end
  end end
  if not sb then return false end
  local each = (w.n - 1) / (sb - sa)
  for i = 1, n do if bs[i] > sa and bs[i] <= sb + 14 then
    if bs[i] <= sb then
      local at = (bs[i] - sa) * each
      local j = min(floor(at), w.n - 2)
      local t = min(1, at - j)
      local x0, y0, x1, y1, k = w.x[j + 1], w.y[j + 1], w.x[j + 2], w.y[j + 2], w.k[j + 2]
      local dx, dy = x1 - x0, y1 - y0
      local bulge = k * STEP * 0.5 * t * (1 - t) + k * 4 / 12 / STEP -- of the arc beyond the straight line between its ends; and our own straight lines, two metres long, cut inside once more
      X[i], Y[i] = x0 + dx * t + dy * bulge, y0 + dy * t - dx * bulge
      done[i], track.laid[i], track.shut[i] = true, w.margin, false
    else local t = 1 - (bs[i] - sb) / 14 X[i], Y[i] = bx[i] + w.ex * t, by[i] + w.ey * t done[i], track.laid[i], track.shut[i] = false, false, false end -- and back on the old line, if that fits
  end end
  for i = 2, n - 1 do if track.laid[i] and bs[i] > sa and bs[i] <= sb then
    local ux, uy = X[i + 1] - X[i - 1], Y[i + 1] - Y[i - 1]
    local l = sqrt(ux * ux + uy * uy) + 1e-9
    ramp(i, X[i], Y[i], ux / l, uy / l, ground(X[i], Y[i], track.z[i]))
  end end
  return true
end
-- the way the search has found, from its last move back to the first
local function keepWay()
  local c, n = 0, job.goal
  local w = {x = {}, y = {}, k = {}, h = {}, margin = MARGIN[job.margin]}
  while n > 0 do c = c + 1 w.x[c], w.y[c], w.k[c], w.h[c] = nx[n], ny[n], nk[n], nh[n] n = np[n] end
  for i = 1, floor(c / 2) do local j = c + 1 - i w.x[i], w.y[i], w.k[i], w.h[i], w.x[j], w.y[j], w.k[j], w.h[j] = w.x[j], w.y[j], w.k[j], w.h[j], w.x[i], w.y[i], w.k[i], w.h[i] end
  local i2 = min(max(job.i1 + ni[job.goal] - 1, job.i2), track.n - 1)
  local ux, uy = bx[i2 + 1] - bx[i2 - 1], by[i2 + 1] - by[i2 - 1]
  local l = sqrt(ux * ux + uy * uy) + 1e-9
  w.n, w.bx, w.by, w.tx, w.ty, w.len = c, bx[i2], by[i2], ux / l, uy / l, bs[i2] - bs[job.i1]
  w.ex, w.ey = w.x[c] - bx[i2], w.y[c] - by[i2]
  ways[#ways + 1] = w
  if #ways > 12 then table.remove(ways, 1) end
end

------------------------------------------------------------------ from outside
local function bend(X, Y, i, n)
  local j, k = max(1, i - 2), min(n, i + 2)
  local ux, uy, vx, vy = X[i] - X[j], Y[i] - Y[j], X[k] - X[i], Y[k] - Y[i]
  local lu, lv = sqrt(ux * ux + uy * uy), sqrt(vx * vx + vy * vy)
  if lu + lv < 0.6 then return 9 end
  return atan2(ux * vy - uy * vx, ux * vx + uy * vy) / ((lu + lv) * 0.5)
end
local function remember()
  local n = track.n
  was.n = n
  for i = 1, n do was.x[i], was.y[i], was.done[i], was.shut[i], was.ramp[i] = bx[i], by[i], done[i], track.shut[i], track.ramp[i] end
end

-- right after track.build: what was laid stays laid, the line must not jump under the car
function M.keep(measured)
  car = measured
  local X, Y, n = track.x, track.y, track.n
  local len, j = 0, 1
  for i = 1, n do
    bx[i], by[i], done[i], track.laid[i], track.shut[i], track.ramp[i] = X[i], Y[i], false, false, false, nil
    if i > 1 then len = len + sqrt((X[i] - X[i - 1]) ^ 2 + (Y[i] - Y[i - 1]) ^ 2) end
    bs[i] = len
  end
  if was.n > 1 then -- what had been looked at need not be again
    for i = 1, n do
      local best, gap = j, 1e9
      for k = i == 1 and 1 or j, i == 1 and was.n or min(was.n, j + 6) do local d = (was.x[k] - bx[i]) ^ 2 + (was.y[k] - by[i]) ^ 2 if d < gap then best, gap = k, d end end
      if gap > 1.7 then if i > 12 then break end else j = best done[i], track.shut[i], track.ramp[i] = was.done[best], was.shut[best], was.ramp[best] end
    end
  end
  local moved = false
  for i = #ways, 1, -1 do ways[i].on = false end
  for _, w in ipairs(ways) do w.on = lay(w) moved = moved or w.on end
  for i = #ways, 1, -1 do if ways[i].on then ways[i].off = 0 else ways[i].off = (ways[i].off or 0) + 1 if ways[i].off > 20 then table.remove(ways, i) end end end
  remember()
  if moved then track.measure(bx, by) end
  if job then -- what is being worked on: where is it on the new line?
    local i1, i2
    local g1, g2 = 1.5, 1.5 -- the points of the new line need not lie where the old ones lay, only on the same way
    for i = 1, n do
      local d = (bx[i] - lx[1]) ^ 2 + (by[i] - ly[1]) ^ 2
      if d < g1 then i1, g1 = i, d end
      d = (bx[i] - lx[job.goalAt]) ^ 2 + (by[i] - ly[job.goalAt]) ^ 2
      if i1 and i > i1 and d < g2 and abs(i - i1 - job.goalAt + 1) < 4 then i2, g2 = i, d end
    end
    if i1 and i2 and i1 >= 2 and i2 > i1 + 3 and i2 < n then job.i1, job.i2 = i1, i2 else M.stats.dropped = (M.stats.dropped or 0) + 1 if M.log then M.log(string.format('search from %d to %d dropped, begins at %s', job.i1, job.i2, tostring(i1))) end job = nil end
  end
end

-- every frame: finds the next place ahead that does not work, and works on it. near: the point of the line we are at. Returns true when the line has changed
function M.step(near, measured, dt, rush)
  if M.thinking() then return false end -- both searches use the same lists
  car = measured
  local n = track.n
  local hurry = rush or job and track.s[max(job.i1, 1)] - track.s[near] < 30 and 2.5 or 1 -- nearly there: it gets our full attention
  M.stop = M.stats.casts + max(20, LOOKS * hurry * min(dt, 0.05))
  if job then
    if not search(max(1, floor(PACE * hurry * min(dt, 0.05) + 0.5))) then return false end
    local goal, i1, i2 = job.goal, job.i1, job.i2
    M.stats.looked = M.stats.looked + job.looked
    if M.log then M.log(string.format('search from %d to %d margin %.2f: %s after %d moves, %d left, got to %d of %d', i1, i2, MARGIN[job.margin], goal and 'found' or 'nothing', job.looked, size, job.best or 0, job.goalAt)) end
    if not goal and job.margin < #MARGIN then local far = job.far begin(i1, i2, job.margin + 1) job.before = far return false end
    local whole = i2
    if not goal and (job.best or 0) > 9 and i1 > near then -- not through to the end: as far as it goes, from there on it takes a manoeuvre
      local top = 0
      for q = 1, job.n do if ni[q] > top or ni[q] == top and ng[q] < ng[goal] then goal, top = q, ni[q] end end
      for _ = 1, 4 do if np[goal] > 0 then goal = np[goal] end end
      i2 = i1 + ni[goal] - 1
      if ni[goal] > 6 then job.goal, job.i2 = goal, i2 else goal, i2 = nil, whole end
    end
    if goal and i1 > near then
      M.stats.found = M.stats.found + 1
      keepWay()
      lay(ways[#ways])
      if whole > i2 then M.stats.part = (M.stats.part or 0) + 1 for i = i2 + 1, min(whole, n) do done[i], track.shut[i], track.laid[i] = true, true, false end end
      job = nil
      remember() track.measure(bx, by)
      return true
    end
    if not goal then M.stats.none = M.stats.none + 1 if M.blocked then M.blocked[#M.blocked + 1] = {i = min(i1 + (job.far or 1), i2)} end for i = i1, i2 do done[i], track.shut[i] = true, true end end -- else we are past its beginning already: again from here
    job = nil
    remember()
    return false
  end
  -- some points of the line per frame
  local looked = 0
  for i = max(near + 3, 3), n - 3 do
    if not track.closed and track.length - track.s[i] < 16 then return false end -- how it goes on there is not known yet
    if not done[i] then
      if track.s[i] - track.s[near] > 130 or M.stats.casts >= M.stop or looked > 40 then return false end
      looked = looked + 1
      if not M.fits(i) then
        -- as far as it goes on like that
        local last, j = i, i + 1
        while j <= min(n - 3, last + 5) do if not M.fits(j) then last = j end j = j + 1 end
        local i1, i2 = i, min(n - 2, last + 5)
        while i1 > max(near + 3, 3) and track.s[i] - track.s[i1] < 13 do i1 = i1 - 1 end
        if i2 > i1 + 3 then begin(i1, i2, 1) else done[i], track.shut[i] = true, true if M.blocked then M.blocked[#M.blocked + 1] = {i = i} end end
        return false
      end
      done[i] = true
    end
  end
  return false
end
-- How far the whole car can go on from here, at most `far` metres, bending by k (1/m, > 0 left); way = 1 forwards, -1 backwards
function M.free(me, measured, k, far, way)
  car = measured
  local n = sqrt(me.dir.x ^ 2 + me.dir.y ^ 2) + 1e-9
  local fx, fy = me.dir.x / n, me.dir.y / n
  local x, y = me.pos.x - fx * car.rear, me.pos.y - fy * car.rear
  local z = ground(x, y, me.pos.z - 0.3)
  local margin = 0.08 -- close to something already: only not closer still
  while margin > -0.3 and touches(x, y, z, fx, fy, margin) do margin = margin - 0.04 end
  if margin < 0.08 then margin = margin - 0.02 end
  local h, d = atan2(fy, fx), 0
  local along = type(k) == 'table' and k -- not one bend but the line, as the driver will follow it from here
  if along then k = along.k end
  while d < far do
    local step = min(0.35, far - d + 0.01)
    if along then
      local X, Y, n = track.x, track.y, track.n
      local i = along.i
      while i < n - 1 and (X[i + 1] - x) ^ 2 + (Y[i + 1] - y) ^ 2 <= (X[i] - x) ^ 2 + (Y[i] - y) ^ 2 do i = i + 1 end
      along.i = i
      while i < n - 1 and (X[i] - x) ^ 2 + (Y[i] - y) ^ 2 < along.look ^ 2 do i = i + 1 end
      local dx, dy = X[i] - x, Y[i] - y
      local q = 2 * (-dx * sin(h) + dy * cos(h)) / (dx * dx + dy * dy + 1e-6)
      q = max(-car.kmax, min(car.kmax, q))
      k = k + max(-along.rate * step, min(along.rate * step, q - k))
    end
    x, y = x + cos(h + k * step * way * 0.5) * step * way, y + sin(h + k * step * way * 0.5) * step * way
    h = h + k * step * way
    z = ground(x, y, z)
    if touches(x, y, z, cos(h), sin(h), margin) then return d end
    d = d + step
  end
  return far
end
-- The same against the outlines of cars only (places x, y, x, y, ...): how far until our body touches one of them
function M.clear(me, measured, k, far, way, points, apart)
  car = measured
  local n = sqrt(me.dir.x ^ 2 + me.dir.y ^ 2) + 1e-9
  local fx, fy = me.dir.x / n, me.dir.y / n
  local x, y = me.pos.x - fx * car.rear, me.pos.y - fy * car.rear
  local mid, hl, w = car.rear, car.half, car.w * 0.5 -- of the body, seen from the rear axle
  local function near(margin)
    for q = 1, #points, 2 do
      local px, py = points[q] - x - fx * mid, points[q + 1] - y - fy * mid
      if abs(px * fx + py * fy) < hl + margin and abs(-px * fy + py * fx) < w + margin then return true end
    end
  end
  local margin = apart or 0.12
  while margin > -0.3 and near(margin) do margin = margin - 0.04 end
  if margin < (apart or 0.12) then margin = margin - 0.02 end
  local h, d = atan2(fy, fx), 0
  while d < far do
    local step = min(0.35, far - d + 0.01)
    x, y = x + cos(h + k * step * way * 0.5) * step * way, y + sin(h + k * step * way * 0.5) * step * way
    h = h + k * step * way
    fx, fy = cos(h), sin(h)
    if near(margin) then return d end
    d = d + step
  end
  return far
end
function M.fits(i)
  local X, Y, n = track.x, track.y, track.n
  if abs(bend(X, Y, i, n)) > car.kmax * 0.95 then return false end
  local g = track.segs[track.seg[i]]
  if not g then return true end
  if g.limit > 17 and abs(track.k[i] or 0) < 0.04 and not (car.tall and track.laneWidth(g) < 3.4) then return true end -- on the open road the map is right
  local ux, uy = X[i + 1] - X[i - 1], Y[i + 1] - Y[i - 1]
  local l = sqrt(ux * ux + uy * uy) + 1e-9
  ux, uy = ux / l, uy / l
  local h = ground(X[i], Y[i], track.z[i])
  ramp(i, X[i], Y[i], ux, uy, h)
  return not touches(X[i], Y[i], h, ux, uy, 0.3 + min(0.2, 2 * max(0, abs(track.k[i] or 0) - 0.04))) -- in a tight bend the car cuts in, 20 to 30 cm
end
M.tile, M.touches = tile, touches
function M.busy() return job ~= nil end
function M.forget() was.n = 0 table.clear(ways) job, plan, M.legs = nil, nil, nil end
function M.near(x, y, z, fx, fy) -- the solid places around the car's middle, ahead and left of it
  local out = {}
  for i = floor(x) - 7, floor(x) + 7 do for j = floor(y) - 7, floor(y) + 7 do local pts = tile(i, j, z).pts
    if pts then for q = 1, #pts, 2 do local dx, dy = pts[q] - x, pts[q + 1] - y local a, l = dx * fx + dy * fy, -dx * fy + dy * fx
      if abs(a) < car.half + 0.6 and abs(l) < car.w * 0.5 + 0.5 then out[#out + 1] = string.format('%.2f/%.2f', a, l) end end end
  end end
  return table.concat(out, ' ')
end
function M.at(x, y, z, fx, fy)
  local l = sqrt(fx * fx + fy * fy)
  local z1 = ground(x, y, z)
  return touches(x, y, z1, fx / l, fy / l, 0) and 'touches' or 'free'
end
-- for the measuring tools: L laid anew, x no way found, o in order, ? not looked at yet, * being worked on
-- a way through that is not found at the first look: from which point on, to come up to it slowly
-- up to which place of the line is it known how the road is?
function M.known(near) for i = near, track.n - 3 do if job and i >= job.i1 or i > 3 and i > near + 3 and not done[i] then return track.s[i] end end return track.s[track.n] end
function M.sure(i) return done[i] and not (job and i >= job.i1 and i <= job.i2) end
function M.unsure() if job and (job.margin > 1 or job.looked > 250) then return job.i1 + (job.before or 1), job.i2 end end
function M.how(i) return job and i >= job.i1 and i <= job.i2 and '*' or not done[i] and '?' or track.laid[i] and 'L' or track.shut[i] and 'x' or 'o' end

return M
