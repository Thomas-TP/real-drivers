-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- The line the driver means to drive: a route through the road graph, one lane per piece of road, resampled every
-- two metres and rounded the way a car really takes bends. Distances are metres along that line, sideways offsets
-- are metres to the left of it.
local M = {}
local future = extensions.bngai_prediction

local DS = 2
M.DS = DS
M.segs = {}   -- pieces of road, in driving order
M.n = 0       -- number of points
M.x, M.y, M.z, M.s, M.k, M.seg, M.left, M.right = {}, {}, {}, {}, {}, {}, {}, {}
M.laid = {}   -- where the line was laid through the room there is (room.lua) and has to be followed exactly: metres kept on either side
M.shut = {}   -- true where no way through was found
M.ramp = {}   -- the speed the shape of the ground allows, where it breaks upwards or downwards (room.lua)
M.nodeAt = {} -- index of the point where piece i ends
M.wander = 0  -- 0 always goes straight on, 1 turns off like ordinary traffic

local floor, min, max, abs, sqrt = math.floor, math.min, math.max, math.abs, math.sqrt

local function lanesOf(e, a, ra, rb)
  local l = e.lanes
  if not l then l = e.oneWay and '+' or min(ra, rb) >= 2.4 and (mapmgr.rules and mapmgr.rules.rightHandDrive and '+-' or '-+') or '' end
  if e.inNode ~= a then l = l:reverse():gsub('[+-]', function(c) return c == '+' and '-' or '+' end) end
  return l
end

local function makeSeg(a, b)
  local map = mapmgr.mapData
  local e = map.graph[a] and map.graph[a][b]
  if not e then return end
  local fromIn = e.inNode == a
  local pa = fromIn and e.inPos or not fromIn and e.outPos or map.positions[a]
  local pb = fromIn and e.outPos or not fromIn and e.inPos or map.positions[b]
  pa, pb = pa or map.positions[a], pb or map.positions[b]
  local ra = (fromIn and e.inRadius or not fromIn and e.outRadius) or map.radius[a]
  local rb = (fromIn and e.outRadius or not fromIn and e.inRadius) or map.radius[b]
  local dx, dy = pb.x - pa.x, pb.y - pa.y
  local len = max(0.01, sqrt(dx * dx + dy * dy))
  local g = {a = a, b = b, pa = pa, pb = pb, ra = ra, rb = rb, dx = dx / len, dy = dy / len, len = len, oneWay = e.oneWay, info = future.roadInfo(a, b), drivability = e.drivability or 1}
  local l = lanesOf(e, a, ra, rb)
  g.lanes, g.count, g.own = l, max(1, #l), {}
  for i = 1, #l do if l:sub(i, i) == '+' then g.own[#g.own + 1] = i end end
  g.limit = g.info and g.info.l or e.speedLimit or 14
  g.class = g.info and g.info.c or 'street'
  if #g.own == 0 then g.own[1] = 0 end -- one lane shared by both directions
  g.lane = #g.own
  return g
end

-- Metres right of the road's middle for lane `k` of piece g where the road is `r` wide each side.
local function offset(g, k, r)
  local i = g.own[k]
  if i == 0 then
    if g.oneWay then return 0 end
    local side = mapmgr.rules and mapmgr.rules.rightHandDrive and -1 or 1
    return side * max(0, min(r * 0.45, r - 1.15))
  end
  return -r + 2 * r / g.count * (i - 0.5)
end
M.offset = offset
function M.laneWidth(g) return (g.ra + g.rb) / g.count end

local function turnBetween(g, h) return math.atan2(g.dx * h.dy - g.dy * h.dx, g.dx * h.dx + g.dy * h.dy) end -- > 0 left
M.turnBetween = turnBetween

-- The lane of h that carries on lane g.lane.
local function followLane(g, h)
  local turn = turnBetween(g, h)
  if #h.own == 1 then return 1 end
  local r = future.lanesInto(g.a, g.b, h.b)
  if r then return clamp(clamp(g.lane, r.from, r.to) - r.from + r.first, 1, #h.own) end
  if turn < -0.6 then return #h.own end
  if turn > 0.6 then return 1 end
  local o = offset(g, g.lane, g.rb)
  local px, py = g.pb.x + g.dy * o, g.pb.y - g.dx * o
  local best, gap
  for k = 1, #h.own do
    local q = offset(h, k, h.ra)
    local d = abs((h.pa.x + h.dy * q - px) * h.dy - (h.pa.y - h.dx * q - py) * h.dx)
    if not gap or d < gap - 0.05 then best, gap = k, d end
  end
  return best
end

local function legal(e, from) return not e.oneWay or e.inNode == from end

local CLASS = {motorway = 3, highway = 3, ramp = 1, main = 2, avenue = 2, road = 1.6, street = 1.2, lane = 1, alley = 0.6, service = 0.04, track = 0.02}
local function exits(node, from)
  local n = 0
  for c, e in pairs(mapmgr.mapData.graph[node]) do if c ~= from and legal(e, node) and not (future.roadInfo(node, c) or {}).b then n = n + 1 end end -- (b: down a bank, no road)
  return n
end

-- The roads really taken, by the places they join, for the black box; and the ones to take again when a case is replayed.
M.went = {}
local function took(g)
  M.went[#M.went + 1] = {M.clock and M.clock() or 0, g.pa.x, g.pa.y, g.pb.x, g.pb.y}
  if #M.went > 80 then table.remove(M.went, 1) end
end
local function same(x, y, p) return abs(x - p.x) < 1.5 and abs(y - p.y) < 1.5 end
local function asBefore(g, ways)
  for i = #M.roads - 1, 1, -1 do local r, n = M.roads[i], M.roads[i + 1]
    if same(r[1], r[2], g.pa) and same(r[3], r[4], g.pb) then
      for _, w in ipairs(ways) do if same(n[1], n[2], w[1].pa) and same(n[3], n[4], w[1].pb) then return w[1] end end
    end
  end
end

-- The places a road leads to when one simply stays on it, for the next 120 metres: {node = metres}
local onwards, onwardsOf = {}, nil
local function onward(a, b)
  local map = mapmgr.mapData
  if onwardsOf ~= map then onwards, onwardsOf = {}, map end
  local key = a .. '>' .. b
  if onwards[key] then return onwards[key] end
  local set, len, p, q = {}, 0, map.positions[a], map.positions[b]
  local dx, dy = q.x - p.x, q.y - p.y
  while len < 120 do
    local best, turn, bx, by
    for c, e in pairs(map.graph[b]) do if c ~= a and not set[c] and legal(e, b) then
      local r = map.positions[c]
      local ex, ey = r.x - q.x, r.y - q.y
      local t = abs(math.atan2(dx * ey - dy * ex, dx * ex + dy * ey))
      if t < (turn or 0.35) then best, turn, bx, by = c, t, ex, ey end
    end end
    if not best then break end
    len = len + math.sqrt(bx * bx + by * by)
    a, b, q, dx, dy = b, best, map.positions[best], bx, by
    set[b] = len
  end
  onwards[key] = set
  return set
end
-- Nobody leaves his road through a gap only to come straight back to it: would going on to c do that?
local function backAgain(c, turn)
  local segs = M.segs
  local len = segs[#segs].len
  for j = #segs - 1, max(1, #segs - 3), -1 do
    local p, q = segs[j], segs[j + 1]
    local ahead = onward(p.a, p.b)
    turn = turn + abs(turnBetween(p, q))
    if len > 130 then return false end
    if ahead[c] and not ahead[q.b] and turn > 0.9 then return true end
    len = len + p.len
  end
  return false
end
-- ... or is that all one can do from c?
local function onlyBack(g, c, turn)
  local map = mapmgr.mapData
  local ahead, ways = onward(g.a, g.b), 0
  if ahead[c] then return false end
  local p, q = map.positions[g.b], map.positions[c]
  for d, e in pairs(map.graph[c]) do if d ~= g.b and legal(e, c) then
    local r = map.positions[d]
    local ax, ay, bx, by = q.x - p.x, q.y - p.y, r.x - q.x, r.y - q.y
    if not ahead[d] or turn + abs(math.atan2(ax * by - ay * bx, ax * bx + ay * by)) < 0.9 then return false end
    ways = ways + 1
  end end
  return ways > 0
end

local function chooseNext(g)
  local best, total, ways = nil, 0, {}
  for c, e in pairs(mapmgr.mapData.graph[g.b]) do
    if c ~= g.a and legal(e, g.b) then
      local h = makeSeg(g.b, c)
      if h and h.info and h.info.b then h = nil end -- up or down a bank: nobody drives there
      if h then
        local turn = abs(turnBetween(g, h))
        local w = math.exp(-(turn / (M.wander > 0 and 0.9 or 0.35)) ^ 2) + 0.004
        if turn > 2.3 then w = w * 0.02 end
        local mine, theirs = CLASS[g.class] or 1, CLASS[h.class] or 1
        if theirs < mine * 0.3 then w = w * 0.03 end
        if h.class == g.class then w = w * 1.5 end
        w = w * h.drivability
        if 2 * min(h.ra, h.rb) < (M.width or 1.9) + 0.9 then w = w * 0.03 end -- a lane between walls is no way for a van
        -- a goat track is nothing for a lorry: it would spin its wheels half way up
        local up = (mapmgr.mapData.positions[c].z - mapmgr.mapData.positions[g.b].z) / max(8, h.len)
        local able = 0.42 - 0.24 * (M.heavy or 0)
        if up > able then w = w * math.exp(-(up - able) / 0.05) end
        if exits(c, g.b) == 0 then w = w * (h.oneWay and 1e-5 or 0.02) end -- one way into nowhere: a slip of the map
        -- around the other side of a triangular junction, back to a road we could have taken directly: nobody drives like that
        local direct = mapmgr.mapData.graph[g.a][c]
        if direct and g.len < 60 and legal(direct, g.a) then w = w * 0.001 end
        if g == M.segs[#M.segs] and (backAgain(c, turn) or onlyBack(g, c, turn)) then w = w * 0.001 end
        ways[#ways + 1] = {h, w}
        total = total + w
        if not best or w > best[2] then best = ways[#ways] end
      end
    end
  end
  if not best then return end
  if M.roads then local h = asBefore(g, ways) if h then return h end end
  if M.via then for _, w in ipairs(ways) do if M.via[w[1].b] then return w[1] end end end -- the bench sends a car a given way
  if M.wander > 0 then
    local r = math.random() * total
    for _, w in ipairs(ways) do r = r - w[2] if r <= 0 then return w[1] end end
  end
  return best[1]
end

function M.start(pos, dir)
  table.clear(M.segs)
  M.n = 0
  local a, b = mapmgr.findBestRoad(pos, dir)
  if not a then return false end
  local map = mapmgr.mapData
  local p, q = map.positions[a], map.positions[b]
  if (q - p):dot(dir) < 0 then a, b = b, a end
  if not legal(map.graph[a][b], a) then a, b = b, a end
  local g = makeSeg(a, b)
  if not g then return false end
  -- begin in the lane the car stands in
  local best, gap
  for k = 1, #g.own do
    local o = offset(g, k, (g.ra + g.rb) * 0.5)
    local d = abs((pos.x - g.pa.x) * g.dy - (pos.y - g.pa.y) * g.dx - o)
    if not gap or d < gap then best, gap = k, d end
  end
  g.lane = best
  -- a little road behind, so that the line does not begin under the wheels
  M.segs[1] = g
  local behind, len = g, 0
  while len < 14 do
    local back, score = nil, 0.6
    for c, e in pairs(map.graph[behind.a]) do if c ~= behind.b and legal(e, c) then
      local h = makeSeg(c, behind.a)
      local s = h and h.dx * behind.dx + h.dy * behind.dy or 0
      if s > score then back, score = h, s end
    end end
    if not back then break end
    back.lane = followLane({dx = back.dx, dy = back.dy, pb = behind.pa, rb = behind.ra, own = behind.own, count = behind.count, lane = behind.lane, oneWay = behind.oneWay}, back)
    table.insert(M.segs, 1, back)
    behind, len = back, len + back.len
  end
  return true
end

-- Lays the line along the places given and on from there: for looking at a map without driving on it
function M.set(names, reach)
  table.clear(M.segs)
  M.n, M.closed = 0, false
  for i = 1, #names - 1 do
    local g = makeSeg(names[i], names[i + 1])
    if not g then return false end
    if i > 1 then g.lane = followLane(M.segs[i - 1], g) end
    M.segs[i] = g
  end
  -- some road before it
  local behind, len = M.segs[1], 0
  while len < 24 do
    local back, score = nil, 0.5
    for c, e in pairs(mapmgr.mapData.graph[behind.a]) do if c ~= behind.b and legal(e, c) then
      local h = makeSeg(c, behind.a)
      local s = h and h.dx * behind.dx + h.dy * behind.dy or 0
      if s > score then back, score = h, s end
    end end
    if not back then break end
    back.lane = min(behind.lane, #back.own)
    table.insert(M.segs, 1, back)
    behind, len = back, len + back.len
  end
  M.at = 1
  local ahead, g = M.segs[#M.segs].len, M.segs[#M.segs]
  while ahead < reach do
    local h = chooseNext(g)
    if not h then M.closed = true break end
    h.lane = followLane(g, h)
    M.segs[#M.segs + 1] = h
    ahead, g = ahead + h.len, h
  end
  return true
end

-- Keeps `reach` metres of road ahead of (x, y) and drops what is far behind. Returns true when something changed.
function M.extend(x, y, reach, back)
  local segs, changed = M.segs, false
  if not segs[1] then return false end
  local at, driven = 1, 0
  local bestGap = math.huge
  for i = 1, #segs do
    local g = segs[i]
    local t = clamp((x - g.pa.x) * g.dx + (y - g.pa.y) * g.dy, 0, g.len)
    local ex, ey = g.pa.x + g.dx * t - x, g.pa.y + g.dy * t - y
    local gap = ex * ex + ey * ey
    if gap < bestGap - 0.5 then bestGap, at, driven = gap, i, t end
    if i > 14 and gap > 10000 then break end
  end
  M.at = at
  if segs[at] ~= M.on then
    local from = at
    for i = at - 1, 1, -1 do if segs[i] == M.on then from = i + 1 break end end
    for i = from, at do took(segs[i]) end
    M.on = segs[at]
  end
  local behind = 0
  for i = at - 1, 1, -1 do
    behind = behind + segs[i].len
    if behind > (back or 16) then for _ = 1, i - 1 do table.remove(segs, 1) M.at = M.at - 1 changed = true end break end
  end
  local len = -driven
  for i = M.at, #segs do len = len + segs[i].len end
  local g = segs[#segs]
  while len < reach and not M.closed do
    local h = chooseNext(g)
    if not h then M.closed = true break end
    h.lane = followLane(g, h)
    segs[#segs + 1] = h
    len, g, changed = len + h.len, h, true
  end
  return changed
end

-- Too late for the exit: goes on where the lane we are in leads. k: the piece before the fork.
function M.missExit(k)
  local g = M.segs[k]
  for c, e in pairs(mapmgr.mapData.graph[g.b]) do
    if c ~= g.a and legal(e, g.b) then
      local r = future.lanesInto(g.a, g.b, c)
      if r and g.lane >= r.from and g.lane <= r.to then
        local h = makeSeg(g.b, c)
        if h then
          for i = #M.segs, k + 1, -1 do M.segs[i] = nil end
          h.lane = followLane(g, h)
          M.segs[k + 1], M.closed = h, false
          return true
        end
      end
    end
  end
end

-- Puts the car in lane k (counted from the left) from the piece it is on, and carries that on.
function M.setLane(k)
  local g = M.segs[M.at]
  g.lane = clamp(k, 1, #g.own)
  for i = M.at + 1, #M.segs do M.segs[i].lane = followLane(M.segs[i - 1], M.segs[i]) end
  for i = M.at - 1, 1, -1 do local p = M.segs[i] if #p.own == #g.own then p.lane = g.lane end end
end

local rx, ry, rz, rs, rl, tx, ty = {}, {}, {}, {}, {}, {}, {}
function M.build()
  local segs = M.segs
  local c = 0
  local function add(x, y, z, i, room)
    if c > 0 then
      local dx, dy = x - rx[c], y - ry[c]
      if dx * dx + dy * dy < 0.36 then return end
    end
    c = c + 1
    rx[c], ry[c], rz[c], rs[c], rl[c] = x, y, z, i, room
  end
  local ends = {}
  for i = 1, #segs do
    local g, h = segs[i], segs[i + 1]
    local o1, o2 = offset(g, g.lane, g.ra), offset(g, g.lane, g.rb)
    local prev = segs[i - 1]
    if not (prev and prev.skipStart) then add(g.pa.x + g.dy * o1, g.pa.y - g.dx * o1, g.pa.z, i, 0) end
    g.skipStart = false
    local ex, ey, ez = g.pb.x + g.dy * o2, g.pb.y - g.dx * o2, g.pb.z
    if h then
      local q = offset(h, h.lane, h.ra)
      local sx, sy = h.pa.x + h.dy * q, h.pa.y - h.dx * q
      local cross = g.dx * h.dy - g.dy * h.dx
      local r = future.lanesInto(g.a, g.b, h.b)
      if r then -- slip roads are drawn as wide as the whole road where they meet it: the lanes of the wider road are what counts
        if r.n2 >= r.n1 then ex, ey = sx, sy end
        g.skipStart = true
      elseif abs(cross) > 0.25 then -- a corner: where the two lane lines meet
        local t = ((sx - ex) * h.dy - (sy - ey) * h.dx) / cross
        if abs(t) < 14 and t > -g.len * 0.9 then ex, ey = ex + g.dx * t, ey + g.dy * t g.skipStart = true end
      elseif (sx - ex) ^ 2 + (sy - ey) ^ 2 < 16 then ex, ey, g.skipStart = (sx + ex) * 0.5, (sy + ey) * 0.5, true end
    end
    add(ex, ey, ez, i, 0)
    ends[i] = c
  end
  if c < 2 then M.n = 0 return false end

  -- even steps
  local X, Y, Z, S = M.x, M.y, M.z, M.seg
  local n, carry = 0, 0
  table.clear(M.nodeAt)
  local e = 1
  for i = 1, c - 1 do
    while ends[e] and ends[e] <= i do M.nodeAt[e] = max(1, n) e = e + 1 end
    local dx, dy, dz = rx[i + 1] - rx[i], ry[i + 1] - ry[i], rz[i + 1] - rz[i]
    local len = sqrt(dx * dx + dy * dy)
    local d = carry
    while d < len do
      n = n + 1
      X[n], Y[n], Z[n], S[n] = rx[i] + dx * d / len, ry[i] + dy * d / len, rz[i] + dz * d / len, rs[i + 1]
      d = d + DS
    end
    carry = d - len
  end
  n = n + 1
  X[n], Y[n], Z[n], S[n] = rx[c], ry[c], rz[c], rs[c]
  while ends[e] do M.nodeAt[e] = n e = e + 1 end
  for i = n + 1, M.n do X[i], Y[i], Z[i], S[i] = nil, nil, nil, nil end
  M.n = n

  -- round it off, never leaving the lane by more than the car has room for, except across corners
  for i = 1, n do tx[i], ty[i] = X[i], Y[i] end
  for pass = 1, 14 do
    local px, py = X[1], Y[1]
    for i = 2, n - 1 do
      local cx, cy = X[i], Y[i]
      local nx, ny = cx * 0.5 + (px + X[i + 1]) * 0.25, cy * 0.5 + (py + Y[i + 1]) * 0.25
      px, py = cx, cy
      X[i], Y[i] = nx, ny
    end
  end
  for i = 2, n - 1 do
    local dx, dy = X[i] - tx[i], Y[i] - ty[i]
    local d = sqrt(dx * dx + dy * dy)
    if d > 3.2 then X[i], Y[i] = tx[i] + dx / d * 3.2, ty[i] + dy / d * 3.2 end
  end

  return M.measure()
end

-- Lengths, bends and edges of the line. ox, oy: the line before it was laid through the room there is (room.lua); the edges of the road stay where they are
function M.measure(ox, oy)
  local X, Y, S, n, segs = M.x, M.y, M.seg, M.n, M.segs
  local s = 0
  M.s[1] = 0
  for i = 2, n do s = s + sqrt((X[i] - X[i - 1]) ^ 2 + (Y[i] - Y[i - 1]) ^ 2) M.s[i] = s end
  M.length = s
  for i = 1, n do
    local a, b = max(1, i - 2), min(n, i + 2)
    local ux, uy, vx, vy = X[i] - X[a], Y[i] - Y[a], X[b] - X[i], Y[b] - Y[i]
    local lu, lv = sqrt(ux * ux + uy * uy), sqrt(vx * vx + vy * vy)
    M.k[i] = (lu > 0.5 and lv > 0.5) and math.atan2(ux * vy - uy * vx, ux * vx + uy * vy) / ((lu + lv) * 0.5) or 0
    local g = segs[S[i]]
    local r = (g.ra + g.rb) * 0.5
    local o = offset(g, g.lane, r)
    if ox and (X[i] ~= ox[i] or Y[i] ~= oy[i]) then local wx, wy = X[b] - X[a], Y[b] - Y[a] o = o - (-(X[i] - ox[i]) * wy + (Y[i] - oy[i]) * wx) / max(1e-3, sqrt(wx * wx + wy * wy)) end
    M.left[i], M.right[i] = r + o, r - o -- metres to either edge of the road
  end
  for i = n + 1, #M.s do M.s[i], M.k[i], M.left[i], M.right[i] = nil, nil, nil, nil end

  -- Round the block and back to the same junction: whoever is there now is met at the first visit, not at the second. The
  -- line counts only up to 60 m before it comes to the same node again; that opens up as soon as the first visit is behind us
  M.once = nil
  local first = {[segs[1].a] = 1}
  for j = 1, #segs do
    local b = segs[j].b
    if first[b] then
      local s1, s2 = M.s[first[b]], M.s[M.nodeAt[j] or n] or s
      M.once = M.index(max(s1 + (s2 - s1) * 0.4, s2 - 60))
      break
    end
    first[b] = M.nodeAt[j] or n
  end
  return true
end

-- Nearest place on the line: distance along it, metres to the left of it, index. `from`..`to` limit the search (else: up to where the
-- line comes to a place it has already been to).
function M.project(x, y, from, to)
  local X, Y, n = M.x, M.y, M.n
  if n < 2 then return 0, 0, 1 end
  from, to = max(1, from or 1), min(n, to or M.once or n)
  if to < from then to = n end
  local best, gap = from, math.huge
  for i = from, to, 3 do local d = (X[i] - x) ^ 2 + (Y[i] - y) ^ 2 if d < gap then best, gap = i, d end end
  for i = max(from, best - 2), min(to, best + 2) do local d = (X[i] - x) ^ 2 + (Y[i] - y) ^ 2 if d < gap then best, gap = i, d end end
  local i = min(best, n - 1)
  local dx, dy = X[i + 1] - X[i], Y[i + 1] - Y[i]
  local len = sqrt(dx * dx + dy * dy) + 1e-9
  dx, dy = dx / len, dy / len
  local along = (x - X[i]) * dx + (y - Y[i]) * dy
  if along < 0 and i > 1 then
    dx, dy = X[i] - X[i - 1], Y[i] - Y[i - 1]
    len = sqrt(dx * dx + dy * dy) + 1e-9
    dx, dy = dx / len, dy / len
    along = (x - X[i]) * dx + (y - Y[i]) * dy
  end
  return M.s[i] + along, (y - Y[i]) * dx - (x - X[i]) * dy, best, dx, dy
end

function M.dirAt(s) -- which way the line runs there
  if M.n < 2 then return end
  local i = min(M.index(s), M.n - 1)
  local dx, dy = M.x[i + 1] - M.x[i], M.y[i + 1] - M.y[i]
  local len = sqrt(dx * dx + dy * dy) + 1e-6
  return dx / len, dy / len
end
function M.index(s) -- point at distance s
  local n = M.n
  local i = clamp(floor(s / DS) + 1, 1, max(1, n - 1))
  while i < n - 1 and M.s[i + 1] <= s do i = i + 1 end
  while i > 1 and M.s[i] > s do i = i - 1 end
  return i
end

function M.point(s, aside)
  local i = M.index(s)
  local X, Y = M.x, M.y
  local dx, dy = X[i + 1] - X[i], Y[i + 1] - Y[i]
  local len = sqrt(dx * dx + dy * dy) + 1e-9
  dx, dy = dx / len, dy / len
  local t = s - M.s[i]
  local Z = M.z
  return X[i] + dx * t - dy * (aside or 0), Y[i] + dy * t + dx * (aside or 0), Z[i] + ((Z[i + 1] or Z[i]) - Z[i]) * clamp(t / len, 0, 1), dx, dy, i
end

return M
