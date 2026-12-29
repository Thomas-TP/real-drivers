-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- The driver: looks (perception), foresees (prediction), decides what to do, and drives (track + hands).
-- Everything it reacts to is something it has seen; it never reads the true position of a car it did not notice.
local M = {}
local eyes, future, track, hands, try = extensions.bngai_perception, extensions.bngai_prediction, extensions.bngai_track, extensions.bngai_hands, extensions.bngai_maneuver
local room = extensions.bngai_room
local min, max, abs, sqrt, floor = math.min, math.max, math.abs, math.sqrt, math.floor
local huge = math.huge

-- One person at the wheel; traffic.lua draws these for every car.
local DEFAULT = {
  pace = 1.03,        -- share of the limit they like
  headway = 1.25,     -- seconds kept behind the car in front
  accel = 2.4, brake = 2.4, -- comfortable, m/s2
  lateral = 3.4,      -- m/s2 in bends
  patience = 7,       -- seconds before taking a smaller gap
  gap = 1.4,          -- seconds left free around a crossing car
  rollsStops = 0.25,  -- share of stops rolled through when nobody is around
  lateYellow = 0.5,   -- eagerness to still take a yellow light, 0..1
  courtesy = 0.5,     -- share of drivers who stop to let somebody around an obstacle
  runsRed = 0.02,     -- share of lights just turned red that they still take
  sway = 0.12,        -- metres of wandering inside the lane
  overtakes = 1,      -- 0 never overtakes
  wander = 0,
}
M.person = {}
for k, v in pairs(DEFAULT) do M.person[k] = v end

local stockUpdate, stockSetMode, active
local st = {}
local me = {pos = vec3(), dir = vec3(), v = 0, len = 4.6, w = 1.9}
local clock = (hptimer or HighPerfTimer)()
local stats = {frames = 0, cpu = 0, cpuMax = 0, errors = 0, lastError = '', slow = {}}

local function reset()
  st = {
    -- sideways plan: from y0 to y1 metres left of the line, over yLen metres, of which yGone are behind us
    way = try.curve({}, 0, 0, 0, 0, 1), y0 = 0, y1 = 0, yLen = 1, yGone = 1, yDone = 1,
    accel = 0, nextPlan = 0, nextBuild = 0, dirty = true, stops = {}, lights = {}, guess = {}, why = 'start', signal = 0,
    still = 0, stuck = 0, phase = math.random() * 100, events = {}, waitSince = nil, laneWish = nil, near = 1, s = 0, y = 0, joins = {},
  }
  track.wander, track.roads, track.clock = M.person.wander, M.person.roads, eyes.time
  hands.reset()
end

------------------------------------------------------------------ sideways plan
local function plannedY(ahead) return try.at(st.way, st.yGone + ahead) end
-- A new way always goes on from the old one without a kink, whatever was under way: from y (left out: where the plan is now)
local function setWay(y, y1, length)
  local d, a = try.slope(st.way, st.yGone)
  st.way = try.curve({}, y or plannedY(0), d, a, y1, length)
  st.y0, st.y1, st.yLen, st.yGone, st.yDone = st.way.y0, y1, length, 0, 0
end
-- A junction where cars are to be expected, not just the mouth of a track or a yard.
local MINOR = {track = true, service = true, alley = true}
local function realCrossing(node)
  local n = 0
  for c in pairs(mapmgr.mapData.graph[node] or {}) do
    local q = future.roadInfo(node, c) or future.roadInfo(c, node)
    if not (q and MINOR[q.c]) then n = n + 1 end
  end
  return n > 2
end

local function moveTo(y, length)
  if abs(y - st.y1) < 0.12 then return end
  setWay(nil, y, max(6, length) * (1 + 0.35 * (try.car.heavy or 0)))
end

------------------------------------------------------------------ the scene, measured along our line
local function place(t)
  local s, y, i, dx, dy = track.project(t.pos.x, t.pos.y)
  if track.once and abs(y) > 3 then -- a small loop: it may stand on the part that leads back to where we are now
    local s2, y2, i2, dx2, dy2 = track.project(t.pos.x, t.pos.y, track.once, track.n)
    if abs(y2) < 2.5 and s2 - st.s < 45 then s, y, i, dx, dy = s2, y2, i2, dx2, dy2 end
  end
  t.s, t.y, t.i = s, y, i
  t.along = t.dir.x * dx + t.dir.y * dy
  t.vs = t.vel.x * dx + t.vel.y * dy
  t.vy = -t.vel.x * dy + t.vel.y * dx
  local side = sqrt(max(0, 1 - t.along * t.along))
  t.halfS = (abs(t.along) * t.length + side * t.width) * 0.5
  t.halfY = (abs(t.along) * t.width + side * t.length) * 0.5
  local z = track.z[i] or t.pos.z
  t.level = abs(t.pos.z - z) < 4.5
  t.beyond = s <= 0.5 and (t.pos - me.pos):dot(me.dir) < 0 and s < st.s or s - t.halfS >= track.length + (track.closed and 10 or 0.5) -- past the end of our line, with its tail as well: one waiting right there is still in the way
end

local function inWay(t, y, margin) return abs(t.y - y) < (me.w * 0.5 + t.halfY + margin) end

local function sees(x, y, z) -- free line of sight to a place on the road
  local eye = me.eye
  local dx, dy, dz = x - eye.x, y - eye.y, z + 1 - eye.z
  local d = sqrt(dx * dx + dy * dy + dz * dz)
  if d < 2 then return true end
  return obj:castRayStatic(eye, vec3(dx / d, dy / d, dz / d), d) > d - 2
end

-- How far the road ahead can be overlooked, in metres.
local function sight(maxDist)
  local d = 20
  while d < maxDist do
    local s = st.s + d
    if s > track.length - 3 then return d end
    local x, y, z = track.point(s, 1)
    if not sees(x, y, z) then return d - 15 end
    d = d + 15
  end
  return maxDist
end

-- Posts, kerb islands, walls: the first solid thing on a strip `y` metres left of our line, between two
-- places on it. Returns its distance along the line. A slope is not one: there the higher ray goes further.
local function solid(y, from, to)
  local s = from
  while s < to do
    local e = min(to, s + 10, track.length - 0.5)
    if e - s < 1 then return end
    local first
    for side = -1, 1 do
      local w = y + side * me.w * 0.5
      local ax, ay, az = track.point(s, w)
      local bx, by, bz = track.point(e, w)
      az, bz = obj:getSurfaceHeightBelow(vec3(ax, ay, az + 1.2)), obj:getSurfaceHeightBelow(vec3(bx, by, bz + 1.2))
      if abs(az - bz) < 3 then
        local d = vec3(bx - ax, by - ay, bz - az)
        local len = d:length()
        d:normalize()
        local low = obj:castRayStatic(vec3(ax, ay, az + 0.35), d, len)
        if low < len - 0.05 and obj:castRayStatic(vec3(ax, ay, az + 0.55), d, len) < low + 0.6 then first = min(first or 1e9, s + low) end
      end
    end
    if first then return first end
    s = e
  end
end

-- How far to one side (-1 right, 1 left) the ground beside the road is free of posts, walls, kerbs and ditches,
-- from `y` metres aside up to `most`, between two places along the road. Returns metres from the line.
local function clearTo(side, y, most, from, to)
  while y < most do
    local s, last, lastRoad = from, nil, nil
    while s < to do
      local e = min(to, s + 7, track.length - 0.5)
      if e - s < 1 then break end
      local ax, ay, az = track.point(s, y * side)
      local bx, by, bz = track.point(e, y * side)
      local ha, hb = obj:getSurfaceHeightBelow(vec3(ax, ay, az + 1.2)), obj:getSurfaceHeightBelow(vec3(bx, by, bz + 1.2))
      if abs(ha - az) > 0.45 or abs(hb - bz) > 0.45 then return y - 0.2 end
      if last and abs(ha - last - (az - lastRoad)) > 0.35 then return y - 0.2 end
      last, lastRoad = ha, az
      local d = vec3(bx - ax, by - ay, hb - ha)
      local len = d:length()
      d:normalize()
      if obj:castRayStatic(vec3(ax, ay, ha + 0.4), d, len) < len - 0.05 then return y - 0.2 end
      s = e
    end
    y = y + 0.18
  end
  return most
end

------------------------------------------------------------------ rules of the road
-- Collects what the signs and lights ahead ask: list of {s, kind, node index, turn}.
local function readRules()
  local list = {}
  local segs = track.segs
  for i = track.at or 1, #segs do
    local g, h = segs[i], segs[i + 1]
    local nodeS = track.s[track.nodeAt[i] or track.n] or track.length
    if nodeS - st.s > 170 then break end
    local rule = future.approach(g.b, g.a)
    local turn = h and track.turnBetween(g, h) or 0
    local left = turn -- how far to the left it goes on the way: over to the street opposite is a left turn too, though in the end the direction is the same
    -- short pieces inside a crossing bend a little each; what counts is the whole turn
    if h then
      local len, k = 0, i + 1
      while segs[k + 1] and len < 22 do turn = turn + track.turnBetween(segs[k], segs[k + 1]) left = max(left, turn) len = len + segs[k].len k = k + 1 end
    end
    local light, lightS
    future.eachSignal(g.a, g.b, function(action, pos)
      local t = (pos.x - g.pa.x) * g.dx + (pos.y - g.pa.y) * g.dy
      if action ~= 3 then
        light, lightS = action, nodeS - (g.len - t)
        local at, off = track.project(pos.x, pos.y) -- where it really stands along our own line
        if abs(off) < 16 and abs(at - lightS) < 22 then lightS = at end
      elseif not rule or rule.r == 'stop' then rule = rule or {r = 'stop', f = 'game'} end
    end)
    -- a lane that leaves for the right just before the light has none of its own in the map: the same light holds for it
    if not light and h and mapmgr.signalsData and mapmgr.signalsData[g.a] then
      for b in pairs(mapmgr.signalsData[g.a]) do
        local q = mapmgr.mapData.positions[b]
        local x, y = q and q.x - g.pa.x or 0, q and q.y - g.pa.y or 0
        if b ~= g.b and (x * g.dx + y * g.dy) > 0.5 * sqrt(x * x + y * y) then
          future.eachSignal(g.a, b, function(action, pos)
            if action == 3 then return end
            local at, off = track.project(pos.x, pos.y)
            if abs(off) < 9 and at > st.s - 20 and abs(at - (nodeS - g.len)) < 25 then light, lightS = action, at end
          end)
        end
      end
    end
    if light then list[#list + 1] = {s = lightS, kind = 'light', action = light, node = g.b, from = g.a, nodeS = nodeS, turn = turn, left = left, id = g.a .. '>' .. g.b}
    elseif rule then
      local line = rule.d and rule.d < 26 and rule.d or 0
      local crossing = 0 -- room the crossing road takes
      for c, e in pairs(mapmgr.mapData.graph[g.b]) do if c ~= g.a and not (h and c == h.b and abs(turn) < 0.5) then crossing = max(crossing, min(9, mapmgr.mapData.radius[g.b] or 3)) end end
      line = max(line, crossing + 0.8)
      local kind = rule.r
      if kind == 'light' then kind = 'inside' end
      list[#list + 1] = {s = nodeS - line, kind = kind, node = g.b, from = g.a, nodeS = nodeS, turn = turn, left = left, id = g.a .. '>' .. g.b, sure = rule.f ~= 'guess', merge = rule.m}
    end
  end
  return list
end

------------------------------------------------------------------ speed along the line
local allowed, reachT, rampV = {}, {}, {}
M.allowed = allowed -- for the tools
local function speedLine()
  local p = M.person
  local n, segs = track.n, track.segs
  local lat = p.lateral * (1 - 0.3 * (try.car.heavy or 0)) -- a lorry leans and slides long before a car does
  local first = max(1, st.near - 1)
  -- the last stretch of a slip road is for getting up to the speed of the motorway it joins
  local joinS, joinV
  for i = n, first, -1 do
    local g = segs[track.seg[i]]
    if g.class == 'highway' or g.class == 'motorway' then joinS, joinV = track.s[i], g.limit
    elseif g.class == 'ramp' and joinS and joinS - track.s[i] < 170 and joinV > g.limit then rampV[i] = joinV
    else rampV[i] = nil end
  end
  for i = first, n do
    local g = segs[track.seg[i]]
    local k = abs(track.k[i])
    if i > 1 and i < n then k = (abs(track.k[i - 1]) + 2 * k + abs(track.k[i + 1])) * 0.25 end
    local limit = (g.class == 'ramp' and rampV[i] or g.limit) * p.pace
    -- narrow roads are driven more slowly than the sign allows
    local room = track.left[i] + track.right[i]
    if room < 5.2 and not g.oneWay then limit = min(limit, 5 + room * 2.4) end
    if g.class == 'track' then limit = min(limit, 11) end
    allowed[i] = min(limit, k > 0.0015 and sqrt(lat / k) or 99)
    if track.ramp[i] then allowed[i] = min(allowed[i], track.ramp[i]) end -- a bank down or a ramp: not flying, and not nose first
    -- the less room, the slower: through a gap at walking pace, and where no way through was found as well, looking
    local gap = track.laid[i]
    if track.shut[i] then allowed[i] = min(allowed[i], 2.2) elseif gap then allowed[i] = min(allowed[i], k > 0.03 and sqrt(min(lat, 1 + 2.4 * gap) * (1 - 0.6 * (try.car.heavy or 0)) / k) or 99, gap < 0.3 and 1 + 11 * gap or 2.6 + 12 * gap)
      if i > 1 and i < n then -- and no faster than the wheel can be turned
        local change = abs(track.k[i + 1] - track.k[i - 1]) / max(0.5, track.s[i + 1] - track.s[i - 1])
        if change > 0.01 then allowed[i] = min(allowed[i], max(1.8, 0.9 * try.car.kmax / change)) end
      end
    end
  end
  local from, to = room.unsure()
  if from then for i = max(first, from), min(n, to) do allowed[i] = min(allowed[i], 2.6) end end
  if track.closed then -- the front of the car, not its middle, stops at the end of the road
    for i = n, first, -1 do if track.length - track.s[i] > me.len * 0.5 + 1 then break end allowed[i] = 0 end
  end
  for i = n - 1, first, -1 do
    local ds = track.s[i + 1] - track.s[i]
    allowed[i] = min(allowed[i], sqrt(allowed[i + 1] ^ 2 + 2 * p.brake * (track.laid[i + 1] and 0.6 or 0.85) * ds))
  end
end

-- When would the car reach each point if nothing stood in the way? From speed v at distance s.
local function arrival(v, s)
  local i0 = track.index(s)
  local t, u = 0, max(v, 0.5)
  local acc = M.person.accel
  for i = i0 + 1, track.n do
    local ds = track.s[i] - max(track.s[i - 1], i == i0 + 1 and s or 0)
    u = min(sqrt(u * u + 2 * acc * ds), max(allowed[i] or 5, 1.5))
    t = t + ds / u
    reachT[i] = t
  end
  for i = 1, i0 do reachT[i] = 0 end
end
local function timeAt(s) return reachT[track.index(s)] or 99 end

------------------------------------------------------------------ longitudinal pieces
local function follow(gap, vLead, spare)
  local p = M.person
  local v = me.v
  gap = max(gap, 0.1)
  local star = (spare or 2.2) + max(0, v * p.headway + v * (v - vLead) / (2 * sqrt(p.accel * p.brake)))
  local a = p.accel * (1 - (star / gap) ^ 2)
  -- what physics really needs, so that a sudden stop ahead is answered in full
  local closing = v - vLead
  if closing > 0.3 then
    local need = closing * closing / (2 * max(gap - 1.2, 0.3))
    if need > 3 then a = min(a, -need * 1.15) else a = max(a, -max(need * 1.6, 1.8) - (gap < 2 and 2 or 0)) end
  else a = max(a, -2) end
  return max(a, -9)
end
local function stopAt(dist) -- comfortable halt with the nose at `dist` metres
  local v = me.v
  if dist < 0.4 then return v > 0.3 and -4 or -1 end
  local need = v * v / (2 * dist)
  local b = M.person.brake
  if need > b * 0.72 then return -need * 1.04 end
  return min(M.person.accel, (sqrt(2 * b * 0.72 * dist) - v) * 1.4)
end

------------------------------------------------------------------ others at crossings
-- Does car t, on one of its likely ways, cross our line? Returns the first meeting on each way:
-- {s1, s2 = part of our line it covers, t1, t2 = when, p = likelihood, along = same direction, headOn}
local function meetings(t, now, out)
  local g = st.guess[t.id]
  if not g or now - g.at > 0.28 then
    g = g or {}
    g.at, g.paths = now, future.predict(t, M.leaderOf, st.joinSoon and now - st.joinSoon < 0.5 and t.speed > 11 and 9 or nil)
    st.guess[t.id] = g
  end
  local shiftT = now - g.at
  local STEP = future.STEP
  for _, path in ipairs(g.paths) do if path.p > 0.1 then
    local found
    local px, py, far = t.pos.x, t.pos.y, 0
    local count = #path.points
    for j = 1, count do
      local q = path.points[j]
      local dx, dy = q.pos.x - px, q.pos.y - py
      local len = sqrt(dx * dx + dy * dy)
      local parts = max(1, math.ceil(len / 3))
      for k = 1, parts do
        local x, y = px + dx * k / parts, py + dy * k / parts
        local when = (j - 1 + k / parts) * STEP - shiftT
        local s, off, _, tx, ty = track.project(x, y, max(1, st.near - 4))
        if s > st.s - 6 and s < track.length - 1 then
          local c = len > 0.4 and (dx * tx + dy * ty) / len or t.dir.x * tx + t.dir.y * ty
          local side = sqrt(max(0, 1 - c * c))
          local halfY = (abs(c) * t.width + side * t.length) * 0.5
          local halfS = (abs(c) * t.length + side * t.width) * 0.5
          if abs(off - plannedY(max(0, s - st.s))) < me.w * 0.5 + halfY + 0.35 then
            if not found then found = {id = t.id, track = t, p = path.p, s1 = s - halfS, s2 = s + halfS, t1 = when, t2 = when, along = c > 0.75, headOn = c < -0.75, v = q.speed, sAt = s, path = path, far = far + len * k / parts} end
            found.s1, found.s2, found.t2 = min(found.s1, s - halfS), max(found.s2, s + halfS), when
          elseif found and when > found.t2 + 0.6 then break end
        end
      end
      px, py, far = q.pos.x, q.pos.y, far + len
    end
    if found then out[#out + 1] = found end
  end end
end

-- The rule the other one faces before the place where we meet.
local function ruleOf(m)
  local ids = m.path.ids
  if not ids then return end
  for i = 2, min(#ids, 6) do
    local r = future.approach(ids[i], ids[i - 1])
    if r and r.r ~= 'inside' and #ids > i then
      local p = mapmgr.mapData.positions[ids[i]]
      local s = track.project(p.x, p.y)
      if s > m.s1 - 14 and s < m.s2 + 14 then return r.r, r.f, ids[i], ids[i - 1] end
    end
  end
end

local function mustYield(rule, m, now)
  local t = m.track
  if t.siren and not (t.along > 0.5 and not rule) then return true end -- from behind on our own road he is let past, not braked for
  local fromRight = m.track.vy > 0.3 -- moving to our left means it comes from the right
  local opposing = t.along < -0.6
  if rule then -- compare how both roads come in: our own line may already bend away
    local p, q = mapmgr.mapData.positions[rule.from], mapmgr.mapData.positions[rule.node]
    if p and q then
      local ax, ay = q.x - p.x, q.y - p.y
      local len = sqrt(ax * ax + ay * ay) + 1e-6
      ax, ay = ax / len, ay / len
      opposing = ax * t.dir.x + ay * t.dir.y < -0.55
      fromRight = not opposing and ax * t.dir.y - ay * t.dir.x > 0.35
    end
  end
  local theirs, source = ruleOf(m)
  local kind = rule and rule.kind or 'none'
  local lights = kind == 'light'
  if lights or theirs == 'light' then
    if theirs == 'stop' or theirs == 'yield' then return false end
    if lights and rule.action == 2 then return true end
    return opposing and rule ~= nil and rule.left > 0.5
  end
  if kind == 'stop' then
    if theirs == 'stop' then
      local arrived = st.stops[rule.id]
      if t.speed > 1.5 and t.s > rule.s - 25 and abs(m.s1 - t.s) < 6 then return true end -- already crossing
      if t.stoppedSince and arrived then
        if abs(t.stoppedSince - arrived) < 0.4 then return fromRight and now - arrived < 4 end
        return t.stoppedSince < arrived and now - arrived < 6
      end
      return m.t1 < 1.5 and t.speed > 2
    end
    return true
  end
  if kind == 'yield' then
    if theirs == 'stop' then return false end
    if theirs == 'yield' then return rule.left > 0.5 and opposing or fromRight end
    return true
  end
  if theirs == 'stop' or theirs == 'yield' then return false end
  if kind == 'inside' and m.along and abs(rule.turn) > 0.35 then
    -- in the middle of a crossing, both about to drive the same road: who turns into it waits for who is on it already
    local x, y = track.dirAt(m.sAt + 8)
    if x and abs(math.atan2(t.dir.x * y - t.dir.y * x, t.dir.x * x + t.dir.y * y)) < abs(rule.turn) - 0.25 then return true end
  end
  if kind == 'right' then
    if opposing then return rule.left > 0.5 end
    return fromRight
  end
  if opposing then return rule ~= nil and rule.left > 0.5 end
  return false
end

-- Nearest vehicle in front of t in its lane, for predictions.
function M.leaderOf(t)
  local best, speed
  local function test(o, x, y, len, v)
    local ax, ay = x - t.pos.x, y - t.pos.y
    local ahead = ax * t.dir.x + ay * t.dir.y
    if ahead > 0 and ahead < 70 and abs(ax * t.dir.y - ay * t.dir.x) < 1.6 then
      local gap = ahead - (t.length + len) * 0.5
      if not best or gap < best then best, speed = gap, max(0, v) end
    end
  end
  for id, o in pairs(eyes.tracks) do if id ~= t.id and o.known then test(o, o.pos.x, o.pos.y, o.length, o.vel:dot(t.dir)) end end
  return best, speed
end

------------------------------------------------------------------ changing lane, passing
local function sideFree(dy, now) -- is there room at `dy` metres to the left (same direction)?
  local y = st.y1 + dy
  -- the look over the shoulder: whoever is right beside us is seen, noticed before or not
  for id, o in pairs(mapmgr.getObjects()) do
    if id ~= objectId then
      local mid = eyes.middle[id] or o.pos
      local rx, ry = mid.x - me.pos.x, mid.y - me.pos.y
      local lon, lat = rx * me.dir.x + ry * me.dir.y, -rx * me.dir.y + ry * me.dir.x
      if abs(lon) < me.len + 3.5 and lat * dy > (abs(lon) > me.len * 0.8 and 1 or 0) * abs(dy) and (me.v > 2 or abs(lat) > (abs(lon) > me.len and 1.7 or 0.8)) and abs(lat) < abs(dy) + 1.6 then return false end
    end
  end
  for _, t in pairs(st.scene) do
    -- somebody on the far side of that lane who wants it too (indicator, or already coming over)
    local far = (t.y - y) * (dy > 0 and 1 or -1)
    if t.along > 0.7 and far > 1.2 and far < 5.5 and abs(t.s - st.s) < me.len + t.halfS + 4 + me.v * 0.4 then
      local toward = dy > 0 and -1 or 1 -- sideways, left is positive; the game's indicator is -1 left, 1 right
      if (t.signal or 0) * toward < -0.3 or (t.vy or 0) * toward > 0.4 then return false end
    end
    if t.along > 0.3 and abs(t.y - y) < me.w * 0.5 + t.halfY + 0.35 then
      local gap = abs(t.s - st.s) - t.halfS - me.len * 0.5
      if t.s > st.s then
        if gap < 2 + max(0, me.v - t.vs) * 2 + me.v * 0.25 then return false end
      else
        local closing = t.vs - me.v
        -- after a long wait we take a gap that asks the other to brake gently
        local waited = me.v < 6 and st.stoodSince and clamp((now - st.stoodSince - 5) / 15, 0, 1) or 0
        if gap < 2 + me.v * (0.45 - 0.2 * waited) + max(0, closing) * (1.2 - 0.5 * waited) + max(0, closing) ^ 2 / (5 + 3.5 * waited) then return false end
      end
    end
  end
  return true
end

local function speedOfLane(dy) -- how fast that lane lets us go
  local y, best, gapBest = st.y1 + dy, huge, 999
  for _, t in pairs(st.scene) do
    if t.s > st.s and t.along > 0.3 and abs(t.y - y) < 1.5 then
      local gap = t.s - st.s - t.halfS - me.len * 0.5
      if gap < 12 + me.v * 4 then
        local v = t.vs + max(0, gap - me.v * 1.5) * 0.12
        if v < best then best, gapBest = v, gap end
      end
    end
  end
  return best, gapBest
end

-- Oncoming traffic on the strip y during the next T seconds, over the stretch we need?
local function oncomingFree(y, length, T, waited)
  local first -- those behind the first one cannot get here before it does
  for _, t in pairs(st.scene) do
    if t.along < -0.2 and abs(t.y - y) < me.w * 0.5 + t.halfY + 0.5 and t.s > st.s - 2 and (not first or t.s < first.s) then first = t end
  end
  if not first then return true end
  st.first = string.format('%s at %.0f vs %.0f', first.id, first.s - st.s, first.vs)
  -- after a long wait one goes for a gap that makes the other lift off a little
  local press = clamp(((waited or 0) - 8) / 12, 0, 1)
  return first.s - first.halfS - max(0, -first.vs) * (T + 1.2 - press) * (1 - 0.25 * press) >= st.s + length + (first.speed < 0.6 and 0 or 6 - 2 * press)
end

-- The outlines of the cars that stand (or drive slower than `slow`) within `far` metres on our level, as places {x, y, x, y, ...}; nil when there are none
local function standing(far, slow)
  local out = {}
  for id, o in pairs(mapmgr.getObjects()) do if id ~= objectId and o.vel:squaredLength() < (slow and slow * slow or 0.5) then
    local mid = eyes.middle[id] or o.pos
    if abs(mid.z - me.pos.z) < 2.5 + 0.2 * mid:distance(me.pos) and mid:distance(me.pos) < far then
      local hl, hw = (obj:getObjectInitialLength(id) or 4.5) * 0.5, (obj:getObjectInitialWidth(id) or 1.9) * 0.5
      local ux, uy = o.dirVec.x, o.dirVec.y
      for a = -1, 1.01, 0.2 do for q = -1, 1, 2 do out[#out + 1] = mid.x + ux * hl * a - uy * hw * q out[#out + 1] = mid.y + uy * hl * a + ux * hw * q end end
      for a = -0.5, 0.51, 0.5 do for q = -1, 1, 2 do out[#out + 1] = mid.x + ux * hl * q - uy * hw * a out[#out + 1] = mid.y + uy * hl * q + ux * hw * a end end
    end
  end end
  return out[1] and out or nil
end

-- Does anybody stand or come where we would roll backwards at `back` m/s? His box and ours, half a second at a time
local function comesBehind(back)
  for id, o in pairs(mapmgr.getObjects()) do if id ~= objectId then
    local mid = eyes.middle[id] or o.pos
    local rx, ry = mid.x - me.pos.x, mid.y - me.pos.y
    if rx * rx + ry * ry < 1600 and abs(mid.z - me.pos.z) < 2.5 + 0.2 * sqrt(rx * rx + ry * ry) then
      local lon, lat = rx * me.dir.x + ry * me.dir.y, -rx * me.dir.y + ry * me.dir.x
      local vlon, vlat = o.vel.x * me.dir.x + o.vel.y * me.dir.y, -o.vel.x * me.dir.y + o.vel.y * me.dir.x
      local c, q = abs(o.dirVec.x * me.dir.x + o.dirVec.y * me.dir.y), abs(-o.dirVec.x * me.dir.y + o.dirVec.y * me.dir.x)
      local hl, hw = (obj:getObjectInitialLength(id) or 4.5) * 0.5, (obj:getObjectInitialWidth(id) or 1.9) * 0.5
      local long, wide = me.len * 0.5 + c * hl + q * hw, me.w * 0.5 + q * hl + c * hw + 0.35
      for k = 0, 4 do
        local t = k * 0.5
        local at, aside = lon + (vlon + back) * t, abs(lat + vlat * t)
        if lon < me.len * 0.4 and at < 0 and -at < long + 0.6 and aside < wide and not (k == 0 and vlon < -0.5) then return id end
      end
    end
  end end
end

local function log_(what) st.events[#st.events + 1] = string.format('%.1f %s', eyes.time(), what) if #st.events > 40 then table.remove(st.events, 1) end end

local function changeLane(step) -- step -1 left, +1 right
  local g = track.segs[track.at]
  local old = g.lane
  local width = track.laneWidth(g)
  track.setLane(old + step)
  -- the line itself jumps aside, so the plan starts from where the car now is relative to it
  local move = (track.offset(g, g.lane, (g.ra + g.rb) * 0.5) - track.offset(g, old, (g.ra + g.rb) * 0.5))
  setWay(plannedY(0) + move, 0, max(14, max(me.v, me.guide and me.guide.v or 0) * 4.2) * (1 + 0.35 * (try.car.heavy or 0)))
  st.dirty, st.laneSince, st.jumped = true, eyes.time(), true
  log_('lane ' .. (step < 0 and 'left' or 'right'))
end

-- Two cars heading for the same lane from both sides: the one with the longer way to go returns.
local function giveUpLane(now)
  if not st.laneStep or now - (st.laneSince or -9) > 3.5 or st.yDone >= 1 then st.laneStep = nil return end
  local mine = abs(st.y)
  if mine < 1.5 then return end
  for _, t in pairs(st.scene) do
    if t.along > 0.7 and t.y * st.y < 0 and abs(t.y) < 5 and abs(t.s - st.s) < me.len * 0.5 + t.halfS + 3 + me.v * 0.25 and (t.vy or 0) * t.y < 0 and abs(t.vy or 0) > 0.35
      and (abs(t.y) < mine - 0.3 or abs(abs(t.y) - mine) <= 0.3 and t.id < objectId) then
      local back = -st.laneStep
      st.laneStep = nil
      changeLane(back)
      log_('back, ' .. t.id .. ' comes too')
      return
    end
  end
end

-- Somebody on a slip road to the right of our road, near enough to come in where we would go back to the right lane.
local function rampBeside()
  for _, t in pairs(st.scene) do
    if t.along > 0.6 and t.speed > 3 and t.s > st.s - 15 - max(0, t.speed - me.v) * 4 and t.s < st.s + 30 + max(0, me.v - t.speed) * 6 then
      local edge = -track.right[track.index(clamp(t.s, 0, track.length - 1))] -- the edge of the whole road on that side
      if t.y < edge - 0.3 and t.y > edge - 14 then return true end
    end
  end
  return false
end

local function considerLanes(now, leader)
  giveUpLane(now)
  local g = track.segs[track.at]
  if not g or #g.own < 2 or st.pass or me.v < 2 and not (leader and leader.vs < 1) then st.laneWish = nil return end
  if now - (st.laneSince or -9) < 3 or st.pushed then return end
  local wish
  local limit = g.limit * M.person.pace
  -- pushed from behind for more than a moment: out of his way, to the right if there is room
  -- (never while he still touches us: steering then is what turns a pushed car round)
  if st.pushedAt and not st.pushed and now - st.pushedAt < 5 and now - (st.laneSince or -9) > 3 and st.fled ~= st.pushedSince then
    local w = track.laneWidth(g)
    for _, step in ipairs({1, -1}) do
      if g.lane + step >= 1 and g.lane + step <= #g.own and sideFree(-step * w, now) then
        changeLane(step) st.laneWish, st.laneStep = nil, step
        st.fled = st.pushedSince -- once is enough
        log_('out of the way of the one pushing')
        return
      end
    end
  end
  -- a siren behind us in our lane: the next lane, the right one first
  if st.clearLane and now - st.clearLane < 0.5 then
    local w = track.laneWidth(g)
    for _, step in ipairs({1, -1}) do
      if g.lane + step >= 1 and g.lane + step <= #g.own and sideFree(-step * w, now) then
        changeLane(step) st.laneWish, st.laneStep = nil, step
        log_('out of the way of the siren')
        return
      end
    end
    eyes.checkMirrors(0.5)
  end
  -- a turn coming up decides first
  for _, r in ipairs(st.rules) do
    if abs(r.turn) > 0.6 and r.s - st.s < 25 + me.v * 7 then
      local want = r.turn > 0 and 1 or #g.own
      if g.lane ~= want then wish = {step = want < g.lane and -1 or 1, must = true, till = max(0, r.s - st.s - 5)} end
      st.turning = true
      break
    end
  end
  -- the road parts ahead: be in a lane that leads where we want to go. low, high: the lanes we may use until then
  local low, high = 1, #g.own
  local here_ = future.roadInfo(g.a, g.b)
  local ring = here_ and here_.o -- on a roundabout nobody changes lanes to gain a place
  for k = track.at, #track.segs - 1 do
    local a_, b_ = track.segs[k], track.segs[k + 1]
    local d = (track.s[track.nodeAt[k] or track.n] or track.length) - st.s
    if d > 60 + me.v * 10 then break end
    local r = future.lanesInto(a_.a, a_.b, b_.b)
    if r and r.to - r.from + 1 < r.n1 then
      local shift = a_.lane - g.lane -- lanes may have been added on the way there
      low, high = max(low, r.from - shift), min(high, r.to - shift)
      if not wish and (a_.lane < r.from or a_.lane > r.to) then
        if d < me.v * 3 + 8 then
          local out = a_.lane < r.from and 1 or -1
          if ring and d > 6 and g.lane + out >= 1 and g.lane + out <= #g.own and sideFree(-out * track.laneWidth(g), now) then -- out of a roundabout straight from the inner lane
            changeLane(out) st.laneWish, st.laneStep = nil, out
            return
          end
          if track.missExit(k) then st.dirty = true log_('missed the exit') end
          return
        end
        wish = {step = a_.lane < r.from and 1 or -1, must = true, till = max(0, d - 5)}
        if g.lane + wish.step < 1 or g.lane + wish.step > #g.own then wish = nil end
        st.turning = true
      end
      break
    end
  end
  if not wish and st.entering and now - st.entering.at < 0.5 and g.lane == #g.own and g.lane > 1 and M.person.courtesy > 0.25 then
    wish = {step = -1, gain = 9, polite = true}
  end
  if not wish and not st.turning and not ring then
    local w = track.laneWidth(g)
    local here = min(limit, (speedOfLane(0)))
    local gain = 1.2
    if g.lane > 1 then
      local v = min(limit, (speedOfLane(w)))
      if v > here + gain then wish = {step = -1, gain = v - here} end
    end
    if g.lane < #g.own then
      local v, gap = speedOfLane(-w)
      v = min(limit, v)
      -- passing on the right only when it is much better; going back right once it costs nothing
      if v > here + 3 and (not wish or v > here + wish.gain + 1) then wish = {step = 1, gain = v - here}
      elseif not wish and v >= limit - 0.5 and gap > me.v * 3 and g.lane < #g.own and #g.own > 1 and not (st.joins and next(st.joins)) and not rampBeside() then wish = {step = 1, back = true} end
    end
  end
  st.turning = nil
  if wish and not wish.must and st.sirenBy and now - st.sirenBy < 3 then wish = nil end -- out of his way: stay there until he is past
  if wish and not wish.must and (g.lane + wish.step < low or g.lane + wish.step > high) then wish = nil end
  -- nobody moves over into a lane that ends in a moment
  if wish and wish.step > 0 then
    for k = track.at, #track.segs do
      if k > track.at and (track.s[track.nodeAt[k - 1] or track.n] or track.length) - st.s > (wish.till or 40 + me.v * 8) then break end
      if #track.segs[k].own < g.lane + 1 then wish = nil break end
    end
  end
  -- not in the middle of a bend that already asks for most of the grip
  if wish and not wish.must and me.v > 12 then
    for j = st.near, track.n do
      if track.s[j] > st.s + me.v * 3.5 then break end
      if abs(track.k[j]) * me.v * me.v > (1.15 - 0.6 * (try.car.heavy or 0)) * M.person.lateral then wish = nil break end
    end
  end
  -- finish the move well before the lanes change or a junction begins, or leave it
  if wish then
    local room = max(14, me.v * 4.2) + me.v * 0.9 + 4
    for k = track.at + 1, #track.segs do
      local i0 = nil
      for j = st.near, track.n do if track.seg[j] == k then i0 = j break end end
      if not i0 or track.s[i0] - st.s > room then break end
      if not wish.must and (#track.segs[k].own < #g.own or track.segs[k].class ~= g.class) then wish = nil break end
    end
    for _, q in ipairs(st.rules) do if wish and not wish.must and q.kind ~= 'priority' and q.nodeS > st.s and q.s - st.s < room then wish = nil end end
  end
  if not wish then st.laneWish = nil return end
  local old = st.laneWish
  if old and old.step == wish.step then wish.since = old.since else wish.since = now eyes.checkMirrors(1.3) end
  st.laneWish = wish
  local wait = wish.back and 1.4 or wish.polite and 0.5 or 0.9
  if now - wish.since > wait then
    local w = track.laneWidth(g)
    local tight = me.v < 3 and leader and leader.s - leader.halfS - st.s - me.len * 0.5 < 6 -- no room to swing out
    if not tight and sideFree(-wish.step * w, now) then changeLane(wish.step) st.laneWish, st.laneStep = nil, wish.step
    elseif math.random() < 0.1 then eyes.checkMirrors(1) end
  end
end

-- Those that stand around where a move of ours would go; `moving`: also the ones that drive.
local function near(from, to, moving)
  local list = {}
  for _, t in pairs(st.scene) do if t.s + t.halfS > st.s + from and t.s - t.halfS < st.s + to and (t.speed < 1.5 or moving and moving(t)) then list[#list + 1] = t end end
  return list
end

local trial, trialWay, rolled = {}, {}, {}
-- A way round `t` that the car can really drive: tried out in the head, the widest and gentlest first.
-- backed: metres we would reverse before. Returns {y, length, T, room, near}.
local function findWay(t, backed, side)
  local gap = t.s - t.halfS - st.s - me.len * 0.5 + (backed or 0)
  local i = track.index(clamp(t.s, 0, track.length - 1))
  local limit = track.segs[track.at].limit * M.person.pace
  local heavy = try.car.heavy
  local d, a = 0, 0
  if not backed and me.v > 0.5 then d, a = try.slope(st.way, st.yGone) end
  local y0 = me.v < 0.5 and st.y or plannedY(0)
  local things = near(backed and -me.len * 0.5 - 0.3 or -me.len - 3, gap + t.halfS * 2 + me.len + 25) -- backing: whoever is behind is asked to make room
  local sides = side and {side} or abs(t.y + me.w * 0.5 + t.halfY) <= abs(t.y - me.w * 0.5 - t.halfY) and {1, -1} or {-1, 1}
  -- after a wait the tail may sweep over the verge, where there is one: grass, no post, no ditch
  local spill, verge = 0.45, 0.3 -- verge: how far past the edge of the map's road our side may stay beside him
  if st.stoodSince and eyes.time() - st.stoodSince > 2.5 and me.v < 0.6 then
    if eyes.time() > (st.spillAt or 0) then
      st.spillAt = eyes.time() + 1.5
      st.spill = clearTo(1, max(0.3, track.left[i] - 0.5), track.left[i] + 1.8, max(st.s - 1, t.s - t.halfS - 4), t.s + t.halfS + 4) - track.left[i] - 0.25
    end
    spill = clamp(st.spill + 0.05, 0.45, 1.5)
    verge = clamp(st.spill - 0.2, 0.3, 1.2) -- many roads are wider than the map says; the kerb test below keeps us off pavements
  end
  local wide = max(0.1, me.w * 0.5 - st.y - track.right[track.index(clamp(st.s, 0, track.length - 1))] + 0.12) -- a wide one on a narrow lane is over the edge as it stands
  local best
  for _, dir in ipairs(sides) do
    for _, room in ipairs(heavy > 0.5 and {1.1, 0.85, 0.6} or {1, 0.75, 0.5}) do
      local y = t.y + dir * (me.w * 0.5 + t.halfY + room)
      -- in a sharp bend his box across the road looks wider than he is: try the outermost place too, the trial run tells
      local outer = track.left[i] + verge - me.w * 0.5
      if dir > 0 and y > outer and outer - t.y > me.w * 0.5 + t.width * 0.5 + 0.3 then y = outer end
      -- on the right only where there is road, or a verge without a kerb; never over the pavement
      if (dir > 0 and y + me.w * 0.5 < track.left[i] + verge + 0.05 or dir < 0 and -y + me.w * 0.5 < track.right[i] + 0.1) then
        local cap = min(limit, room > 0.85 and 11 or room > 0.6 and 9 or 7) * (1 - 0.15 * heavy)
        local v = backed and 1 or max(2, min(me.v, cap + 2))
        local shortest = v < 2.5 and 3.5 or 6 -- from a standstill: full lock at once
        local least = v < 2.5 and shortest or max(shortest, v * sqrt(5.8 * abs(y - y0) / (heavy > 0.5 and 2 or 2.8)))
        for _, share in ipairs({1.5, 1.2, 1, 0.8, 0.6}) do
          local length = clamp(gap * share + 1.5, shortest, max(12, me.v * 4))
          if length >= least * 0.98 then
            try.curve(trialWay, y0, d, a, y, length)
            trial.s, trial.x, trial.to, trial.cap, trial.things, trial.back, trial.quick, trial.wheels, trial.k = st.s, backed or 0, gap + t.halfS * 2 + me.len * 0.5 + 2, cap, things, backed, false, nil, nil
            local r = try.try(me, trialWay, trial)
            if st.tried then st.tried[#st.tried + 1] = string.format('%s%.1f/%.0f n%.2f %s l%.1f r%.1f', backed and 'b' .. backed .. ':' or '', y, length, r.near, r.who and (r.who == t and 'him' or string.format('%d(%.0f,%.1f v%.0f)', r.who.id, r.who.s - st.s, r.who.y, r.who.vs)) or '-', r.left, r.right) end
            local slow = me.v < 1 and not backed -- from a standstill every bit helps: the way that clears best
            if r.near > (slow and 0.27 or room > 0.6 and room * 0.7 or 0.28) and (not slow or not best or r.near > best.near + 0.05) and r.right < (dir < 0 and 0.15 or wide) and r.left < spill then
              local found = {y = y, dir = dir, length = length, T = r.T, room = room, near = r.near, cap = min(cap, 2.5 + r.near * 13), side = dir}
              -- the wheels must not climb a kerb on the way
              table.clear(rolled) trial.wheels = rolled
              try.try(me, trialWay, trial)
              trial.wheels = nil
              local at, wheel, step = try.kerb(rolled)
              if not at then
                -- a first choice at a comfortable margin is good enough
                if slow or not best or found.room > best.room then best = found end
                if not slow or r.near > 0.6 then break end
              elseif not backed then st.noGo = string.format('kerb at %.0f m, wheel %d, step %.2f, y %.1f', at - st.s, wheel, step, y) end
            elseif not backed then st.noGo = string.format('no room at %.1f in %.0f: %.1f from %s, over the edge %.1f %.1f', y, length, r.near, r.who and r.who.id or '-', r.left, r.right) end
          end
        end
        if best and best.dir == dir and (me.v >= 1 or best.near > 0.6) then break end
      end
    end
    if best then break end
  end
  return best, gap
end

-- Too close to get round: how far back would it take?
local function backUp(t, now)
  if M.recording and st.stoodSince and now - st.stoodSince > 4 and now > (st.triedAt or 0) then -- for the bench: every way that was thought of
    st.triedAt, st.tried = now + 10, {}
    findWay(t) for _, b in ipairs({2, 4.5, 8}) do findWay(t, b) end
    local i = track.index(clamp(t.s, 0, track.length - 1))
    log_('STUCK ' .. string.format('gap %.1f y %.1f spill %.1f road %.1f/%.1f he %.1f half %.1f ', t.s - t.halfS - st.s - me.len * 0.5, st.y, st.spill or -9, track.left[i], track.right[i], t.y, t.halfY) .. table.concat(st.tried, '; ')) st.tried = nil
  end
  if now - (st.backedAt or -99) < 7 then return end
  for _, b in ipairs({1, 2, 3, 4.5, 6, 8}) do
    local way, gap = findWay(t, b)
    if way then
      for id, o in pairs(eyes.tracks) do if o.known and o.s and o.s < st.s and st.s - o.s - o.halfS < me.len * 0.5 + b + 0.6 and abs(o.y - st.y) < 2.2 then st.asking = now return end end
      eyes.checkMirrors(1)
      st.backing = st.backing or now
      if now - st.backing > 0.6 then
        st.reverse, st.reverseFrom, st.reverseGap, st.backing, st.backedAt = 3 + b, t.id, gap + 0.3, nil, now
        log_(string.format('backing up %.0f m', b))
      end
      return
    end
  end
  st.asking = now
end

-- Back to our own side: the shortest comfortable way that clears what we passed, tried out first.
local function wayBack(t)
  local dy = abs(plannedY(0))
  local gentle = try.car.heavy > 0.5 and 1.8 or 2.3
  local least = max(7, me.v * sqrt(5.8 * dy / gentle))
  local reach = least * 1.7 + me.len
  local things = near(-me.len - 14, reach + 10, function(o) return o.along > 0.3 and o.vs < me.v + 1 or o.along < -0.3 and o.s > st.s end)
  local d, a = try.slope(st.way, st.yGone)
  local who
  for q = 1, 5 do
    local f = q > 3 and 1.7 or 0.85 + q * 0.2
    try.curve(trialWay, plannedY(0), d, a, 0, least * f)
    trial.s, trial.x, trial.to, trial.cap, trial.things, trial.back, trial.quick, trial.wheels, trial.k = st.s, 0, least * f + me.len * 0.5, max(me.v, 6) + 2, things, nil, false, nil, nil
    local r = try.try(me, trialWay, trial)
    if r.near > (q > 3 and 0.45 or 0.7) + 0.3 * try.car.heavy then return least * f end
    who = who or r.who
  end
  return nil, who
end

-- Well before a line with nobody between, as far as one can look over him: he does not queue there, he just stands.
local function justStands(t, r)
  if r.s - t.s - t.halfS <= 10 or t.height > 1.75 or (t.signal or 0) ~= 0 then return false end
  for _, o in pairs(st.scene) do if o ~= t and o.along > 0.5 and o.s > t.s and o.s < r.s + 3 and abs(o.y - t.y) < 2.2 then return false end end
  return true
end

-- Seconds until we are far enough past a moving car to be back in front of it, foot down.
local function passTime(t)
  local rel, acc = me.v - t.vs, M.person.accel * 1.1
  local rest = t.s + t.halfS + me.len * 0.5 + 4 - st.s
  if rest <= 0 then return 0 end
  return (-rel + sqrt(max(0, rel * rel + 2 * acc * rest))) / acc, rel
end

-- Around something that stands or crawls in our lane, using the other side of the road when needed.
local function considerPassing(now, leader)
  local pass = st.pass
  if pass then
    local t = eyes.knows(pass.id)
    pass.tight = nil
    local nose = st.s + me.len * 0.5
    local behind = not t or not t.s or t.s + t.halfS + me.len * 0.5 + 3 + max(0, t.vs) * 0.3 < st.s
    local beside = behind or nose > t.s - t.halfS + 0.5
    if pass.standing and t and t.s and not beside then
      -- still in front of it: does what was planned really come out?
      trial.s, trial.x, trial.to, trial.cap, trial.things, trial.back, trial.quick, trial.wheels, trial.k = st.s, st.yGone, t.s + t.halfS - st.s + me.len * 0.5, pass.v, near(-3, t.s + t.halfS - st.s + 20), nil, false, nil, nil
      local r = try.try(me, st.way, trial)
      if r.near < 0.22 then
        local way = findWay(t, nil, sign(pass.y - t.y)) or findWay(t)
        if way then
          setWay(me.v < 0.5 and st.y or nil, way.y, way.length / (1 + 0.35 * try.car.heavy)) pass.y, pass.v = way.y, way.cap
        elseif r.near < 0.1 then
          pass.tight = true
          if me.v < 0.4 and now - pass.since > 1.5 then
            setWay(st.y, 0, 8) st.pass = nil st.noGo = 'did not fit' log_('did not fit') backUp(t, now) return
          end
        end
      end
    end
    if beside and (pass.standing and (not t or t.speed < 1.5) or behind) then
      local length, who = wayBack(t)
      if length then
        st.passed, st.passedAt = pass.id, now
        setWay(nil, 0, length) st.pass = nil log_('back in lane')
      elseif who and who ~= t and who.speed < 1.5 and who.along > -0.3 and who.s > st.s then
        -- the next one in the row
        pass.id = who.id
        local y = who.y + sign(pass.y - who.y) * (me.w * 0.5 + who.halfY + 0.75)
        if abs(y) > abs(pass.y) + 0.15 and y + me.w * 0.5 < track.left[track.index(st.s)] + 0.35 then pass.y = y moveTo(y, max(8, me.v * 2)) end
      end
    elseif t and t.s and not beside then
      local rest = t.s + t.halfS - st.s + me.len + 6
      local T = rest / max(2, me.v - max(0, t.vs) + 1)
      pass.free = oncomingFree(pass.y, max(rest, me.v * 1) - (pass.standing and 8 or 0), pass.standing and T * 0.7 or T, pass.waited)
      -- not beside it yet and someone is coming: fall back behind
      -- once well out one goes through with it (the other sees it and waits); half out and undecided blocks everybody
      local out = pass.standing and abs(st.y) > 0.3 * abs(pass.y)
      if not pass.free and not out and (pass.standing or sideFree(-st.y1, now)) and t.s - t.halfS > st.s + me.len * 0.5 + 0.5 then
        moveTo(0, max(8, me.v * 1.6)) st.pass = nil st.noPass = now + 3 log_('pass aborted')
      end
    elseif t and t.s and not behind and not pass.standing and not track.segs[track.at].oneWay then
      -- beside him and somebody turns up: foot down or on the brake, whichever gets us out of there sooner; no dithering
      local go, rel = passTime(t)
      if oncomingFree(pass.y, me.v * go, go) then pass.press, pass.giveUp = nil, nil
      elseif not pass.press and not pass.giveUp then
        local back = max(0, nose - t.s + t.halfS + 2) + max(0, rel) ^ 2 / 11
        local retreat = max(0, rel) / 5.5 + sqrt(2 * back / 5.5)
        if go < retreat + 0.3 then pass.press = now log_('overtaking: foot down') else pass.giveUp = now log_('overtaking: falling back') end
      end
    end
    return
  end
  if not leader or now < (st.noPass or 0) or M.person.overtakes <= 0 or leader.siren and leader.speed > 2 then return end
  local t = leader
  local gap = t.s - t.halfS - st.s - me.len * 0.5
  local g = track.segs[track.at]
  local limit = g.limit * M.person.pace
  local standing = t.speed < 0.6
  if standing then
    -- queueing at a junction, or really out of order?
    local queue, held, junction = false, false, false
    local patience = 1.6
    for _, r in ipairs(st.rules) do
      local d = r.s - t.s - t.halfS
      if d > -12 and d < 60 then -- whatever its colour now: people take a moment to move off, or wait to turn
        if r.kind == 'light' then
          -- he waits for the light, and so do we. Only once it has long been green and he still stands there is he out of order
          queue = true
          local L = st.lights[r.id]
          if (r.action ~= 0 or not L or L.action ~= 0 or now - L.since < 9) and not (t.hazard and d > 12) then held = true end
          -- further back he is most likely the end of a queue of which we do not see the head
          patience = max(patience, d > 10 and 75 or 9)
        elseif r.kind == 'stop' or r.kind == 'yield' or r.kind == 'right' then
          if justStands(t, r) then junction = true patience = max(patience, 8) else patience = max(patience, d > 10 and 60 or 25) queue = true end
        elseif d < 20 then junction = true patience = max(patience, (t.signal or 0) ~= 0 and 20 or 5) end
      end
    end
    for id, o in pairs(st.scene) do if o ~= t and o.along > 0.5 and o.s > t.s and o.s - t.s < 16 + (junction and 16 or 0) and abs(o.y - t.y) < 2.2 and o.speed < 1 and not o.hazard then queue, patience = true, 120 end end
    -- nothing can be seen past a tall one: what he waits for may well stand in front of him
    if t.droveUp and t.height > 1.75 and not t.hazard then patience = max(patience, 12) end
    -- we saw it drive up and stop: it has a reason. Waiting to get round something itself, or letting somebody through
    if t.droveUp and t.along > 0 then
      if (t.signal or 0) ~= 0 then queue, patience = true, max(patience, 60) end
      for id, o in pairs(st.scene) do if o ~= t and o.speed < 1 and o.s > t.s - 5 and o.s - t.s < 50 and abs(o.y - t.y) >= 1.6 and abs(o.y - t.y) < 6 then queue, patience = true, max(patience, 45) end end
    end
    if held then st.noGo = 'light' return end
    -- in a queue our own wait counts, not his: he may have stood there long before we came
    local since = now - max(t.stoppedSince or now, queue and not t.hazard and (st.stoodSince or now) or 0)
    if since < (t.hazard and 0.4 or queue and max(25, patience) or patience) then return end
    st.passWhy = string.format('stood %.1f, patience %.1f queue %s hazard %s drove %s gap %.1f rules', since, patience, tostring(queue), tostring(t.hazard), tostring(t.droveUp), gap)
    for _, r in ipairs(st.rules) do st.passWhy = st.passWhy .. string.format(' %s%s@%.0f', r.kind, r.action or '', r.s - st.s) end
    if gap > 14 + me.v * 4 then return end
  else
    if t.speed > limit * 0.78 or gap > 12 + me.v * 2.2 or t.vs < 0 or t.accel < -0.8 or not g.info or not g.info.p and not g.oneWay then return end
    st.behindSince = st.behindId == t.id and st.behindSince or now
    st.behindId = t.id
    st.farLook = now -- slow as we are behind him, it is the road for the overtaking that has to be overlooked
    if now - st.behindSince < (t.speed < 6 and 6 or 1.6) then return end
    -- something stands on the road ahead, whichever side: that is why he is slow
    if #g.own == 1 then for id, o in pairs(st.scene) do if o ~= t and o.speed < 1.5 and o.s > st.s and o.s < t.s + 110 and abs(o.y) < 6 then return end end end
  end
  -- which side, and how far over
  local i = track.index(clamp(t.s, 0, track.length - 1))
  local options = {}
  if standing then
    if now < (st.nextTry or 0) then return end
    st.nextTry = now + (me.v < 0.5 and 0.35 or 0.1)
    local way = findWay(t)
    if way then options[1] = way
    elseif me.v < 0.5 and gap < 9 then backUp(t, now) return
    else return end
  else
    local y = t.y + me.w * 0.5 + t.halfY + 1
    if y + me.w * 0.5 < track.left[i] then options[1] = {y = y, dir = 1} end
  end
  for _, way in ipairs(options) do
    local y = way.y
    local vPass = standing and way.cap or min(limit * 1.12, t.speed + 9)
    local need = gap + t.halfS * 2 + me.len + (standing and max(9, vPass * 1.6) or 8 + t.speed * 0.7)
    local T
    if standing then T = way.T + 1.2
    else
      local rel, acc = max(0, me.v - t.speed), M.person.accel * 0.8
      local top = max(1.5, vPass - t.speed)
      local tUp = max(0, (top - rel) / acc)
      local dUp = (rel + top) * 0.5 * tUp
      T = dUp > need and (-rel + sqrt(rel * rel + 2 * acc * need)) / acc or tUp + (need - dUp) / top
    end
    local length = standing and need or need + t.speed * T
    local crosses = y > track.left[i] - (track.left[i] + track.right[i]) * 0.5 - me.w * 0.5 + 0.2 and not g.oneWay
    local ok = true
    if crosses then
      ok = oncomingFree(y, length, T, standing and st.stoodSince and now - st.stoodSince)
      if not ok and standing then st.asking = now end -- indicator on: may I?
      st.noGo = ok and 'nothing' or string.format('%.0f oncoming %s, len %.0f T %.1f waited %.0f', now, st.first or '', length, T, st.stoodSince and now - st.stoodSince or 0)
      if ok then
        local theirs = standing and min(limit, 16) or limit
        local far = sight(min(track.length - st.s, length + theirs * T))
        -- in a bend one never sees far enough: after a wait, edge out all the same, ready to stop
        local press = standing and st.stoodSince and clamp((now - st.stoodSince - 2.5) / 6, 0, 1) or 0
        local dare = standing and st.stoodSince and clamp((now - st.stoodSince - 8) / 8, 0, 1) or 0 -- and nobody waits there for ever
        ok = far >= (standing and min(length + theirs * T * 0.7, length + 45 - 32 * press - 20 * dare) or length + theirs * T * 0.9)
        if ok and standing and far < length + 13 then way.cap = min(way.cap or 99, 5) end
        if not ok then st.noGo = string.format('sight %.0f len %.0f T %.1f', far, length, T) end
      end
      if ok and not standing then
        for k = track.index(st.s), track.index(min(track.length, st.s + length)) do
          local q = track.segs[track.seg[k]]
          if not (q.info and q.info.p) or abs(track.k[k]) > 0.012 then ok = false break end
        end
      end
    end
    -- never past somebody who may turn off, over the line or not: junctions, or his indicator on that side
    if ok and not standing and #g.own == 1 then
      for _, r in ipairs(st.rules) do if r.nodeS > st.s - 8 and r.nodeS < st.s + length + 25 and (r.kind ~= 'priority' or realCrossing(r.node)) then ok = false end end
      if (t.signal or 0) ~= 0 then ok = false end
    end
    -- nobody beside us or coming up from behind there; and where that strip is a lane of our own, changing lane does it
    if ok and not sideFree(y - st.y1, now) then ok = false st.noGo = 'side' eyes.checkMirrors(1) end
    if ok and not standing and not crosses and #g.own > 1 then ok = false end
    -- the strip itself must be clear of walls and posts, all the way
    if ok and solid(y, st.s + me.len * 0.5 + 2, st.s + min(length, 90)) then ok = false st.noGo = 'solid' end
    if ok then
      eyes.checkMirrors(1)
      st.pass = {id = t.id, y = y, v = vPass, since = now, free = true, standing = standing, waited = standing and st.stoodSince and now - st.stoodSince or 0}
      if standing then setWay(me.v < 0.5 and st.y or nil, y, way.length) else moveTo(y, max(16, me.v * 2.8)) end
      log_((standing and string.format('around (room %.1f over %.0f m) ', way.near, way.length) or 'overtake ') .. t.id)
      -- the bench wants to know when somebody goes round a car near a junction
      if M.recording then
        obj:queueGameEngineLua(string.format('bngai_main.passes = bngai_main.passes or {} table.insert(bngai_main.passes, %q)', string.format('%d round %d at %.0f,%.0f y %.1f %s: %s', objectId, t.id, me.pos.x, me.pos.y, y, standing and 'standing' or 'moving', standing and st.passWhy or string.format('%.0f km/h limit %.0f', t.speed * 3.6, limit * 3.6))))
      end
      return
    end
  end
end

------------------------------------------------------------------ the decision, ten times a second
local function plan(now)
  local p = M.person
  st.rules = readRules()
  st.scene = {}
  for id, t in pairs(eyes.tracks) do if t.known then place(t) if t.level and not t.beyond then st.scene[id] = t end end end
  speedLine()
  arrival(me.v, st.s)

  local a, why = p.accel, 'free'
  local function limitTo(value, reason) if value < a then a, why = value, reason end end

  -- the line itself: limits and bends
  local i = track.index(st.s + me.v * 0.35)
  local vNow = allowed[i] or 5
  if st.pass then
    vNow = min(max(vNow, 0), st.pass.v)
    if st.pass.press then vNow = max(vNow, min(track.segs[track.at].limit * 1.4, st.pass.v + 5)) end
    if st.pass.giveUp then limitTo(-5.5, 'overtaking: falling back') end
  end
  -- room for the sideways move itself
  if st.yDone < 1 then
    local move = abs(st.y1 - st.y0)
    if move > 0.6 then vNow = min(vNow, sqrt(p.lateral * (1.5 - 0.45 * (try.car.heavy or 0)) * st.yLen ^ 2 / (5.8 * move))) end
  end
  -- somebody pushes us from behind: braking now would only turn the car round. Feet off, wheel straight; slow down once he lets go.
  for _, id in ipairs(mapmgr.objectCollisionIds or {}) do -- felt, whether he was seen coming or not
    local o = mapmgr.getObjects()[id]
    if o and me.v > 3 then
      local mid = eyes.middle[id] or o.pos
      local rx, ry = mid.x - me.pos.x, mid.y - me.pos.y
      if rx * me.dir.x + ry * me.dir.y < -me.len * 0.4 and o.vel:dot(me.dir) > me.v * 0.8 then
        if not st.pushedAt or now - st.pushedAt > 2 then log_('pushed by ' .. id) st.pushedSince = now end
        st.pushedAt = now
      end
    end
  end
  local pushed = st.pushedAt and now - st.pushedAt < 0.7
  st.pushed = pushed
  local tooFast = pushed and me.v - vNow < 14 and -0.2 or st.pushedAt and now - st.pushedAt < 5 and -2.5 or -4.5
  -- and with a free straight road ahead, away from him rather than along with him
  local g_ = track.segs[track.at]
  local flee = st.pushedAt and now - st.pushedAt < 3 and me.v > 8 and me.v < g_.limit * 1.35 and (allowed[track.index(min(track.length, st.s + me.v * 3))] or 0) > g_.limit * p.pace * 0.9
  if flee then limitTo(2.2, 'getting away')
  elseif me.v > vNow then limitTo(max(-(me.v - vNow) * (track.laid[i] and 1.6 or 0.9), tooFast), 'speed') else limitTo((vNow - me.v) * 0.9, 'speed') end

  -- the car in front
  local leader, gapLead
  for id, t in pairs(st.scene) do
    if t.s > st.s and not (st.pass and st.pass.id == id) then
      local ahead = t.s - st.s
      local soon = t.along > 0.3 and clamp(t.y + clamp(t.vy, -1.5, 1.5) * 0.8, min(t.y, 0), max(t.y, 0)) or t.y
      local y = plannedY(ahead)
      local wide = me.w * 0.5 + t.halfY + (abs(t.along) > 0.8 and 0.2 or 0.4)
      local yNose = plannedY(max(0, ahead - t.halfS - me.len * 0.5)) -- where we are when our nose reaches its tail
      -- something standing right ahead of where we are now counts too, whatever we plan to do
      local now_ = t.speed < 1 and ahead - t.halfS - me.len * 0.5 < me.v * 0.9 and abs(t.y - st.y) < me.w * 0.5 + t.halfY - 0.1 and me.v > 3
      if (now_ or abs(t.y - y) < wide or abs(t.y - yNose) < wide - 0.1 or abs(soon - y) < wide - 0.3) and (t.along > 0.3 or t.speed < 1) then
        local gap = ahead - t.halfS - me.len * 0.5
        if not gapLead or gap < gapLead then leader, gapLead = t, gap end
      end
    end
  end
  -- going past a row when one of them pulls out: he was there first
  if st.pass or st.y1 > 1 then
    for id, t in pairs(st.scene) do
      local gap = t.s - t.halfS - st.s - me.len * 0.5
      if t.along > 0.5 and gap > -1 and gap < 5 + me.v * 2 and t.speed > 0.25 and t.speed < me.v and (t.signal or 0) < -0.3 and t.y < plannedY(0) and plannedY(0) - t.y < me.w * 0.5 + t.halfY + 1.6 then
        limitTo(follow(max(0.5, gap), max(0, t.vs), 2), 'letting out ' .. id)
      end
    end
  end
  st.nose = nil
  if leader then
    local standing = leader.speed < 0.6 and leader.along > -2
    if standing and me.v < 0.3 and leader.along < 0.3 and now - (leader.stoppedSince or now) > 1 and gapLead < 6 then st.nose = leader.id end -- nose to nose: waiting does not help, both would wait for ever
    local spare = 2.2
    if standing and now - (leader.stoppedSince or now) > (leader.hazard and 0.2 or 1) and not st.pass then
      -- a queue, or something broken down? Behind the latter one stays far enough back to steer round it, a lorry further than a car
      local near_ = leader.droveUp and (leader.signal or 0) ~= 0
      for _, r in ipairs(st.rules) do if r.kind ~= 'priority' and r.kind ~= 'inside' and r.s > leader.s - 5 and r.s < leader.s + 60 and (r.kind == 'light' or not justStands(leader, r)) then near_ = true end end
      spare = near_ and 2.8 or 5 + (try.car.wb - 2.75) * 1.4
    end
    -- he is pulling out round something: he may need room to back up
    if leader.along > 0.5 and leader.speed < 2 and (leader.signal or 0) < -0.3 and not st.pass and #track.segs[track.at].own == 1 then spare = max(spare, 7) end
    local keep = follow(gapLead, max(0, leader.vs), spare)
    if standing and spare > 2.8 and not st.pass then keep = min(keep, max(-3.5, stopAt(gapLead - spare))) end -- and really stop there, not only aim for it
    -- between two cars that both drive as fast as we do or faster (just merged, say): share the room. Falling back to a full
    -- distance at once would only put the one behind on our bumper: go with the flow and let the gap open bit by bit
    if keep < 0 and me.v > 8 and leader.along > 0.5 and leader.vs > me.v - 0.3 and leader.accel > -1 and gapLead > 4 + me.v * 0.3 then
      local merging = st.rules[1] and st.rules[1].kind == 'yield' and abs(st.rules[1].turn) < 0.5
      local rear = 99
      for _, o in pairs(eyes.tracks) do
        if o.known and o.s and o ~= leader and o.along > 0.5 and o.s < st.s and o.vs > me.v - 1 and abs(o.y - st.y) < (merging and 7 or 2.6) then rear = min(rear, st.s - o.s - o.halfS - me.len * 0.5) end
      end
      if rear < me.v * 1.2 then keep = max(keep, min(1, (leader.vs - clamp((rear - gapLead) * 0.1, 0, 1) - me.v) * 0.8)) end
    end
    limitTo(keep, 'behind ' .. leader.id)
    -- he is wedged in, indicator on, and we stand on his bumper: make room for him to back up
    if leader.along > 0.5 and leader.speed < 0.3 and (leader.signal or 0) < -0.3 and me.v < 0.3 and gapLead < 3 and not st.pass and not st.reverse
      and st.stoodSince and now - st.stoodSince > 4 and now - (st.roomAt or -99) > 12 then
      local free = true
      for _, o in pairs(eyes.tracks) do if o.known and o.s and o.s < st.s and st.s - o.s - o.halfS < me.len * 0.5 + 3 and abs(o.y - st.y) < 2.2 then free = false end end
      eyes.checkMirrors(1)
      if free then
        st.roomAt, st.reverse, st.reverseFrom, st.reverseGap, st.backing = now, 5, leader.id, gapLead + 3, nil
        log_('making room for ' .. leader.id)
      else st.asking = now end -- whoever is behind us sees it and does the same
    end
  end
  -- somebody at the end of a dead end has to turn round there: leave him the room, as long as he is not simply parked
  if track.closed and not track.segs[#track.segs].oneWay and not st.turn then
    for id, t in pairs(st.scene) do
      if t.s > st.s + 2 and track.length - t.s < 14 and abs(t.y) < 7 and t.speed < 4 and now - (t.stoppedSince or now) < 40 then
        limitTo(stopAt(max(0.3, track.length - st.s - me.len * 0.5 - 15)), 'room to turn for ' .. id)
      end
    end
  end
  -- a car out of control: where it comes to rest is anybody's guess, so be able to stop short of that place
  for id, t in pairs(st.scene) do
    local gap = t.s - t.halfS - st.s - me.len * 0.5
    local k = track.index(clamp(t.s, 0, track.length - 1))
    -- anywhere on our road, or just beside it: what bounces off the wall there comes back
    if t.wild and t.y < track.left[k] + 3.5 and t.y > -track.right[k] - 3.5 then
      if gap > -1 then st.wildSeen = now end
      if me.v < 1.5 and gap > -t.length - me.len and gap < 12 then limitTo(-1.5, 'waiting until ' .. id .. ' stands still') end
      if gap > -1 and st.steady ~= id then limitTo(stopAt(max(0.5, gap - 4 + clamp(t.vs * abs(t.vs) / 12, -40, 30))), 'out of control ' .. id) end -- it still slides on, towards us or away
    end
  end
  if st.pass then -- keep off the bumper until we are beside it
    local t = eyes.knows(st.pass.id)
    if t and t.s then
      local gap = t.s - st.s - t.halfS - me.len * 0.5
      if st.pass.standing then
        if st.pass.tight and gap > -1 then limitTo(follow(max(0.4, gap), 0, 1), 'pass: does not fit yet') end
      elseif gap > -1 and abs(plannedY(0) - t.y) - me.w * 0.5 - t.halfY < 0.3 then
        -- far enough aside by the time we get there? the car lags behind the plan: count what it really still lacks
        local then_ = abs(plannedY(max(0, gap)) - t.y) - me.w * 0.5 - t.halfY - max(0, abs(plannedY(0) - t.y) - abs(st.y - t.y))
        if then_ < 0.25 then limitTo(follow(max(0.5, gap), max(0, t.vs), 1), 'pass: not aside yet') end
      end
    end
  end

  -- somebody opposite has been waiting behind an obstacle, indicator on, and nobody stops for him: let him through
  if st.letting then
    local t, block = st.scene[st.letting.id], st.scene[st.letting.block]
    local d = block and block.s - block.halfS - 26 - st.s - me.len * 0.5 -- measured afresh: distances along the line shift as it is rebuilt
    if not t or not d or d < -4 or t.s < st.s + 3 or now > st.letting.till or t.along > -0.5 then st.letting, st.letSince = nil, now
    else
      limitTo(stopAt(d), 'letting through ' .. st.letting.id)
      if me.v < 0.5 and not st.letting.stood then st.letting.stood = now st.letting.till = now + 9 end
      -- not off again into the face of somebody still coming through
      if st.letting.stood and now - st.letting.stood < 25 then
        for _, o in pairs(st.scene) do if o.along < -0.5 and o.speed > 0.6 and abs(o.y) < 2.2 and o.s > st.s and o.s < block.s + 12 then st.letting.till = max(st.letting.till, now + 1.5) end end
      end
    end
  elseif now - (st.letSince or -99) > 25 and not st.pass and not (leader and leader.speed < 0.6 and leader.s < st.s + 60) and #track.segs[track.at].own == 1 and not track.segs[track.at].oneWay then
    -- those standing on the other side, nearest first: the obstacle, then the first one waiting behind it
    local block, first, firstId, blockId
    for id, o in pairs(st.scene) do
      if o.along < -0.3 and o.speed < 0.5 and o.s > st.s and o.y > 1 and o.y < 6 then
        if not block or o.s < block.s then first, firstId, block, blockId = block, blockId, o, id
        elseif not first or o.s < first.s then first, firstId = o, id end
      end
    end
    if first and not block.droveUp and first.s - block.s < 18 and now - (first.stoppedSince or now) > 0.8 then
      -- not a queue at a junction
      local junction = false
      for _, q in ipairs(st.rules) do if q.nodeS > st.s - 5 and q.nodeS < block.s and q.nodeS > block.s - 45 and (q.kind ~= 'priority' or realCrossing(q.node)) then junction = true end end
      -- far enough for him to come past the obstacle and back to his side
      local d = block.s - block.halfS - 26 - st.s - me.len * 0.5
      if not junction and d > 2 and me.v * me.v / (2 * d) < 2.7 and d < 140 then
        st.courtesy = st.courtesy or {}
        -- the longer he has been standing there, the more people take pity
        local long = now - first.stoppedSince > 14
        local key = long and firstId .. 'long' or firstId
        if st.courtesy[key] == nil then st.courtesy[key] = math.random() < M.person.courtesy + (long and 0.35 or 0) end
        if st.courtesy[key] then st.letting = {id = firstId, block = blockId, till = now + 15} log_('letting through ' .. firstId) end
      end
    end
  end

  -- someone coming towards us where we drive: which way out, left or right, and how early
  local threat, threatT, threatS = nil, 99, 0
  local road = track.segs[track.at]
  local lanes = road.oneWay or #road.own > 1
  for id, t in pairs(st.scene) do
    if t.along < -0.5 and t.speed > 1 and t.s + t.halfS > st.s - me.len * 0.5 then
      local ahead, closing = max(0, t.s - st.s), max(1, me.v - t.vs)
      local T = max(0, (ahead - t.halfS - me.len * 0.5) / closing)
      -- a car still inside or beyond a junction with a light or a sign is only crossing our view, not our lane
      local beyond = false
      for _, r in ipairs(st.rules) do if (r.kind == 'light' or r.kind == 'stop' or r.kind == 'yield') and r.s > st.s and t.s > r.s - 2 then beyond = true end end
      -- unless he comes straight at us, fast, in our own lane: that is nobody turning off
      local straight = abs(t.y) < 1.2 and t.along < -0.96 and t.speed > 7
      t.oddSince = straight and (t.oddSince or eyes.time()) or nil
      if straight and eyes.time() - t.oddSince > 0.25 then beyond = false end
      -- overtaking somebody: back in our lane before he is here, or already on the way back behind the other
      local passing = st.pass and not st.pass.standing and eyes.knows(st.pass.id)
      if passing and passing.s and T > ((st.pass.press or st.pass.giveUp) and 2 or passTime(passing) + 1.4) then beyond = true end
      if T < (lanes and 11 or 7) and not beyond then
        local here = ahead * me.v / closing
        local y = t.y + clamp(t.vy, -1.2, 1.2) * min(T, 1)
        local need = me.w * 0.5 + t.halfY + (lanes and 0.9 or 0.45)
        -- in the way of what we plan, or of our own lane while we are aside for him
        if abs(y - plannedY(here)) < need or st.hugging and abs(y) < need + 0.4 then
          if T < threatT then threat, threatT, threatS = t, T, here end
        end
      end
    end
  end
  if threat then
    local t, T = threat, threatT
    local i = track.index(clamp(st.s + threatS, 0, track.length - 1))
    local inOurs = abs(t.y) < 1.5
    -- how far each side can really be used: the road, a bit of verge when slow or when it is that or a crash; never up to a wall
    local spareSide = 0.4 + 0.3 * try.car.heavy
    if now >= (st.sidesAt or 0) then
      st.sidesAt = now + 0.2
      local low = me.pos + vec3(0, 0, -0.15)
      for side = -1, 1, 2 do
        local free = 99
        for _, f in ipairs({0, 0.4, 1, 2.5}) do -- beside us and ahead
          local d = (vec3(-me.dir.y, me.dir.x, 0) * side + me.dir * f):normalized()
          local reach = 11 * sqrt(1 + f * f)
          local r = obj:castRayStatic(low, d, reach)
          if r < reach then free = min(free, r / sqrt(1 + f * f)) end
        end
        st[side < 0 and 'wallR' or 'wallL'] = free < 99 and st.y * side + free - me.w * 0.5 - spareSide or 99 -- as a sideways place
      end
    end
    local verge = clamp(2 - max(0, me.v - 8) * 0.2, T < 1.8 and 1 or 0.2, 2) * (1 - 0.5 * try.car.heavy)
    local most = {[-1] = min(track.right[i] - me.w * 0.5 + verge, st.wallR or 99), [1] = min(track.left[i] - me.w * 0.5 + (lanes and verge or 0), st.wallL or 99)}
    -- beside the road there are posts and low walls that a few rays miss: sweep the strip we would use
    if now >= (st.vergeAt or 0) then
      st.vergeAt = now + 0.3
      local to = st.s + me.len * 0.5 + clamp(threatS - st.s, 12, 45) + 6
      for side = -1, 1, 2 do
        local edge = (side < 0 and track.right or track.left)[i]
        st[side < 0 and 'vergeR' or 'vergeL'] = clearTo(side, max(0.3, edge - 0.5), edge + 2.1, st.s + me.len * 0.5, to) - 0.25 - me.w * 0.5
      end
    end
    most[-1], most[1] = min(most[-1], st.vergeR), min(most[1], st.vergeL)
    -- the places one could be in when he comes by
    local places = {[1] = st.y1}
    local wide = me.w * 0.5 + t.halfY
    for side = -1, 1, 2 do
      for _, room in ipairs({1.6, 1.0, 0.55}) do
        local y = t.y + side * (wide + room)
        if y * side > most[side] then y = most[side] * side end
        -- even when it does not get us clear: half a car's width aside turns a head-on crash into a scrape
        if (y - t.y) * side > (T < 2.5 and 0.2 or wide * 0.75) and abs(y - t.y) > abs(st.y1 - t.y) + 0.2 or (y - t.y) * side > wide * 0.75 then places[#places + 1] = y end
      end
      if T < 2.6 then -- too late for all of it: begin at once, every bit aside counts and the rest may follow
        for _, part in ipairs({0.8, 0.55}) do
          local y = t.y + side * wide * part
          if y * side < most[side] then places[#places + 1] = y end
        end
      end
      if lanes then
        local y = side * track.laneWidth(road)
        for k = 1, 2 do if y * side * k < most[side] and abs(y * k - t.y) > wide + 0.5 then places[#places + 1] = y * k end end
      end
    end
    if lanes and abs(t.y) > wide + 0.7 then places[#places + 1] = 0 end
    -- seen late: as far to either side as this car can get in the time there is, without tipping over
    if T > 0.6 and T < 2.6 then
      local reachable = (try.car.heavy > 0.5 and 5 or 6.3) * (0.92 * T) ^ 2 / 5.8
      for side = -1, 1, 2 do
        local y = plannedY(0) + side * reachable
        if y * side > 0.5 and y * side < most[side] - 0.25 and abs(y - t.y) > 0.6 then places[#places + 1] = y end
      end
    end
    local things = near(-me.len - 20, 1e4, function(o) return abs(o.s - st.s) < max(60, me.v * 3) or o.along < -0.3 end)
    for k = #things, 1, -1 do -- whoever drives in front of us is busy with the same danger: keeping our distance is the pedals' work
      local o = things[k]
      if o.along > 0.5 and abs(o.s - st.s) > o.halfS + me.len * 0.5 - 0.5 and o ~= t then table.remove(things, k) end -- nor whoever follows us
    end
    local d, a_ = try.slope(st.way, st.yGone)
    local from = plannedY(0)
    local hardest = try.car.heavy > 0.5 and (T < 2.5 and 2.6 or 1.4) or (T < 2.5 and 5.5 or 2.4)
    local best, bestCost, bestLen, bestNear
    local tried = M.recording and {} or nil
    if now >= (st.dodgeAt or 0) then
      st.dodgeAt = now + (T < 2.5 and 0.1 or 0.25)
      for n, y in ipairs(places) do
        local rolling = max(me.v, 5) -- a car that has stopped cannot get out of the way any more: count on rolling
        for _, tau in ipairs(n == 1 and {0} or {4.2, 3, 2.1, 1.5, 1.05, T > 1.2 and T < 4.4 and T * 0.92 or nil}) do -- the last one: all the time there is
          local length = max(7, rolling * tau)
          local dy = abs(y - from)
          local harsh = n == 1 and 0 or 5.8 * dy * rolling * rolling / (length * length)
          -- done before he is here, unless there is no time for that at all
          -- comfort is a matter of cost; only what would tip the car over or make it slide is out of the question
          if n == 1 or (harsh < (try.car.heavy > 0.5 and (T < 2.4 and 5.2 or T < 3 and 4.2 or 3.4) or 6.5) or rolling < 7) and (tau < T * 0.95 or tau < 1.1) then
            local way, x = st.way, st.yGone
            if n > 1 then way, x = try.curve(trialWay, from, d, a_, y, length), 0 end
            trial.s, trial.x, trial.to, trial.cap, trial.things, trial.back, trial.quick, trial.wheels, trial.k = st.s, x, min(rolling * (T + 1.2) + 5, 230), rolling, things, nil, tau < 2 and n > 1, nil, nil
            trial.brake, trial.floor = T < 3 and me.v > 6 and 2.5 or nil, 5
            local r = try.try(me, way, trial)
            trial.brake, trial.floor = nil, nil
            local over = max(0, r.right - 0.05) + max(0, r.left - 0.05) * 1.3
            local cost = (r.near < 0.2 and 40 + 30 * (0.2 - max(-1, r.near)) + 12 * r.deep or max(0, (lanes and 1.4 or 0.9) - r.near) * 6)
              + over * 6 + (harsh / hardest) ^ 2 * 2 + abs(y) * 0.35
            -- on a road with traffic both ways the left side is his to come back to: only when he leaves it wide open, or nothing else is left
            if t.siren and not lanes and y > t.y then cost = cost + 30 end -- everybody keeps right for a siren, and he counts on it
            if not lanes and y > t.y and y > 0.5 then
              local firm = abs(t.vy) < 0.5 and T < 4 -- he stays where he is, with little time left: not a mere cut of the bend
              cost = cost + (t.y < -1.2 and 3 or firm and 6 or 14)
            end
            if n > 1 and T < 2 and st.hugging and abs(y - t.y) < abs(st.y1 - t.y) - 0.3 then cost = cost + 8 end -- no second thoughts now
            if n > 1 then
              -- the other side after all? Once well on the way, only when this side means a crash
              local begun = T < 3 and abs(from) > 0.4 and from * st.y1 > 0
              cost = cost + (st.hugging and (y > t.y) ~= (st.y1 > t.y) and (begun and 30 or 9) or 1.2)
              if T > 2 and lanes and dy > 1.2 and not sideFree(y - st.y1, now) then cost = cost + 25 end
            end
            if not bestCost or cost < bestCost then best, bestCost, bestLen, bestNear = y, cost, n > 1 and length or nil, r.near end
            if tried then tried[#tried + 1] = string.format('%.1f/%.0f n%.1f d%.1f(%s) o%.1f,%.1f h%.1f =%.0f', y, length, r.near, r.deep, r.who and tostring(r.who.id) or '-', r.right, r.left, harsh / hardest, cost) end
          end
        end
      end
      st.dodgeNear = bestNear
      -- a car that has nearly stopped no longer moves aside: when standing on the brakes would spoil the way out, steer first and brake gently
      st.steady = nil
      if T < 3 and me.v > 6 and (bestLen or st.hugging) and bestNear > -0.1 then
        local way, x = st.way, st.yGone
        if bestLen then way, x = try.curve(trialWay, from, d, a_, best, bestLen), 0 end
        trial.s, trial.x, trial.to, trial.cap, trial.things, trial.back, trial.quick, trial.wheels, trial.k = st.s, x, min(me.v * (T + 1.2) + 5, 230), me.v, things, nil, true, nil, nil
        trial.brake, trial.floor = 7, 2
        if try.try(me, way, trial).near < min(0.5, bestNear + (try.car.heavy > 0.5 and 0.3 or -0.05)) then st.steady = t.id end
        trial.brake, trial.floor = nil, nil
      end
      local flips = tried and bestLen and st.hugging and (best > t.y) ~= (st.y1 > t.y)
      if tried and bestNear and (bestNear < 0.2 and now > (st.triedAt or 0) or flips) then
        st.triedAt = now + 1
        log_(string.format((flips and 'FLIP' or 'TIGHT') .. ' T %.1f v %.0f he y %.1f vy %.1f mine %.1f most -%.1f +%.1f wall %.1f %.1f: %s', T, me.v * 3.6, t.y, t.vy, from, most[-1], most[1], st.wallR or 0, st.wallL or 0, table.concat(tried, '; ')))
      end
      -- somebody drives beside us on the side we want to go: squeeze up to him, not into him, until one of us is ahead
      st.beside, st.besideAt = nil, now
      local aim = bestLen and best or st.y1
      for _, o in pairs(st.scene) do
        if o.along > 0.5 and o ~= t and abs(o.s - st.s) < o.halfS + me.len * 0.5 + 1 and (o.y - from) * sign(aim - t.y) > 0.8 and abs(o.y - from) < 6 then
          local side = sign(o.y - from)
          local edge = o.y - side * (me.w * 0.5 + o.halfY + 0.35)
          if (aim - edge) * side > 0 then
            st.beside = st.s > o.s + 0.4 and 'ahead' or 'behind'
            aim = (edge - from) * side > 0 and edge or from
            best, bestLen = aim, max(bestLen or 0, 10, me.v * 1.5)
          end
        end
      end
      if bestLen and abs(best - st.y1) > 0.25 then
        -- nothing solid on the way there: otherwise less far aside
        local from_, tries = st.s + me.len * 0.5, 0
        while tries < 6 and abs(best) > 0.4 and T < 6 and solid(best, from_, from_ + min(60, max(12, me.v * T + 6))) do best, tries = best - sign(best) * 0.4, tries + 1 end
        st.hugSince = st.hugSince or now
        if now - st.hugSince >= 0.25 or T < 3 then -- a doubt has to last
          if st.pass then st.pass = nil st.noPass = now + 4 end
          setWay(nil, best, bestLen)
          st.hugging = now
          if bestLen < me.v * 2 then st.quick = now + bestLen / max(4, me.v) + 0.5 end
          log_(string.format('dodging %d to %.1f in %.0f m, T %.1f, room %.1f', t.id, best, bestLen, T, bestNear))
        end
      elseif st.hugging then st.hugging = now end
    end
    -- the pedals: early on just off the throttle; hard only when it stays tight
    local room = st.dodgeNear or 1
    if st.beside and T > 1.3 then -- the one ahead goes first and keeps his speed, the other drops in behind
      if st.beside == 'behind' then limitTo(-6.5, 'head-on, dropping in behind') end
    elseif room < 0.2 and T < 4 then -- shed speed but keep enough to steer with; stand still only when there is no way out at all
      if me.v > 6 then limitTo(st.steady and -2.5 or T < 2.5 and -7.5 or -4.5, 'head-on') elseif room < -0.3 then limitTo(-5, 'head-on, no way out') end
    elseif room < 0.6 and T < 5 and me.v > 5 then limitTo(-3, 'head-on, slowing')
    elseif T < 5 and (inOurs or not lanes) and me.v > 6 then limitTo(-min(1.5, me.v * 0.15), 'head-on, off the throttle') end
    -- mirror to mirror: the closer the two pass, the slower, down to a walk
    if room < 0.55 and T < 3.5 and me.v < 9 then
      local pace = 1.1 + 6 * max(0, room)
      if me.v > pace - 0.3 then limitTo(clamp((pace - me.v) * 1.2, -4, 0.3), 'squeezing past') end
    end
    if -st.y1 > track.right[i] - me.w * 0.5 + 0.2 and me.v > 9 then limitTo(-2.5, 'verge: slowing') end
  else
    st.hugSince, st.steady = nil, nil
    if st.hugging and now - st.hugging > 0.5 and not st.pass then
      local length = wayBack()
      if length or now - st.hugging > 6 then setWay(nil, 0, length or max(12, me.v * 3)) st.hugging = nil log_('back after the dodge') end
    end
  end
  local hug = st.hugging

  -- a siren: he gets the lane he is in; with one lane each way everybody keeps right and slows down, or stops, until he is past
  st.clearLane = nil
  local siren, sirenD
  for _, t in pairs(st.scene) do
    if t.siren and t.speed > 3 then
      local d = st.s - t.s -- > 0: he is behind us
      if t.along > 0.3 and d > -2 and d < max(45, (t.speed - me.v) * 7 + 25) or t.along < -0.3 and d < 0 and d > -100 and #road.own == 1 and not road.oneWay then
        if not siren or abs(d) < abs(sirenD) then siren, sirenD = t, d end
      end
    end
  end
  if siren and now > (st.sirenRest or 0) then
    st.sirenSince = st.sirenSince or now
    if now - st.sirenSince > 25 then st.sirenRest, st.sirenSince = now + 20, nil -- he follows us and does not want past
    elseif #road.own > 1 then
      if siren.along > 0 then st.sirenBy = now end
      if siren.along > 0 and abs(siren.y - st.y1) < 2 then st.clearLane = now end
    elseif not hug and not st.pass then
      local i = track.index(clamp(st.s + me.v, 0, track.length - 1))
      if not st.aside then log_('siren') end
      st.aside = now
      moveTo(-max(0, track.right[i] - me.w * 0.5 - 0.1), max(12, me.v * 2.2))
      local crossing = false -- not in the middle of a junction
      for _, r in ipairs(st.rules) do if r.nodeS > st.s - 9 and r.nodeS < st.s + 12 and realCrossing(r.node) then crossing = true end end
      local behind = siren.along > 0
      local goal = not behind and max(6, road.limit * 0.6) or crossing and 6 or sirenD < 35 and 0 or 5
      if me.v > goal or goal == 0 then limitTo(clamp((goal - me.v) * 0.8, -3, goal == 0 and -0.3 or 0), 'siren') end
    end
  elseif not siren then st.sirenSince = nil end
  if st.aside and now - st.aside > 1.2 then
    st.aside = nil
    if not st.pass and not hug then moveTo(0, max(10, me.v * 2.5)) end
  end

  -- off our usual line nobody promises the way is clear
  if abs(st.y1) > 0.7 and me.v > 0.5 then
    local nose = st.s + me.len * 0.5
    local d = solid(st.y1, nose, nose + max(8, me.v * me.v / 7 + 5))
    if d then
      limitTo(stopAt(d - nose - 0.8), 'solid thing ahead')
      if st.hugging then moveTo(st.y1 - sign(st.y1) * 0.5, 7) end
    end
  end

  -- too tight for the car: the wheel is right round and still it runs wide. Look where it really goes, stop short, back up a little
  st.walled = nil
  local shut = track.shut[st.near] or track.shut[min(track.n, st.near + 3)]
  local laidHere = track.laid[st.near] or track.laid[min(track.n, st.near + 3)] -- a way worked out to the hand's breadth: beside it nothing is certain
  local unseen = me.v < 6 and not (room.sure(st.near) and room.sure(min(track.n, st.near + 3))) -- driving on while still thinking about how to get through
  if me.v < 9 and (unseen or shut and not hug or not hug and abs(st.y - plannedY(0)) > 0.8 or laidHere and (abs(st.y) > 0.3 or abs(st.y1) > 0.3)) then
    local reach = me.v * me.v / 6 + me.v * 0.3 + 1.5
    local bend = me.v > 1 and clamp(-obj:getYawAngularVelocity() / me.v, -0.3, 0.3) or hands.bendOf(hands.steering or 0)
    if laidHere and not shut and abs(st.y1) < 0.3 then -- where following the line from here leads us, off it as we are
      local a = st.along or {}
      st.along = a
      a.k, a.i, a.look, a.rate = bend, max(1, track.index(max(0, st.s - try.car.rear)) - 1), max(2.5, me.v * 0.75), 0.9 * try.car.kmax / max(1, me.v)
      bend = a
    end
    local d = room.free(me, try.car, bend, reach, 1)
    if d < reach then st.walled, st.wallSeen = d, now end
    if st.walled then limitTo(stopAt(st.walled - 0.3), 'wall ahead') end
    if laidHere and now - (st.wallSeen or -9) < 1.2 then limitTo(clamp((1.3 - me.v) * 1.5, -4, 0.6), 'hardly any room') end -- a matter of a hand's breadth: at a walk
  end
  -- and past the cars that stand about: our sides and corners too, on the bend we are really driving
  if me.v < 5 and a > 0 or me.v < 5 and me.v > 0.3 then
    local reach = me.v * me.v / 6 + me.v * 0.3 + 0.8
    local others = standing(me.len * 0.5 + reach + 9, me.v < 3.5 and 2.5)
    if others then
      local bend = me.v > 1 and clamp(-obj:getYawAngularVelocity() / me.v, -0.3, 0.3) or hands.bendOf(hands.steering or 0)
      local d = room.clear(me, try.car, bend, reach, 1, others)
      if d < reach then
        local close = d < 0.8 and room.clear(me, try.car, bend, 1.6, 1, others, 0.04) or 0
        if close > d + 0.4 then limitTo(clamp((0.8 - me.v) * 1.2, -3, 0.5), 'creeping past a car') -- a hand's breadth is enough at a crawl
        else
          st.walled = min(st.walled or 99, d)
          limitTo(stopAt(d - 0.25), 'no room beside a car')
        end
      end
    end
  end

  -- our lanes get fewer ahead: look over the shoulder and close up like a zip, the one further back behind the other
  local own = track.segs[track.at]
  if own and #own.own > 1 and me.v > 1 then
    local merge
    for j = st.near, track.n do
      if track.s[j] > st.s + max(35, me.v * 5) then break end
      if #track.segs[track.seg[j]].own < #own.own then merge = track.s[j] break end
    end
    if merge then
      eyes.checkMirrors(0.3)
      for id, t in pairs(st.scene) do
        local lon, lat = t.s - st.s, abs(t.y - st.y)
        local there = lon + (t.speed - me.v) * clamp((merge - st.s) / max(3, me.v), 0, 6) -- who is ahead by how much once we get there
        if t.along > 0.7 and lat > 0.8 and lat < 5.5 and abs(there) < me.len * 0.5 + t.halfS + me.v * 0.8 and (there > 0.4 or abs(there) <= 0.4 and id < objectId) then
          limitTo(max(-2.2, follow(max(0.5, lon - me.len * 0.5 - t.halfS), t.speed, 1.5)), 'zip behind ' .. id)
        end
      end
    end
  end

  -- side by side where two lanes become one: the one further back lets the other go first
  for id, t in pairs(st.scene) do
    if t.along > 0.7 and t.speed > 0.5 and me.v > 1 then
      local lon = t.s - st.s
      -- ahead of us, moving, indicator on towards our lane: he gets the gap instead of a race
      local over = t.y - plannedY(max(0, lon))
      if t.speed > 1.5 and t.along > 0.85 and lon > (me.len + t.length) * 0.25 and lon < 25 + me.v and abs(over) > 1 and abs(over) < 5.5 and (t.signal or 0) * over > 0.3 and not st.pass then
        local gap = lon - t.halfS - me.len * 0.5
        limitTo(clamp(follow(max(gap, 1), max(0, t.vs), 1.5) * 0.7, -3, 1), 'making room for ' .. id)
      end
      -- from another road: whoever has to give way there lets the other go unless clearly ahead. Both must come to the same
      -- answer, or they brake together and stay side by side
      st.slip = st.slip or {} -- not st.beside: that is a word, for somebody coming head-on
      local b = st.slip[id]
      if abs(lon) < me.len * 0.5 + t.halfS + 8 and (not b or now - b.at > 3) then
        b = {at = now, from = 0.4}
        local ids = st.guess[id] and st.guess[id].paths[1] and st.guess[id].paths[1].ids
        local same = not ids
        for _, g in ipairs(track.segs) do if ids and g.a == ids[1] and g.b == ids[2] then same = true end end
        if not same then for _, r in ipairs(st.rules) do
          if r.nodeS > st.s - 8 and r.nodeS < st.s + 40 and abs(r.turn) < 0.6 and (r.kind == 'yield' or r.kind == 'priority') then b.from = r.kind == 'yield' and -2 or 1.8 break end
        end end
        st.slip[id] = b
      elseif b and abs(lon) < me.len * 0.5 + t.halfS + 8 then b.at = max(b.at, now - 2) end
      local from = b and b.from or 0.4
      if abs(lon) < me.len * 0.5 + t.halfS + 2.5 and (lon > from or from == 0.4 and abs(lon) <= 0.4 and id < objectId) then
        local wide = me.w * 0.5 + t.halfY
        local nowGap = abs(t.y - st.y) - wide
        local soonGap = abs(t.y + clamp(t.vy, -2, 2) * 1.3 - plannedY(me.v * 1.3)) - wide
        if min(nowGap, soonGap) < 0.35 then limitTo(nowGap < 0.2 and -4.5 or -2.5, 'letting in ' .. id) end
      end
    end
  end

  -- last resort, whoever is right: both of us as we move now, are we in the same place at the same time?
  for id, t in pairs(st.scene) do
    if t.speed > 1 and t.along < 0.75 and me.v > 1 and not (st.pass and st.pass.id == id) and (t.pos - me.pos):length() < 45 then
      local g = st.guess[id]
      for _, path in ipairs(g and g.paths or {}) do if path.p >= 0.35 then
        local hit
        local px, py = t.pos.x, t.pos.y
        local x, y, along, j, left = px, py, 0, 1, 0
        for k = 1, 9 do -- 1.8 s ahead, at its present speed along its likely way
          local go = t.speed * 0.2
          while go > 0 and path.points[j] do
            local q = path.points[j].pos
            local dx, dy = q.x - x, q.y - y
            local d = sqrt(dx * dx + dy * dy)
            if d <= go then x, y, go, j = q.x, q.y, go - d, j + 1 else x, y, go = x + dx / d * go, y + dy / d * go, 0 end
          end
          local ahead = me.v * k * 0.2
          local mx, my, _, tx, ty = track.point(min(track.length - 0.5, st.s + ahead), plannedY(ahead))
          local rx, ry = x - mx, y - my
          local lon, lat = rx * tx + ry * ty, -rx * ty + ry * tx
          local c = abs(t.dir.x * tx + t.dir.y * ty)
          local side = sqrt(max(0, 1 - c * c))
          if abs(lat) < me.w * 0.5 + (c * t.width + side * t.length) * 0.5 - 0.1 and abs(lon) < me.len * 0.5 + (c * t.length + side * t.width) * 0.5 then hit = {k * 0.2, lon} break end
        end
        if hit and hit[2] > -me.len * 0.2 and st.steady ~= t.id then limitTo(-clamp(me.v / max(0.3, hit[1] - 0.2), 3, 8.5), 'reflex') break end
      end end
    end
  end

  -- turning, the body needs more room than the lane: does it sweep over somebody who stands at the junction? The real shapes,
  -- as we go along our line; only as far as we need to stop. Whoever we already touch does not count: that is for backing up
  if not st.pass and not st.reverse and me.v > 0.2 then
    local reach = min(track.length - st.s - 0.5, me.v * me.v / 5 + me.v * 0.5 + 3)
    for id, t in pairs(st.scene) do
      local from, to = t.s - st.s - t.halfS - me.len * 0.5 - 4, min(reach, t.s - st.s + t.halfS + me.len * 0.5 + 2)
      if t.speed < 1 and to > 0 and from < reach and not (id == st.passed and now - st.passedAt < 8) and abs(t.y - plannedY(max(0, t.s - st.s))) < t.halfY + me.len * 0.5 + 1 then
        for go = max(0, floor(from * 2) * 0.5), to, 0.5 do
          local mx, my, _, tx, ty = track.point(st.s + go, plannedY(go))
          local rx, ry = t.pos.x - mx, t.pos.y - my
          local ux, uy = t.dir.x, t.dir.y
          local c, k = abs(ux * tx + uy * ty), abs(ux * ty - uy * tx)
          local l, w, tl, tw = me.len * 0.5, me.w * 0.5, t.length * 0.5, t.width * 0.5
          local apart = max(abs(rx * tx + ry * ty) - l - c * tl - k * tw, abs(-rx * ty + ry * tx) - w - k * tl - c * tw,
            abs(rx * ux + ry * uy) - tl - c * l - k * w, abs(-rx * uy + ry * ux) - tw - k * l - c * w)
          if apart < 0.1 then
            if go > 0.4 then limitTo(stopAt(max(0.1, go - 0.8)), 'no room beside ' .. id) end
            break
          end
        end
      end
    end
  end

  -- signs and lights
  -- a halt made here counts once: forgotten as soon as the junction is out of the picture
  for id in pairs(st.stops) do
    local there
    for _, r in ipairs(st.rules) do if r.id == id then there = true end end
    if not there and now - st.stops[id] > 5 then st.stops[id] = nil if st.rollsId == id then st.rolls, st.rollsId = nil, nil end end
  end
  local halt -- nearest line we must not cross now
  local govern
  for _, r in ipairs(st.rules) do
    local d = r.s - st.s - me.len * 0.5
    if d > -me.len - 9 and (not govern or r.nodeS < govern.nodeS) and r.nodeS > st.s - 2 then govern = r end
    if d > -1.5 then
      if r.kind == 'light' then
        local L = st.lights[r.id] or {}
        st.lights[r.id] = L
        if L.action ~= r.action then L.action, L.since, L.choice = r.action, now, nil end
        if r.action == 1 and not L.choice then
          local need = me.v * me.v / (2 * max(0.5, d - 0.5))
          L.choice = need > 2.6 + 1.6 * p.lateYellow and 'go' or 'stop'
        elseif r.action == 2 and not L.choice then
          local need = me.v * me.v / (2 * max(0.5, d - 0.5))
          L.choice = (need > 6 or now - L.since < 0.3 and need > 2.5 and math.random() < p.runsRed) and 'go' or 'stop'
        end
        if (r.action == 1 or r.action == 2) and L.choice == 'stop' then
          -- turning right on red after a halt, where the law allows it
          local onRed = r.action == 2 and r.turn < -0.6 and mapmgr.rules and mapmgr.rules.turnOnRed
          if onRed and st.stops[r.id] then else halt = {d = d - 0.8, why = 'light'} end
          if onRed and d < 3 and me.v < 0.4 then st.stops[r.id] = st.stops[r.id] or now end
          if halt then break end
        end
      elseif r.kind == 'stop' then
        if not st.stops[r.id] then
          local quiet = true
          for _, t in pairs(st.scene) do if t.speed > 0.5 and (t.pos - me.pos):length() < 60 then quiet = false end end
          if st.rolls == nil or st.rollsId ~= r.id then st.rolls, st.rollsId = math.random() < p.rollsStops, r.id end
          if st.rolls and quiet then
            if me.v < 2.4 and d < 4 then st.stops[r.id] = now else limitTo(d < 3 and (2 - me.v) * 1.5 or stopAt(d + 0.8), 'rolling stop') end
          else
            if d < 2.2 and me.v < 0.35 then st.stops[r.id] = now else halt = {d = d - 0.5, why = 'stop sign'} break end
          end
        elseif now - st.stops[r.id] < 0.7 and not st.rolls then halt = {d = max(d, 0.2), why = 'looking'} break end
      elseif (r.kind == 'yield' or r.kind == 'right') and d < 60 then
        -- come up slowly enough to be able to stop once the crossing road can be seen
        local calm = r.kind == 'yield' and (abs(r.turn) > 0.5 and 5 or 7) or 8.5
        local ramp = r.merge or track.segs[track.at] and track.segs[track.at].class == 'ramp'
        if not ramp and me.v > calm then
          local need = (me.v ^ 2 - calm ^ 2) / (2 * max(1, d))
          if need > p.brake * 0.6 then limitTo(-need, 'approach') end
        end
      end
    end
  end
  -- a lorry or a van drives past right in front: who follows it cannot be seen, so nobody pulls out on its heels
  if not halt and me.v < 3 then
    for _, r in ipairs(st.rules) do
      local d = r.s - st.s - me.len * 0.5
      if (r.kind == 'yield' or r.kind == 'stop' or r.kind == 'right') and d > -2.5 and d < 6 then
        for id, t in pairs(st.scene) do
          if t.visible and t.speed > 1.5 and t.height >= 1.75 and t.along < 0.8 and t.along > -0.9 and t.s > st.s and t.s - st.s < 22 then
            local n, behind = 0, t.length * 0.5
            for k = 6, 18, 6 do if eyes.hides(t, t.pos.x - t.dir.x * (behind + k), t.pos.y - t.dir.y * (behind + k)) then n = n + 1 end end
            if n >= 2 then halt = {d = max(d, 0.2), why = 'who follows ' .. id} end
          end
        end
        break
      end
    end
  end
  if halt then limitTo(stopAt(halt.d), halt.why) end
  st.halted = halt ~= nil

  -- look left and right before a junction where we have to wait for others
  if govern and (govern.kind == 'yield' or govern.kind == 'stop' or govern.kind == 'right' or govern.kind == 'inside') and govern.s - st.s < 30 then
    -- slowly and close to the line the head turns further: some roads arrive from almost behind
    local far = me.v < 6 and govern.s - st.s < 14 and math.sin(now * 1.6 + 0.8) > 0
    eyes.setGaze((math.sin(now * 3.2) > 0 and 1 or -1) * (far and 2 or 1.1))
    if far then eyes.checkMirrors(0.3) end
  else eyes.setGaze(0) end
  -- joining a road at speed: who comes from behind on it is what matters
  for _, r in ipairs(st.rules) do if (r.kind == 'yield' or r.kind == 'right' or r.kind == 'inside') and abs(r.turn) < 0.9 and r.s > st.s - 5 and r.s - st.s < max(40, me.v * ((r.merge or track.segs[track.at].class == 'ramp') and 12 or 4)) then
    eyes.checkMirrors(0.3)
    if (r.merge or track.segs[track.at].class == 'ramp') and r.kind == 'yield' then -- up the slip road: find the gap long before the end of it
      st.joinSoon = now
      if math.sin(now * 3) > 0 then eyes.lookOver(mapmgr.rules and mapmgr.rules.rightHandDrive and -1 or 1, 0.2) end
    end
  end end

  -- everyone whose way meets ours
  local list = {}
  st.joins = {}
  for id, t in pairs(st.scene) do
    if t ~= leader and not (st.pass and st.pass.id == id) and not (t.along > 0.6 and t.s < st.s - 45) and (t.pos - me.pos):length() < 30 + max(me.v, t.speed) * 6 then
      if t.along < (abs(t.vy or 0) > 1.5 and t.vy * t.y < 0 and -0.92 or -0.8) and abs(t.y) > me.w * 0.5 + t.halfY + 0.3 and (not govern or abs(govern.turn) < 0.4 and govern.left < 0.5) and abs(t.signal or 0) < 0.5 then -- oncoming on its own side
      else meetings(t, now, list) end
    end
  end
  st.notes = M.recording and {} or nil
  for _, m in ipairs(list) do
    local t = m.track
    local rule
    for _, r in ipairs(st.rules) do if r.nodeS > st.s - 4 and m.s2 > r.s - 2 and m.s1 < r.nodeS + 22 then rule = r end if rule then break end end
    local before = m.s1 - st.s - me.len * 0.5
    if st.notes then st.notes[#st.notes + 1] = string.format('[%s p%.1f %s before %.0f t %.1f-%.1f me %.1f-%.1f rule %s yield %s]', m.id, m.p, m.along and 'along' or m.headOn and 'headon' or 'cross', before, m.t1, m.t2, timeAt(max(st.s, m.s1 - me.len * 0.5)), timeAt(min(track.length, m.s2 + me.len * 0.5)), rule and rule.kind .. string.format('%.1f', rule.turn) or '-', tostring(mustYield(rule, m, now))) end
    if m.along then
      -- it will drive in front of us in our direction: decide who goes first, then treat it as the car in front
      -- whoever is behind us in our lane has to watch us; but one we were letting in a moment ago only looks like that while it moves over
      st.letIn = st.letIn or {}
      local promised = now - (st.letIn[m.id] or -9) < 1.5 and t.speed > me.v - 1
      if t.s > st.s - 45 and (promised or not (abs(t.y - plannedY(0)) < 1.5 and t.s < st.s)) then
        local mine, its = timeAt(m.sAt), m.t1
        -- somebody comes up the slip road beside us: worth moving over a lane for (see considerLanes)
        if m.sAt > st.s + 8 and me.v > 12 and t.y < -1.8 and abs(its - mine) < 3.5 and not mustYield(rule, m, now) then st.entering = {id = m.id, at = now} end
        local wait, margin = mustYield(rule, m, now), -0.5
        if wait then -- in front of somebody faster it takes more: he should not have to brake hard for us
          local mineV = min(max(allowed[track.index(m.sAt)] or me.v, me.v), sqrt(me.v * me.v + 2 * p.accel * max(0, m.sAt - st.s)))
          local closing = max(0, t.speed - mineV)
          margin = 0.8 + closing * closing / (4 * max(3, t.speed))
        end
        local first = its < mine + margin
        -- being right does not help either when it is ahead of us, comes over all the same and we would meet side by side
        if not first and not wait and m.t1 < 2 and t.speed > 2.5 and t.accel > -1 and t.s > st.s + 1 and m.sAt > st.s + 1 and abs(st.s + me.v * m.t1 - m.sAt) < me.len * 0.5 + t.halfS + 1.5 then first = true end
        -- on a road with several lanes, somebody who keeps to the next one is not joining ours
        local g = track.segs[track.at]
        if g and #g.own > 1 and t.along > 0.9 and abs(t.vy or 0) < 0.35 and (t.signal or 0) == 0 and abs(t.y - plannedY(max(0, t.s - st.s))) > me.w * 0.5 + t.halfY + 0.25 then
          local ends = false -- unless the lanes come together before we meet
          for j = st.near, track.n do
            if track.s[j] > m.sAt + 5 then break end
            if #track.segs[track.seg[j]].own < #g.own then ends = true break end
          end
          if not ends then first = false end
        end
        -- both at a standstill, each waiting for the other: whoever is ahead goes
        if first and me.v < 0.6 and t.speed < 0.6 and (t.s < st.s or now - (t.stoppedSince or now) > 4 and st.waitSince and now - st.waitSince > 4) then first = false end
        if promised and t.speed > me.v then first = true end -- no changing our mind halfway
        -- joining at speed: make up one's mind early, either ahead of it with the foot down or behind it with a real gap
        local joining = m.sAt > st.s + 1 and t.speed > 11 and me.v > 6 and (not rule or rule.kind == 'yield' and abs(rule.turn) < 0.9) and mustYield(rule, m, now)
        if joining then
          local d = m.sAt - st.s
          local top = max(allowed[track.index(m.sAt)] or me.v, me.v)
          local v2 = min(top, sqrt(me.v * me.v + 2 * M.person.accel * d))
          local tGo = d / max(3, (me.v + v2) * 0.5)
          local behind = t.speed * (m.t1 - tGo) - t.halfS - me.len * 0.5 -- its nose behind our tail when we get there
          local closing = max(0, t.speed - v2)
          local sure = st.mind and st.mind.id == m.id and now - st.mind.at < 1
          local enough = 3 + closing * 1.6 + closing * closing / 4
          if behind > enough * (sure and (st.mind.go and 0.6 or 1.6) or 1) then
            st.mind = {id = m.id, go = true, at = now} first = false
          else
            st.mind = {id = m.id, go = false, at = now} first = true
            local D = d - t.halfS * 2 - me.len * 0.5 - 3 - me.v * 0.25
            local need = m.t1 > 0.2 and 2 * (me.v * m.t1 - D) / (m.t1 * m.t1) or 0
            if m.t1 > 0.2 then limitTo(max(-need, -5.5), 'dropping behind ' .. m.id) end -- just as much gas or brake as brings us in behind it
          end
        elseif st.mind and st.mind.id == m.id and now - st.mind.at < 2.5 then
          first = not st.mind.go
        end
        if first and m.sAt > st.s + 1 then
          if mustYield(rule, m, now) then st.letIn[m.id] = now end
          local lead = m.sAt - m.v * m.t1 -- where it would be now if it already drove on our line
          st.joins[m.id] = true
          local gap = lead - st.s - t.halfS - me.len * 0.5
          local v = max(0.5, m.v)
          local soft = m.t1 > 1 and -3.2 or -6
          local a = max(soft, follow(max(gap, 1), v, 1.5))
          if t.speed > 11 and v > me.v + 1 and m.t1 > 0.4 and (not rule or abs(rule.turn) < 0.5) then
            -- it is faster and will be past before we are there: what counts is the gap then, not where it would be now
            local T = m.t1 + 2 * t.halfS / v
            local D = m.sAt - st.s - me.len * 0.5 - 2 - me.v * 0.3
            a = max(a, soft, 2 * (D - me.v * T) / (T * T))
          end
          limitTo(a, 'joining ' .. m.id)
        end
      end
    elseif not m.headOn or rule and (abs(rule.turn) > 0.5 or rule.left > 0.5) then
      local arriveMe, leaveMe = timeAt(max(st.s, m.s1 - me.len * 0.5)), timeAt(min(track.length, m.s2 + me.len * 0.5))
      if rule and st.stops[rule.id] or me.v < 1 then leaveMe = max(leaveMe, sqrt(2 * max(1, m.s2 + me.len * 0.5 - st.s) / p.accel) + 0.4) end
      local waited = st.waitSince and now - st.waitSince or 0
      local spare = p.gap * clamp(1 - (waited - p.patience) / 12, 0.45, 1)
      -- it should slow down for us; as long as it does not, it comes as fast as it drives now
      local toMeet = max(0.3, m.far - t.length * 0.5)
      local theirNeed = t.speed ^ 2 / (2 * toMeet)
      local careless = t.speed > 1 and theirNeed > 2.8 and t.accel > -0.6 * theirNeed
      local t1 = careless and min(m.t1, toMeet / t.speed) or m.t1
      local overlap = t1 < leaveMe + spare and m.t2 > arriveMe - spare * 0.6
      if overlap and before > -1.5 then
        local yield = mustYield(rule, m, now)
        local need = me.v * me.v / (2 * max(0.3, before - 1))
        if yield then
          local d = before - 1.2
          if rule and rule.s - st.s - me.len * 0.5 > -1.5 then d = min(d, max(0.3, rule.s - st.s - me.len * 0.5)) end
          local needLine = me.v * me.v / (2 * max(0.3, d))
          if needLine < 7 then limitTo(stopAt(d), 'give way ' .. m.id)
          elseif need < 9 then limitTo(-max(need, 5), 'give way late ' .. m.id) end
        else
          -- we go first; but if it clearly cannot or will not wait any more, being right does not help
          if careless and theirNeed < 4 then limitTo(max(-1.5, stopAt(max(0.3, before - 1))), 'watching ' .. m.id) -- the foot over the brake
          elseif careless and need < 9 then limitTo(max(-9, min(stopAt(max(0.3, before - 1)), -need)), 'it will not stop ' .. m.id)
          elseif t.speed <= 1 and abs(t.y - plannedY(max(0, t.s - st.s))) < me.w * 0.5 + t.halfY + 0.2 then limitTo(stopAt(before - 1.5), 'blocked ' .. m.id) end
        end
      end
    end
  end

  -- a tight turn is taken wide, over the other half of the road: only when nobody comes there
  local s1, s2
  local side = mapmgr.rules and mapmgr.rules.rightHandDrive and -1 or 1
  for j = st.near, track.n do
    if track.s[j] > st.s + 50 or s2 and track.s[j] > s2 + 3 then break end
    if track.laid[j] and track.left[j] + track.right[j] > 5 and not track.segs[track.seg[j]].oneWay
      and me.w * 0.5 - side * (track.left[j] - track.right[j]) * 0.5 > 0.3 then s1, s2 = s1 or track.s[j], track.s[j] end
  end
  if s1 and s1 - st.s - me.len * 0.5 > 0.3 then
    local through = max(timeAt(s2 + me.len * 0.5), sqrt(2 * max(1, s2 + me.len * 0.5 - st.s) / p.accel)) + 0.5
    for id, t in pairs(st.scene) do
      if t.along < -0.5 and t.speed > 0.8 and t.s + t.halfS > s1 and abs(t.y) < 6 and t.s - t.halfS - t.speed * through < s2 + 1 then
        limitTo(stopAt(s1 - st.s - me.len * 0.5 - 0.3), 'swinging out after ' .. id)
      end
    end
  end

  -- we come onto our road from beside it (a car park, a yard, the verge): whoever drives on it goes first
  if me.v < 4 and not st.pass and not st.hugging and now - (st.passedAt or -99) > 8 then -- just past something that stands: those behind wait behind it
    local j = min(track.n, st.near + 1)
    local tx, ty = track.x[j] - track.x[max(1, j - 1)], track.y[j] - track.y[max(1, j - 1)]
    local n = sqrt(tx * tx + ty * ty) + 1e-9
    local c = min(1, abs(tx * me.dir.x + ty * me.dir.y) / n)
    local inner = abs(st.y) - (c * me.w + sqrt(1 - c * c) * me.len) * 0.5 -- from our line to the nearest corner of ours
    if inner > 1.2 then
      for id, t in pairs(st.scene) do
        if t.along > 0.5 and t.speed > 1.5 and abs(t.y) < 2.2 and t.s < st.s + 2 then
          local gap = st.s - t.s - t.halfS - me.len * 0.5
          if gap < t.speed * 4 then limitTo(stopAt(0.3), 'letting past ' .. id) end
        end
      end
    end
  end

  -- nose to nose with somebody who is coming round an obstacle: he is out already, so we give him room
  if st.stoodSince and now - st.stoodSince > 3 and not st.pass and not st.reverse and now - (st.backedAt or -99) > 9 then
    for id, t in pairs(st.scene) do
      if t.along < -0.5 and t.speed < 0.6 and (t.droveUp or now - st.stoodSince > 7) and abs(t.y) < me.w * 0.5 + t.halfY + 0.2 and t.s > st.s and t.s - t.halfS - st.s - me.len * 0.5 < 14 then
        local clear = true
        for other, o in pairs(eyes.tracks) do if other ~= id and o.known and o.s and o.s < st.s and st.s - o.s - o.halfS < me.len * 0.5 + 6 and abs(o.y - st.y) < 2.2 then clear = false end end
        eyes.checkMirrors(1)
        if clear and now - st.stoodSince > 4 and not comesBehind(1.5) then st.reverse, st.reverseFrom, st.backedAt = 4, id, now log_('backing off for ' .. id) end
        break
      end
    end
  end
  if me.v < 0.6 then st.stoodSince = st.stoodSince or now elseif me.v > 2 then st.stoodSince = nil end
  if not st.aside then considerPassing(now, leader) end
  if me.guide then st.guided = now end
  if not st.pass and not st.hugging and not st.aside and now - (st.wildSeen or -9) > 1.5 and now - (st.guided or -9) > 0.7 and not M.person.start then considerLanes(now, leader) end -- not while the tyres are still finding their grip

  -- waiting time, for patience and for getting unstuck
  if me.v < 0.6 and why ~= 'light' then st.waitSince = st.waitSince or now elseif me.v > 2.5 then st.waitSince = nil end

  -- do not stop inside a crossing: enter only when the road behind it has room
  if leader and leader.vs < 1.5 and govern then
    local exit = govern.nodeS + 7
    local d = govern.s - st.s - me.len * 0.5
    -- somebody who has stood there for ages with nobody in front is parked, not queueing: go on and drive around
    local parked = now - (leader.stoppedSince or now) > 12 and st.waitSince and now - st.waitSince > 6
    if parked then for _, o in pairs(st.scene) do if o ~= leader and o.along > 0.5 and o.s > leader.s and o.s - leader.s < 14 and abs(o.y - leader.y) < 1.6 then parked = false end end end
    if d > 0 and leader.s - leader.halfS < exit + me.len + 1 and leader.s > govern.s and not parked then limitTo(stopAt(d - 0.5), 'keep the crossing clear') end
  end

  st.want, st.why = clamp(a, -9.5, 4), why
  st.holdStill = a < 0.05 and me.v < 0.6

  -- indicators
  local sig = 0
  for _, r in ipairs(st.rules) do if abs(r.turn) > 0.5 and r.s - st.s < 15 + me.v * 3.5 then sig = r.turn > 0 and 1 or -1 break elseif r.nodeS > st.s + 60 then break end end
  if sig == 0 then
    if st.asking and now - st.asking < 1.5 and not st.pass then sig = 1 elseif st.laneWish then sig = -st.laneWish.step elseif st.yDone < 0.8 and abs(st.y1 - st.y0) > 1.5 then sig = st.y1 > st.y0 and 1 or -1 end
  end
  if sig ~= st.signal then
    if sig == 0 then electrics.set_left_signal(false) electrics.set_right_signal(false)
    elseif sig > 0 then electrics.set_right_signal(false) electrics.set_left_signal(true, false)
    else electrics.set_left_signal(false) electrics.set_right_signal(true, false) end
    st.signal = sig
  end track.width, track.heavy, hands.characteristic = me.w, try.car.heavy or 0, 32 - 12 * (try.car.heavy or 0)
end

------------------------------------------------------------------ every frame
-- how fast the wheels run in front and behind, and the gear: shows wheels that lock, spin, or are held back by the engine
local function treads()
  local f, r, nf, nr = 0, 0, 0, 0
  for i = 0, wheels.wheelCount - 1 do local w = wheels.wheels[i]
    if w and not w.isBroken then local q = abs(w.angularVelocity) * w.radius if (w.name or ''):sub(1, 1) == 'F' then f, nf = f + q, nf + 1 else r, nr = r + q, nr + 1 end end
  end
  return string.format('%.1f/%.1f in %s', f / max(1, nf), r / max(1, nr), tostring(electrics.values.gearIndex))
end

-- How hard was the blow that has just been taken: the speed it took away, m/s. The game counts damage, which grows with the square of
-- that speed (measured on 12 vehicles); what comes within half a second is one blow.
local function blow(now)
  local d, b = beamstate.damage, me.blow
  if not b or d < b.last then b = {sound = d, last = d, at = -9} me.blow = b end
  if d > b.last + 20 then
    if now - b.at > 0.5 then b.sound = b.last end
    b.at = now
  end
  b.last = d
  return now - b.at < 0.5 and sqrt((d - b.sound) / (try.car.heavy > 0.5 and 800 or 137)) or 0
end
local WRECK = 4.5 -- m/s taken away at once: nobody drives on after that

local function step(dt)
  local map = mapmgr.mapData
  if not map then mapmgr.requestMap() hands.send(0, 0, 0, 1) return end
  me.dir:set(obj:getDirectionVectorXYZ())
  me.len, me.w = obj:getInitialLength(), obj:getInitialWidth()
  me.pos:set(obj:getObjectCenterPositionXYZ(objectId))
  me.eye = me.pos + vec3(0, 0, obj:getInitialHeight() * 0.28)
  if not me.measured then me.measured = true try.measure(me) hands.known(try.car.half_, try.car.full) end
  -- traffic cars are moved elsewhere by the game: everything known about the old place is void
  if me.last and me.last:distance(me.pos) > 6 + obj:getVelocity():length() * dt * 3 then eyes.reset() table.clear(track.segs) track.n = 0 reset() me.launch, me.guide, me.wreck, me.blow = M.person.launch and 0, nil, nil, nil end
  me.last = me.last or vec3()
  me.last:set(me.pos)
  local vel = obj:getVelocity()
  me.up = me.up or vec3() me.up:set(obj:getDirectionVectorUpXYZ())
  me.v = max(0, vel:dot(me.dir))
  local back = vel:dot(me.dir) < -0.3
  eyes.update(dt)
  local now = eyes.time()

  -- after a hard crash: brakes, warning lights, and there it stays
  if not me.wreck and blow(now) > WRECK then me.wreck = now log_('hard crash') electrics.set_warn_signal(true) end
  if me.wreck then
    st.why, st.want, room.legs, st.pass, st.turn, st.reverse = 'after the crash', 0, nil, nil, nil, nil
    local v = vel:dot(me.dir)
    hands.send(hands.steering or 0, 0, v > 0.5 and 0.8 or 0, v > 0.5 and 0 or 1)
    return
  end

  if #track.segs == 0 then
    track.closed = false
    if not track.start(me.pos, me.dir) then hands.send(0, 0, 0, 1) return end
    st.dirty = true
  end
  if now >= st.nextBuild or st.dirty then
    st.nextBuild = now + 0.4
    local changed = track.extend(me.pos.x, me.pos.y, st.farLook and now - st.farLook < 2 and 380 or clamp(me.v * 7 + 70, 90, 330), clamp(me.v * 3, 16, 90)) -- and far enough behind to notice somebody fast
    if changed or st.dirty then if track.build() ~= false then room.keep(try.car) end end
    st.fresh, st.dirty = true, false
  end
  if track.n < 3 then hands.send(0, 0, 0, 1) return end
  if not st.fresh and not st.dirty then room.step(st.near, try.car, dt, me.launch and 10) end -- the line through the room there really is

  -- on a line just rebuilt: around the piece of road we are on (up to 125 m of it may lie behind us)
  local from_, to_ = st.near - 4, st.near + 12
  if st.fresh then from_, to_ = (track.nodeAt[track.at - 1] or 1) - 8, (track.nodeAt[track.at] or track.n) + 8 end
  local s, y, i = track.project(me.pos.x, me.pos.y, from_, to_)
  st.fresh = false
  local moved = me.v * dt
  st.s, st.y, st.near = s, y, i
  -- after a lane change the new line may lie elsewhere than expected (lanes that merge or spread): start from where we are
  if st.jumped and not st.dirty then
    st.jumped = nil
    if st.y1 == 0 then setWay(y, 0, st.yLen) end
  end
  st.yGone = st.yGone + moved
  st.yDone = min(1, st.yGone / st.yLen)
  -- pushed or strayed far off the plan: start a new line from here
  if abs(y - plannedY(0)) > 4.5 and not st.pass then
    if st.lostAt and now - st.lostAt > 1 then table.clear(track.segs) st.way = try.curve({}, 0, 0, 0, 0, 1) st.y0, st.y1, st.yGone, st.yDone = 0, 0, 1, 1 st.lostAt = nil st.dirty = true return end
    st.lostAt = st.lostAt or now
  else st.lostAt = nil end

  if now >= st.nextPlan then
    st.nextPlan = now + 0.1
    plan(now)
    local g = track.segs[track.at]
    if g and me.v < g.limit * 0.75 then -- what keeps us slow, for the measuring tools
      local k = (st.why or ''):gsub('%s*%d+$', '')
      if k == 'speed' then k = track.k[i] and allowed[i] and allowed[i] < g.limit * 0.75 and 'bend or next limit' or 'speed' end
      k = g.class .. ': ' .. k
      stats.slow[k] = (stats.slow[k] or 0) + 0.1
    end
  end

  -- just put on the road by the game, which starts everyone slowly: take up the speed we would have been driving here
  if me.launch then
    me.launch = me.launch + dt
    if me.launch > 0.25 then
      me.launch = nil
      local v = (allowed[i] or 0) * 0.97
      for id, o in pairs(mapmgr.getObjects()) do if id ~= objectId then -- everybody ahead, noticed or not
        local mid = eyes.middle[id] or o.pos
      local rx, ry = mid.x - me.pos.x, mid.y - me.pos.y
        local lon, lat = rx * me.dir.x + ry * me.dir.y, -rx * me.dir.y + ry * me.dir.x
        if lon > 0 and lon < 160 and abs(lat) < 3 + lon * 0.12 then
          local along = o.vel:dot(me.dir)
          local theirs = max(0, along)
          if along < -1 then -- coming at us: his way until he is back on his side is not ours to use
            if abs(lat) < 2.4 + lon * 0.03 then v = min(v, sqrt(3 * max(0, lon - 9 + along * 4))) end
          else v = min(v, sqrt(theirs * theirs + 3 * max(0, lon - 9 - theirs * 1.2))) end
        end
      end end
      for _, q in ipairs(st.rules or {}) do if q.kind ~= 'priority' and q.kind ~= 'inside' and q.s > s then v = min(v, sqrt(3 * max(0, q.s - s - 6))) end end
      v = min(v, sqrt(5 + 4.4 * max(0, room.known(st.near) - s - me.len))) -- not at speed into a place not looked at yet
      if v > me.v + 1.5 then me.guide = {v = v, t = 1.1} log_(string.format('launched at %.0f', v * 3.6)) end
    end
  end
  -- A manual gearbox stays in first when the speed is given from outside, which turns the engine at twice what it can
  -- bear and ruins it (a lorry then crawls at 38 km/h for good): put in the gear that belongs to the speed of the wheels.
  local box, engine = powertrain.getDevice('gearbox'), powertrain.getDevice('mainEngine')
  if box and engine and box.type == 'manualGearbox' and box.gearRatios and engine.maxAV and vel:dot(me.dir) > 4 then
    local at = box.gearIndex
    if me.guide or at > 0 and abs(box.outputAV1 * box.gearRatios[at]) > engine.maxAV * 1.1 then
      local n = max(1, at)
      while n < box.maxGearIndex and abs(box.outputAV1 * box.gearRatios[n]) > engine.maxAV * 0.72 do n = n + 1 end
      if n > at and n > 1 then box:setGearIndex(n) end
    end
  end
  -- An automatic one is as bad: it goes up one gear at a time, and not at all while the foot is on the brake. In second at
  -- 115 km/h the engine holds the driven wheels at half that speed: they slide, and the car spins in the first bend.
  if me.guide and box and engine and (box.type == 'automaticGearbox' or box.type == 'dctGearbox') and box.gearRatios and engine.maxAV and vel:dot(me.dir) > 4 and box.gearIndex > 0 and box.children and box.children[1] then
    local R, count = 0, 0
    for i = 0, wheels.wheelCount - 1 do local w = wheels.wheels[i] if w and w.isPropulsed then R, count = R + w.radius, count + 1 end end
    local turn = vel:dot(me.dir) / (count > 0 and R / count or 0.33) * abs(box.children[1].cumulativeGearRatio or 3.5)
    local double = box.type == 'dctGearbox'
    local step = double and 2 or 1 -- one shaft has the odd gears, the other the even ones
    local n = box.gearIndex
    while n + step <= box.maxGearIndex and turn * abs(box.gearRatios[n]) > engine.maxAV * 0.55 do n = n + step end
    if n > box.gearIndex then
      if not double then box:setGearIndex(n, 0)
      elseif box.gearIndex1 == box.gearIndex then box:setGearIndex1(n) else box:setGearIndex2(n) end
    end
  end
  if M.person.start then me.guide = M.person.start > 2 and {v = M.person.start, t = 1.1} or nil M.person.start = nil end -- the bench says how fast
  -- The wheels stand still and the gearbox is in first when that speed arrives: for about a second the tyres
  -- cannot hold the car, so it is led along the road until they can.
  if me.guide then
    local g = me.guide
    g.t = g.t - dt
    local x1, y1 = track.point(s, 0)
    local x2, y2 = track.point(min(track.length, s + 2 + g.v * 0.12), 0)
    local tx, ty = x2 - x1, y2 - y1
    local n = sqrt(tx * tx + ty * ty)
    if g.t <= 0 or n < 0.5 or beamstate.damage > (g.damage or beamstate.damage) + 50 or next(mapmgr.objectCollisionIds or {}) then me.guide = nil
    else
      g.damage = g.damage or beamstate.damage
      tx, ty = tx / n, ty / n
      if (st.want or 0) < -2.5 then g.v = max(0, g.v + st.want * dt) end -- something ahead: slow down as usual
      local ax, ay = (tx * g.v - vel.x) / 0.12, (ty * g.v - vel.y) / 0.12
      local size = sqrt(ax * ax + ay * ay)
      -- the wheels can follow this; and some cars take more than 50 m/s2 for a crash and brake to a standstill by themselves (postCrashBrake.lua)
      local most = 38
      if size > most then ax, ay = ax * most / size, ay * most / size end
      local off = math.atan2(me.dir.x * ty - me.dir.y * tx, me.dir.x * tx + me.dir.y * ty) -- > 0: the road goes left of our nose
      local turn = clamp(off * 4, -0.8, 0.8) + obj:getYawAngularVelocity()
      thrusters.applyAccel(vec3(ax, ay, 0), dt * 1.5, nil, vec3(0, 0, clamp(turn / 0.12, -12, 12)))
    end
  end

  -- turning round: at the end of a dead end, or facing the traffic after a spin
  if not st.turn then
    local g = track.segs[track.at]
    local x1, y1 = track.point(s, 0)
    local x2, y2 = track.point(min(track.length, s + 3), 0)
    local tx, ty = x2 - x1, y2 - y1
    if track.length - s < 3 then -- at the very end of the line its direction is that of the last metres
      x1, y1 = track.point(max(0, track.length - 4), 0)
      x2, y2 = track.point(track.length, 0)
      tx, ty = x2 - x1, y2 - y1
    end
    local n = sqrt(tx * tx + ty * ty)
    local facing = n > 0.5 and (tx * me.dir.x + ty * me.dir.y) / n or 1
    local ended = track.closed and track.length - s < 8 + me.len and facing > 0
    if facing < -0.3 and g.oneWay and not me.guide and vel:length() > 1 then hands.send(0, 0, 0, 1) return end -- never on against the traffic
    if vel:length() < 1.5 and not me.guide and not st.pass and not room.legs and not room.thinking() and (facing < -0.3 or ended) then st.lost = (st.lost or 0) + dt else st.lost = 0 end
    if st.lost > (ended and (track.segs[#track.segs].oneWay and 6 or 2) or 1) then
      st.lost = 0
      local calm = true
      for id, o in pairs(mapmgr.getObjects()) do if id ~= objectId and o.vel:squaredLength() > 1 and abs(o.pos.z - me.pos.z) < 2.2 + 0.1 * o.pos:distance(me.pos) then
        local far = o.pos:distance(me.pos) -- on our level, near or coming nearer
        if far < 12 or far < 12 + o.vel:length() * 4 and o.vel:dot(me.pos - o.pos) > 0 then calm = false end
      end end
      if facing < -0.3 and not g.oneWay then table.clear(track.segs) st.dirty = true reset() log_('on in the other direction') return -- the road goes both ways
      elseif calm then
        local side = mapmgr.rules and mapmgr.rules.rightHandDrive and -1 or 1
        local to = ended and vec3(-me.dir.x, -me.dir.y, 0) or vec3(tx / n, ty / n, 0)
        if not st.planned or now - st.planned > 90 then -- worked out with the room there is; by feel only when nothing was found
          st.planned = now
          st.workBack, st.workSince, st.workWait = ended or nil, now, 0
          if room.think(me, try.car, st.near, ended and 'back' or 'on', standing(25)) then hands.send(hands.steering or 0, 0, 0, 1) return end
        end
        st.turn = {to = to, side = side, leg = 1, legs = 0, since = now, at = now, closed = ended, damage = beamstate.damage}
        log_('turning round')
      end
    end
  end
  if st.turn then
    local u = st.turn
    local angle = math.atan2(me.dir.x * u.to.y - me.dir.y * u.to.x, me.dir.x * u.to.x + me.dir.y * u.to.y) -- > 0: we have to turn left
    if u.rest and now < u.rest then hands.send(0, 0, 0, 1) return end
    local low = obj:getSurfaceHeightBelow(me.pos) + 0.3 -- low walls and kerbstones are under the height of the eyes
    local out = 99 -- free way straight on, when nearly round
    if u.leg > 0 and abs(angle) < 0.5 then for k = -1, 1 do
      local from = me.pos + vec3(-me.dir.y, me.dir.x, 0) * (k * me.w * 0.45)
      from.z = low
      out = min(out, obj:castRayStatic(from, me.dir, 12) - me.len * 0.5)
    end end
    if abs(angle) < 0.5 and u.leg > 0 and (out > 6 or abs(angle) < 0.12) or now - u.since > 70 then
      table.clear(track.segs) reset() st.dirty = true log_('turned round') return
    end
    -- anything solid, a car, a drop or the grass right in front of the end that leads?
    local lead = u.leg * me.len * 0.5
    local go = vel:dot(me.dir) * u.leg
    local need = 0.7 + max(0, go) * 0.5
    local blocked = false
    local across = vec3(-me.dir.y, me.dir.x, 0)
    for k = -1, 1 do
      local from = me.pos + me.dir * (lead * 0.8) + across * (k * me.w * 0.42)
      local reach = need + me.len * 0.1
      if obj:castRayStatic(from, me.dir * u.leg, reach) < reach then blocked = true end
      from.z = low
      if obj:castRayStatic(from, me.dir * u.leg, reach) < reach then blocked = true end
    end
    local tip = me.pos + me.dir * (lead + u.leg * need)
    local ground = obj:getSurfaceHeightBelow(vec3(tip.x, tip.y, me.pos.z + 1))
    if abs(ground - (me.pos.z + me.dir.z * lead - obj:getInitialHeight() * 0.5)) > 0.9 then blocked = true end
    local _, off, k = track.project(tip.x, tip.y)
    if off > track.left[k] + 0.6 or off < -track.right[k] - 0.6 then blocked = true end
    for id in pairs(mapmgr.getObjects()) do if id ~= objectId then
      local mid = eyes.middle[id]
      if mid then
        local rx, ry = mid.x - me.pos.x, mid.y - me.pos.y
        local lon, lat = (rx * me.dir.x + ry * me.dir.y) * u.leg, -rx * me.dir.y + ry * me.dir.x
        if lon > 0 and lon - (me.len + (obj:getObjectInitialLength(id) or 4.5)) * 0.5 < need + 0.5 and abs(lat) < me.w * 0.5 + 1.3 then blocked = true end
      end
    end end
    -- no eye sees every kerb and post: what does not move, or crunches, is the end of this leg too
    if abs(go) < 0.25 and now - u.at > 1 then u.held = (u.held or 0) + dt else u.held = 0 end
    if u.held > 1 or beamstate.damage > u.damage + 40 then blocked = true end
    local far = 0.35 + max(0, go) * 0.4 + max(0, go) ^ 2 / 6
    if not blocked and room.free(me, try.car, u.side * u.leg * try.car.kmax, far, u.leg) < far then blocked = true end
    -- backwards only as far as it helps: on a wide road nothing is in the way, and the car would go round in circles
    u.from = u.from or vec3(me.pos)
    if u.leg < 0 and (abs(angle) < 0.35 or (me.pos - u.from):length() > me.len * 1.5) then blocked = true end
    if u.stop or blocked and now - u.at > 0.6 then
      u.stop = true
      hands.send(-u.side * u.leg, 0, 0, 1)
      if vel:length() < 0.2 then
        u.leg, u.legs, u.stop, u.at, u.held, u.damage, u.from = -u.leg, u.legs + 1, nil, now, 0, beamstate.damage, nil
        if u.legs > 24 then u.rest, u.legs, u.since = now + 20, 0, now + 20 log_('too narrow to turn round') end
      end
      return
    end
    local pedal = clamp((1.9 - go) * 0.35, 0, 0.5)
    hands.send(-u.side * u.leg, u.leg > 0 and pedal or go > 2.4 and 0.2 or 0, u.leg < 0 and pedal or go > 2.4 and 0.3 or 0, 0)
    electrics.set_left_signal(u.side > 0, false)
    return
  end

  -- a manoeuvre: back and forth where no way leads through, or to turn round
  if room.legs or room.thinking() then
    local v = vel:dot(me.dir)
    st.workSince = st.workSince or now
    st.stuck, st.reverse = 0, nil
    if room.thinking() then
      hands.send(hands.steering or 0, 0, 0, 1)
      local ok = room.thinkOn(dt)
      if ok == false then st.stuck = 1.5 log_('no way to manoeuvre')
      elseif ok then log_((room.legs.kind == 'back' and 'turning round, moves: ' or 'manoeuvring, moves: ') .. #room.legs) st.workSince = now end
      return
    end
    local k, speed, way = room.follow(me, try.car, v)
    if k == nil then -- done
      local back = st.workBack
      st.noWay, st.workBack = nil, nil
      hands.reset()
      if back then table.clear(track.segs) reset() st.dirty = true log_('turned round') return end
      setWay(y, 0, 8)
    elseif k == false or now - st.workSince > 60 then room.legs = nil st.stuck = 1.5 hands.send(0, 0, 0, 1) return
    else
      -- somebody in the way, or coming: wait
      local go = v * way
      for id, o in pairs(mapmgr.getObjects()) do if id ~= objectId then
        local mid = eyes.middle[id] or o.pos
        local rx, ry = mid.x - me.pos.x, mid.y - me.pos.y
        local lon, lat = (rx * me.dir.x + ry * me.dir.y) * way, abs(-rx * me.dir.y + ry * me.dir.x)
        local len = (me.len + (obj:getObjectInitialLength(id) or 4.5)) * 0.5
        local coming = o.vel:length()
        if lon > 0 and lon - len < 0.8 + max(0, go) * 0.8 + coming * 1.5 and lat < me.w * 0.5 + 1.2 + min(2, coming * 0.4) then speed = 0 end
        -- not off yet: a look over the shoulder. Somebody who will drive past close by in a moment goes first
        if abs(v) < 0.5 and coming > 2 and abs(o.pos.z - me.pos.z) < 3 then
          local when = clamp(-(rx * o.vel.x + ry * o.vel.y) / (coming * coming), 0, 5)
          if when > 0 and (rx + o.vel.x * when) ^ 2 + (ry + o.vel.y * when) ^ 2 < (me.len * 0.5 + me.w * 0.5 + 1.2) ^ 2 then speed = 0 end
        end
      end end
      local others = standing(me.len * 0.5 + 10)
      if others then -- close past the ones that stand: slowly, and never into them
        local far = 0.5 + max(0, go) * 0.8 + go * go / 4
        local d = room.clear(me, try.car, k, far, way, others)
        if d < far then speed = min(speed, d > 0.12 and 0.2 + d * 0.6 or 0) end
      end
      if speed == 0 and abs(v) < 0.1 then st.workWait = (st.workWait or 0) + dt else st.workWait = 0 end
      if st.workWait > 8 then room.legs, st.workWait = nil, 0 return end
      st.workPush = clamp((st.workPush or 0) + (speed - go) * dt * 0.5, 0, 0.9)
      local steer = hands.wheelFor(k)
      -- the wheel first, then the feet
      st.workSteer = (st.workSteer or 0) + clamp(steer - (st.workSteer or 0), -1.3 * dt, 1.3 * dt)
      if abs(v) < 0.15 and abs(steer - st.workSteer) > 0.3 then speed = 0 end
      if speed < 0.05 then
        st.workPush = 0
        if abs(v) < 0.3 then hands.send(st.workSteer, 0, 0, 1) else hands.send(st.workSteer, v < 0 and 0.35 or 0, v > 0 and 0.35 or 0, 0) end
        return
      end
      if go < -0.05 then -- a slope takes it the wrong way: the handbrake holds it until the engine pulls
        st.workSlip = (st.workSlip or 0) + dt
        st.workPush = min(1, st.workPush + dt * 0.8)
        if st.workSlip > 5 then room.legs, st.workSlip, st.stuck = nil, 0, 0 log_('too steep') hands.send(0, 0, 0, 1) return end
        hands.send(st.workSteer, way > 0 and st.workPush or 0, way < 0 and st.workPush or 0, abs(go) > 0.4 and 1 or 0.5)
        return
      end
      st.workSlip = max(0, (st.workSlip or 0) - dt)
      if go < 0.05 then st.workRolls = nil elseif go > 0.25 and not st.workRolls then st.workRolls, st.workPush = true, st.workPush * 0.35 end -- it took a lot to get going, it takes little to go on
      if go > speed + 0.3 then st.workPush = st.workPush * (1 - min(1, dt * 6)) end
      local pedal = clamp((speed - go) * 0.4 + st.workPush, -0.5, 1)
      if go > speed + 0.15 then pedal = min(pedal, -clamp((go - speed - 0.1) * 0.7, 0, 0.6)) end -- faster than it should be here: the brake, not only off the gas
      local on, off = max(0, pedal), max(0, -pedal)
      if way > 0 then hands.send(st.workSteer, on, off, 0) else hands.send(st.workSteer, off, on, 0) end
      return
    end
  end
  -- getting out when wedged
  if st.reverse then
    st.reverse = st.reverse - dt
    local t = st.reverseFrom and eyes.tracks[st.reverseFrom]
    if t then
      local rx, ry = t.pos.x - me.pos.x, t.pos.y - me.pos.y
      if rx * me.dir.x + ry * me.dir.y - (t.length + me.len) * 0.5 > (st.reverseGap or 6) then st.reverse = 0 end
    end
    if comesBehind(max(0.5, -vel:dot(me.dir))) then st.reverse = 0 end -- eyes on the mirror all the way
    local rolling = max(0, -vel:dot(me.dir))
    local need = 0.3 + rolling * 0.4 + rolling * rolling / 6
    if room.free(me, try.car, hands.bendOf(hands.steering or 0), need, -1) < need then st.reverse = 0 end -- and on what does not move
    if st.reverse <= 0 then st.reverse, st.reverseFrom, st.reverseGap = nil, nil, nil st.stuck = 0 hands.reset() return end
    -- backwards at walking pace, the nose turned a little towards where we want to go next, never far off the road
    local x1, y1 = track.point(s, 0)
    local x2, y2 = track.point(min(track.length, s + 3), 0)
    local tx, ty = x2 - x1, y2 - y1
    local nose = math.atan2(tx * me.dir.y - ty * me.dir.x, tx * me.dir.x + ty * me.dir.y) -- > 0: pointing left of the road
    local goal = clamp((plannedY(0) - y) * 0.12, -0.3, 0.3)
    local back = -vel:dot(me.dir)
    if back > 0.5 and (y > track.left[i] + 0.5 or y < -track.right[i] - 0.5) and abs(nose) > 0.5 then st.reverse = 0 end
    local turn = clamp((goal - nose) * 2, -0.7, 0.7)
    if t then -- still beside him: straight back, the nose would swing into his flank
      local rx, ry = t.pos.x - me.pos.x, t.pos.y - me.pos.y
      if abs(rx * me.dir.x + ry * me.dir.y) < (t.length + me.len) * 0.5 + 0.5 then turn = clamp(turn, -0.05, 0.05) end
    end
    hands.send(turn, clamp((back - 2.4) * 0.4, 0, 0.5), back > 2 and 0 or 0.4, 0) -- downhill the throttle holds it back
    return
  end
  if st.walled and st.walled < 1.2 and me.v < 0.3 then st.stuck = st.stuck + dt * 3 -- no need to try the wall first
  elseif (hands.throttle or 0) > 0.25 and me.v < 0.3 then st.stuck = st.stuck + dt
  elseif st.nose then st.stuck = st.stuck + dt * (0.35 + 0.15 * math.sin(st.phase)) -- not both at the same moment
  else st.stuck = max(0, st.stuck - dt * 2) end
  if st.stuck > 2 and not me.guide then -- it does not go on here: first a manoeuvre worked out with the room there is, then the other way back, then just a little backwards
    st.stuck = 0
    if st.pass or abs(st.y1) > 0.7 then st.pass, st.noPass = nil, now + 10 moveTo(0, 6) end -- that way was no good
    local tries = st.noWay or 0
    st.noWay = tries + 1
    if tries % 3 < 2 then
      local back = tries % 3 == 1 and not track.segs[track.at].oneWay
      st.workBack, st.workSince, st.workWait = back or nil, now, 0
      if room.think(me, try.car, st.near, back and 'back' or 'on', standing(25)) then hands.send(hands.steering or 0, 0, 0, 1) return end
    else
      local clear = true
      for _, t in pairs(st.scene or {}) do if t.s < st.s and st.s - t.s < 9 and abs(t.y - y) < 2 then clear = false end end
      if clear and not comesBehind(1.5) then st.reverse = 1.8 log_('reversing') end
    end
  end

  -- where to point the car: a place on the line about three quarters of a second ahead of the rear axle
  local quick = st.quick and now < st.quick
  local axle = try.car.rear
  local sway = M.person.sway * (math.sin(now * 0.37 + st.phase) + 0.5 * math.sin(now * 0.93 + st.phase * 2)) * clamp(me.v / 12, 0, 1)
  local flat = sqrt(me.dir.x ^ 2 + me.dir.y ^ 2) + 1e-9
  local fx, fy = me.dir.x / flat, me.dir.y / flat
  local rx, ry, gone = me.pos.x - fx * axle, me.pos.y - fy * axle, 0
  local laid = track.laid[track.index(max(0, s - axle))]
  if laid or (try.car.heavy or 0) > 0.3 and me.v > 4 then -- to be followed exactly, or a lorry that answers late: from where the car will be when the wheel has answered
    local lead = try.T.ahead + try.car.lag * (laid and 1 or try.car.heavy)
    gone = me.v * lead
    local turn = clamp(-obj:getYawAngularVelocity() * lead, -0.5, 0.5)
    local c, d = math.cos(turn * 0.5), math.sin(turn * 0.5)
    rx, ry = rx + (fx * c - fy * d) * gone, ry + (fx * d + fy * c) * gone
    c, d = math.cos(turn), math.sin(turn)
    fx, fy = fx * c - fy * d, fx * d + fy * c
  end
  local curvature, look = try.steer(rx, ry, fx, fy, s - axle + gone, st.yGone - axle + gone, st.way, me.v, quick, sway, gone)
  look = look - axle
  if s + look > track.length then -- the line ends here: hold straight and look again
    curvature = me.v > 3 and clamp(curvature, -0.02, 0.02) or curvature
    if not track.closed then st.nextBuild = 0 end
  end

  -- feet follow the decision smoothly, except when it is urgent
  local want = st.want or 0
  -- never faster than the tyres allow for what the wheel is asked: coming back from the verge above all
  if me.v > 3 and not me.guide then
    local hold = M.person.lateral * (quick and 2 or 1.5)
    if abs(y) > track.right[i] + 0.3 and y < 0 or y > track.left[i] + 0.3 then hold = hold * 0.55 end -- on grass or gravel
    local fit = sqrt(hold / max(1e-4, abs(curvature)))
    if me.v > fit and not st.pushed then want = min(want, max(-5, (fit - me.v) * 1.2)) end
  end
  -- sliding or spinning: off the throttle, and on the brakes once it is lost. The wheel already points where we want to go.
  local over = vel:length()
  if over > 5 and not me.guide and (st.spun or vel:dot(me.dir) > -abs(vel:dot(me.dir:cross(me.up)))) then
    local slip = math.acos(clamp(vel:dot(me.dir) / over, -1, 1))
    if slip > 0.75 then want = -8 if not st.spun then st.spun = true log_('spinning') end
    elseif slip > 0.2 then want = min(want, st.pushed and 0 or -1) else st.spun = nil end
  end
  local tau = want < -4 and 0.04 or want < st.accel and 0.15 or 0.3
  st.accel = st.accel + (want - st.accel) * min(1, dt / tau)
  if M.recording and now >= (M.nextRow or 0) then
    M.nextRow = now + 0.1
    local g = track.segs[track.at]
    local rows = M.recording
    rows[#rows + 1] = string.format('%.1f pos %.1f,%.1f h %.2f v %.0f y %.2f plan %.2f k %.4f steer %.2f at %s>%s lane %d/%d w %.1f left %.1f right %.1f roll %.2f acc %.1f %s', now, me.pos.x, me.pos.y, math.atan2(me.dir.y, me.dir.x), me.v * 3.6, y, plannedY(0), curvature, hands.steering or 0,
      g.a, g.b, g.lane, #g.own, track.laneWidth(g), track.left[i], track.right[i], obj:getDirectionVectorUp().z, st.accel, (st.why or '') .. ' ' .. (st.rules and st.rules[1] and string.format('{%s%s@%.1f node %.1f %s}', st.rules[1].kind, st.rules[1].action or '', st.rules[1].s - st.s - me.len * 0.5, st.rules[1].nodeS - st.s, st.rules[1].node) or '') .. table.concat(st.notes or {}, ' '):sub(1, 400) .. string.format(' <gain %.3f yaw %.2f slip %.1f thr %.2f brk %.2f dmg %.0f hit %s z %.1f tread %s rpm %.2f gear %s>', hands.state.gain, hands.state.yaw, math.deg(math.atan2(obj:getVelocity():dot(me.dir:cross(me.up)), max(1, me.v))), hands.throttle or 0, hands.brake or 0, beamstate.damage, table.concat(mapmgr.objectCollisionIds or {}, ','), me.pos.z, treads(), (electrics.values.rpm or 0) / max(1, electrics.values.maxrpm or 1), tostring(electrics.values.gear)))
    if #rows > (M.keep and 450 or 120) then table.remove(rows, 1) end
    -- keep what led to a skid
    if M.catchSkid and not M.skid and not me.guide and me.v > 6 and abs(math.atan2(obj:getVelocity():dot(me.dir:cross(me.up)), me.v)) > 0.2 then M.skid, M.skidAt = {unpack(rows, max(1, #rows - 45))}, now end
  end
  -- rolling backwards: in this game the brake pedal then means "faster backwards"; the throttle stops the car, with the handbrake if need be
  local forward = vel:dot(me.dir)
  if forward < -0.4 then
    hands.reset()
    hands.send(st.spun and 0 or hands.steering or 0, not st.spun and st.accel > 0 and 0.3 or 0, 0, 1)
    return
  end
  hands.drive(dt, st.spun and over > 2 and over or back and 0 or me.v, curvature, st.accel, st.holdStill, quick)
end

local function guarded(dt)
  if dt <= 0 then return end
  stats.lastStep = eyes.time()
  clock:stopAndReset()
  local ok, err = xpcall(step, function(e) return tostring(e) .. ' ' .. debug.traceback():sub(1, 500) end, dt)
  local ms = clock:stop()
  stats.frames, stats.cpu, stats.cpuMax = stats.frames + 1, stats.cpu + ms, max(stats.cpuMax, ms)
  if not ok then
    stats.errors, stats.lastError = stats.errors + 1, err
    log('E', 'bngai.driver', err)
    -- start afresh from what can be seen; only a driver that keeps failing hands the car back
    if stats.errors > 5 then log('E', 'bngai.driver', 'handing control back to the stock AI') M.disable()
    else eyes.reset() table.clear(track.segs) track.n = 0 reset() end
  end
end

------------------------------------------------------------------ taking over and giving back
-- Only ordinary traffic is ours. Chases, fleeing, stopping for the police, scripts and cars switched off (somebody got in) belong to whoever asked for them.
local OURS = {traffic = true, random = true}
local away = false -- the wheel is lent to the game for the moment
local function forget() me.wreck, me.blow = nil, nil eyes.reset() table.clear(track.segs) track.n = 0 reset() end
local function noSignals() electrics.set_left_signal(false) electrics.set_right_signal(false) end
local function wheel()
  if OURS[ai.mode] then
    if ai.updateGFX ~= guarded then stockUpdate, ai.updateGFX = ai.updateGFX, guarded stats.taken = (stats.taken or 0) + 1 end
    if away then away = false forget() end
  elseif not away then
    away = true
    if ai.updateGFX == guarded then ai.updateGFX = stockUpdate end
    noSignals()
  end
end

function M.enable(options)
  if active then M.disable() end
  M.person.roads, track.went, track.on = nil, {}, nil
  for k, v in pairs(DEFAULT) do M.person[k] = v end
  for k, v in pairs(options or {}) do M.person[k] = v end
  if not mapmgr.mapData then mapmgr.requestMap() end
  if ai.mode == 'disabled' then ai.setMode('traffic') end
  mapmgr.enableTracking()
  stockUpdate, stockSetMode = ai.updateGFX, ai.setMode
  ai.setMode = function(...) stockSetMode(...) if active then wheel() end end
  active, away = true, false
  eyes.reset()
  table.clear(track.segs)
  track.n, track.via = 0, options and options.via
  stats = {frames = 0, cpu = 0, cpuMax = 0, errors = 0, lastError = '', slow = {}}
  reset()
  wheel()
end

-- The game also changes its driver from the inside, unseen by the wrapper above: look every frame.
function M.updateGFX(dt) if active then wheel() end end

function M.disable()
  if not active then return end
  active = false
  ai.setMode = stockSetMode
  if away then return end
  ai.updateGFX = stockUpdate
  -- the game's driver still holds the route it had when we took over, perhaps on the other side of the map; carrying on
  -- with that raises an error, after which the game switches the whole vehicle off: make it plan afresh
  ai.setMode()
  noSignals()
end

-- The car was put somewhere else: forget everything about the old place.
function M.onReset() if active then forget() else me.wreck, me.blow = nil, nil end end

function M.report(key)
  local n = max(1, stats.frames)
  local rules = {}
  for i = 1, min(3, #(st.rules or {})) do local r = st.rules[i] rules[i] = string.format('%s%s@%.0f turn%.1f', r.kind, r.action or '', r.s - st.s, r.turn) end
  local out = {now = eyes.time(), noGo = st.noGo, active = active, why = st.why, want = st.want, accel = st.accel, v = me.v * 3.6, y = st.y, plan = plannedY(0), rules = rules, events = st.events, slow = stats.slow, ms = stats.cpu / n, msMax = stats.cpuMax,
    errors = stats.errors, lastError = stats.lastError, frames = stats.frames, taken = stats.taken, driving = active and not away and (ai.updateGFX == guarded or eyes.time() - (stats.lastStep or -9) < 0.5), mode = ai.mode, gain = hands.state.gain, push = hands.state.push, stop = hands.state.stop, throttle = hands.throttle, brake = hands.brake, steering = hands.steering,
    segs = #track.segs, n = track.n, class = track.segs[track.at or 1] and track.segs[track.at or 1].class, limit = track.segs[track.at or 1] and track.segs[track.at or 1].limit * 3.6, x = me.pos.x, yy = me.pos.y, pass = st.pass and st.pass.y}
  obj:queueGameEngineLua(string.format('bngai_main.onReport(%q, %q)', key or tostring(objectId), jsonEncode(out)))
end
-- Keeps the last twelve seconds of driving, for finding out what went wrong.
function M.record(state) M.recording, M.nextRow = state and {} or nil, nil end
-- for the bench: back up now, as if wedged
function M.testReverse() st.reverse = 4.5 end
-- sent in pieces: one long message does not get through
function M.tape(key, keep) -- keep: only a copy, the notes go on (the black box)
  local rows = keep and M.recording or M.skid and (not M.recording or eyes.time() - (M.skidAt or -9) < 4) and M.skid or M.recording or {}
  if not keep then
    M.skid = nil
    if M.recording then M.recording = {} end
  end
  if keep then -- and the roads: those taken, then those it means to take
    local all = {}
    for _, r in ipairs(rows) do all[#all + 1] = r end
    for _, r in ipairs(track.went) do all[#all + 1] = string.format('%.2f road %.1f %.1f %.1f %.1f', unpack(r)) end
    for i = (track.at or 0) + 1, #track.segs do local g = track.segs[i] all[#all + 1] = string.format('%.2f road %.1f %.1f %.1f %.1f', eyes.time(), g.pa.x, g.pa.y, g.pb.x, g.pb.y) end
    rows = all
  end
  obj:queueGameEngineLua(string.format('bngai_main.reports[%q] = ""', key))
  for i = 1, #rows, 4 do
    obj:queueGameEngineLua(string.format('bngai_main.reports[%q] = (bngai_main.reports[%q] or "") .. %q', key, key, table.concat(rows, '\n', i, min(#rows, i + 3)) .. '\n'))
  end
end
function M.state() return st, track, me end
function M.holds() return active and not away end -- is this driver at the wheel?

return M
