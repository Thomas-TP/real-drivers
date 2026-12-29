-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- Where will that car be in the next seconds? Every way it could take at the junctions ahead becomes one
-- possible path with a probability, and it is moved along each path the way people drive: slowing for bends,
-- stops and the car in front, instead of flying straight on.
local M = {}
local sqrt, max, abs = math.sqrt, math.max, math.abs

local STEP, HORIZON = 0.5, 5
M.STEP, M.HORIZON = STEP, HORIZON
local MAX_PATHS, MAX_NODES = 4, 14
local COMFORT_BRAKE, LATERAL = 2.2, 4
local extra, mailVersion -- corrected map, sent by the game side

local function roadInfo(a, b)
  local version = obj:getLastMailboxVersion('bngaiMap')
  if version ~= mailVersion then
    mailVersion = version
    local raw = obj:getLastMailbox('bngaiMap')
    extra = raw and raw ~= '' and lpack.decode(raw) or nil
  end
  local e = extra and extra.edges[a]
  return e and e[b]
end
M.roadInfo = roadInfo
function M.approach(node, from) roadInfo(node, from) local t = extra and extra.approaches[node] return t and t[from] end
function M.hasMap() roadInfo('', '') return extra ~= nil end

local function legal(edge, from) return not edge.oneWay or edge.inNode == from end

-- Traffic lights and stop signs on the road a -> b: calls f(what it asks now, its place).
-- Asks: 0 nothing, 1 yellow, 2 red, 3 stop.
local function eachSignal(a, b, f)
  local s = mapmgr.signalsData and mapmgr.signalsData[a] and mapmgr.signalsData[a][b]
  if s then for _, i in pairs(s) do if type(i) == 'table' and i.pos then f(i.action or 0, i.pos) end end end
end
M.eachSignal = eachSignal

-- Where one-way roads come together or part, the lanes are shared out from left to right: a slip road that brings its own
-- lane goes on in that lane, and only the outer lanes lead to the exit. Returns {n1, n2 = lanes before and after,
-- from, to = lanes of a -> b that lead into b -> c, first = the lane of b -> c that `from` becomes}, or nil: plain road.
local shares, sharesOf = {}, nil
function M.lanesInto(a, b, c)
  local map = mapmgr.mapData
  if not (map and a and b and c) then return end
  if sharesOf ~= map.graph then shares, sharesOf = {}, map.graph end
  local node = shares[b]
  if not node then
    node = {}
    shares[b] = node
    local ins, outs, plain, B = {}, {}, true, map.positions[b]
    for o, e in pairs(map.graph[b] or {}) do
      if not e.oneWay then plain = false break end
      local P = map.positions[o]
      local dx, dy = P.x - B.x, P.y - B.y
      local len = sqrt(dx * dx + dy * dy) + 1e-6
      local list = e.inNode == o and ins or outs
      list[#list + 1] = {id = o, x = dx / len, y = dy / len, n = max(1, #(e.lanes or '+'))}
    end
    if plain and (#ins == 1 and #outs > 1 or #outs == 1 and #ins > 1) then
      local split = #outs > 1
      local many, one = split and outs or ins, (split and ins or outs)[1]
      local sum, fits = 0, true
      for _, m in ipairs(many) do -- 0: straight on; > 0: to the left of whoever drives there
        m.angle = split and math.atan2(-one.x * m.y + one.y * m.x, -one.x * m.x - one.y * m.y) or math.atan2(one.x * m.y - one.y * m.x, -(one.x * m.x + one.y * m.y))
        if abs(m.angle) > 0.8 then fits = false end
        sum = sum + m.n
      end
      table.sort(many, function(p, q) return p.angle > q.angle end)
      if fits and (sum == one.n or #many == 2 and sum > one.n and many[1].n <= one.n and many[2].n <= one.n) then
        local left = 0
        for k, m in ipairs(many) do
          local first = sum == one.n and left + 1 or k == 1 and 1 or one.n - m.n + 1 -- not enough lanes for all: they overlap in the middle
          local r = split and {n1 = one.n, n2 = m.n, from = first, to = first + m.n - 1, first = 1} or {n1 = m.n, n2 = one.n, from = 1, to = m.n, first = first}
          r.own = sum == one.n
          local from, to = split and one.id or m.id, split and m.id or one.id
          node[from] = node[from] or {}
          node[from][to] = r
          left = left + m.n
        end
      end
    end
  end
  return node[a] and node[a][c]
end

local function offsetPoint(map, ids, i, share)
  local p = map.positions[ids[i]]
  local dx, dy = 0, 0
  for k = i - 1, i do if ids[k] and ids[k + 1] then
    local q, r = map.positions[ids[k]], map.positions[ids[k + 1]]
    local x, y = r.x - q.x, r.y - q.y
    local l = math.sqrt(x * x + y * y) + 1e-9
    dx, dy = dx + x / l, dy + y / l
  end end
  local l = math.sqrt(dx * dx + dy * dy) + 1e-9
  local off = share * map.radius[ids[i]]
  return vec3(p.x + dy / l * off, p.y - dx / l * off, p.z)
end

-- All ways on from the road a -> b, each with a weight.
local function branches(map, t, a, b, reach)
  local done, open = {}, {{ids = {a, b}, len = map.positions[b]:distance(t.pos), w = 1}}
  while open[1] do
    local p = table.remove(open)
    local at, from = p.ids[#p.ids], p.ids[#p.ids - 1]
    if p.len >= reach or #p.ids >= MAX_NODES then done[#done + 1] = p
    else
      local din = (map.positions[at] - map.positions[from]):z0():normalized()
      local ways, sum = {}, 0
      for c, e in pairs(map.graph[at]) do
        if c ~= from and legal(e, at) then
          local dout = (map.positions[c] - map.positions[at]):z0():normalized()
          local angle = math.atan2(din.x * dout.y - din.y * dout.x, din:dot(dout)) -- > 0 turns left
          local w = math.exp(-(angle / 0.75) ^ 2) + 0.06
          local mine, theirs = roadInfo(from, at), roadInfo(at, c)
          if mine and theirs then w = w * (mine.c == theirs.c and 1.6 or (theirs.c == 'service' or theirs.c == 'track') and 0.25 or 1) end
          w = w * math.max(0.1, e.drivability or 1)
          if math.abs(angle) > 0.35 then
            local toward = angle > 0 and -1 or 1 -- the game's indicator is -1 left, 1 right
            if t.signal and math.abs(t.signal) > 0.3 then w = w * ((t.signal > 0) == (toward > 0) and 8 or 0.2) end
            -- braking hard enough to make that turn? if it no longer can, it is not turning
            local corner = math.sqrt(LATERAL * 9)
            local need = (t.speed * t.speed - corner * corner) / (2 * math.max(3, p.len))
            if need > 4.5 then w = w * 0.04 elseif need > 1.2 and t.accel > -0.4 then w = w * 0.35 elseif t.accel < -1 and need > 0 then w = w * 2 end
          elseif t.signal and math.abs(t.signal) > 0.3 and p.len < 40 then w = w * 0.35 end
          ways[#ways + 1] = {id = c, w = w, len = map.positions[c]:distance(map.positions[at])}
          sum = sum + w
        end
      end
      if #ways == 0 then p.deadEnd = true done[#done + 1] = p end
      for _, way in ipairs(ways) do
        local share = p.w * way.w / sum
        if share > 0.03 then
          local ids = {} for i, id in ipairs(p.ids) do ids[i] = id end
          ids[#ids + 1] = way.id
          open[#open + 1] = {ids = ids, len = p.len + way.len, w = share}
        end
      end
    end
  end
  table.sort(done, function(x, y) return x.w > y.w end)
  local total = 0
  for i = 1, math.min(#done, MAX_PATHS) do total = total + done[i].w end
  for i = #done, MAX_PATHS + 1, -1 do done[i] = nil end
  for _, p in ipairs(done) do p.p = p.w / total end
  return done
end

local function coast(t) -- not on a road, or crashed: carry on and slow down
  local points, pos, v = {}, vec3(t.pos), t.speed
  local dir = t.speed > 0.5 and t.vel:normalized() or vec3(t.dir)
  for i = 1, HORIZON / STEP do v = math.max(0, v - 1.0 * STEP) pos = pos + dir * (v * STEP) points[i] = {pos = pos, speed = v} end
  return {{p = 1, points = points, offRoad = true}}
end

-- leader(t) may return the gap (m) and speed of the vehicle in front of t.
function M.predict(t, leader, seconds) -- seconds: how far ahead, when the usual few are not enough
  local horizon = seconds or HORIZON
  local map = mapmgr.mapData
  if not map then return coast(t) end
  local a, b, gap = mapmgr.findBestRoad(t.pos, t.dir)
  if not a then return coast(t) end
  local pa, pb = map.positions[a], map.positions[b]
  if (pb - pa):dot(t.dir) < 0 then a, b, pa, pb = b, a, pb, pa end
  local d = (pb - pa):z0():normalized()
  local x = clamp(t.pos:xnormOnLine(pa, pb), 0, 1)
  local radius = lerp(map.radius[a], map.radius[b], x)
  if gap > radius + 2.5 or d:dot(t.dir) < 0.5 or t.vel:dot(t.dir) < -0.5 then return coast(t) end
  local aside = (t.pos - pa):dot(vec3(d.y, -d.x, 0)) / math.max(radius, 1) -- place on the road, -1 left edge .. 1 right edge

  if t.stoppedSince and (t.hazard or t.damage and t.damage > 1500) then
    local points = {} for i = 1, HORIZON / STEP do points[i] = {pos = vec3(t.pos), speed = 0} end
    return {{p = 1, points = points, stopped = true}}
  end

  local paths = branches(map, t, a, b, t.speed * horizon + 25)
  local gapAhead, leadSpeed
  if leader then gapAhead, leadSpeed = leader(t) end
  for _, path in ipairs(paths) do
    local ids, line, at = path.ids, {}, {}
    line[1], at[1] = vec3(t.pos), 0
    local share = aside
    for i = 2, #ids do
      local r = ids[i + 1] and M.lanesInto(ids[i - 1], ids[i], ids[i + 1])
      if r then -- it stays in its lane, which now lies elsewhere on the road
        local before = r.n2 < r.n1 and offsetPoint(map, ids, i, share)
        local q = (clamp(share, -1, 1) + 1) * 0.5 * r.n1
        local k = clamp(math.floor(q) + 1, r.from, r.to)
        share = (r.first + k - r.from - 1 + clamp(q - k + 1, 0, 1)) / r.n2 * 2 - 1
        local e, p = map.graph[ids[i]][ids[i + 1]], map.positions[ids[i]]
        local c, w = e.inPos or p, e.inRadius or map.radius[ids[i]]
        local d = (map.positions[ids[i + 1]] - p):z0():normalized()
        line[i] = before or vec3(c.x + d.y * share * w, c.y - d.x * share * w, p.z)
      else
        -- several lanes run into a single one: nobody stays at its edge, all of them make for the middle of it
        local e = ids[i + 1] and map.graph[ids[i]] and map.graph[ids[i]][ids[i + 1]]
        local before = map.graph[ids[i - 1]] and map.graph[ids[i - 1]][ids[i]]
        if e and before and e.oneWay and before.oneWay and #(e.lanes or '+') == 1 and #(before.lanes or '+') > 1 then share = share * 0.25 end
        line[i] = offsetPoint(map, ids, i, share)
      end
      at[i] = at[i - 1] + line[i]:distance(line[i - 1])
    end
    -- places that ask for a lower speed: {distance, speed}
    local slow = {}
    for i = 2, #ids - 1 do
      local u, w = (line[i] - line[i - 1]):z0():normalized(), (line[i + 1] - line[i]):z0():normalized()
      local turn = math.acos(clamp(u:dot(w), -1, 1))
      if turn > 0.08 and at[i] - at[i - 1] > 0.5 then
        local r = clamp((math.min(at[i] - at[i - 1], 30) + math.min(at[i + 1] - at[i], 30)) * 0.5 / turn, 5, 1000)
        slow[#slow + 1] = {at[i] - 2, math.sqrt(LATERAL * r)}
      end
    end
    for i = 2, #ids do
      local rule, official = M.approach(ids[i], ids[i - 1]), false
      eachSignal(ids[i - 1], ids[i], function(action, where)
        official = true
        local p, q = map.positions[ids[i - 1]], map.positions[ids[i]]
        local along = clamp(where:xnormOnLine(p, q), 0, 1) - (i == 2 and x or 0)
        local dist = at[i - 1] + along * p:distance(q)
        if along > 0 then
          if action == 2 or action == 1 and dist > t.speed * 2.5 then slow[#slow + 1] = {dist - 2, 0}
          elseif action == 3 then slow[#slow + 1] = {dist - 1, 1.5} end
        end
      end)
      if not official and rule and rule.f ~= 'guess' then
        if rule.r == 'stop' then slow[#slow + 1] = {at[i] - map.radius[ids[i]] - 2, 1.5}
        elseif rule.r == 'yield' and not rule.m then slow[#slow + 1] = {at[i] - map.radius[ids[i]], 5} end
      end
    end
    if path.deadEnd then slow[#slow + 1] = {at[#at] - 3, 0} end

    -- someone who would have to brake hard by now, and is not braking, does not mean to slow down there
    for k = #slow, 1, -1 do
      local need = (t.speed * t.speed - slow[k][2] ^ 2) / (2 * math.max(slow[k][1], 0.5))
      if slow[k][1] < 0 or need > 2.8 and t.accel > -0.35 * need then table.remove(slow, k) end
    end
    local info = roadInfo(a, b)
    local limit = info and info.l or map.graph[a][b].speedLimit or 14
    local wish = math.max(t.speed, math.min(limit, t.speed + 4)) -- it keeps its pace, or picks up towards the limit
    local s, v, acc, points, seg = 0, t.speed, clamp(t.accel or 0, -7, 3), {}, 1
    local parked = t.stoppedSince ~= nil
    local lead = gapAhead
    for i = 1, horizon / STEP do
      for _ = 1, 5 do
        local h = STEP / 5
        acc = acc * (1 - h / 1.2) -- what it is doing now fades out over about a second
        local want = clamp((wish - v) * 0.4, -1.5, 1) * math.min(1, i * STEP / 2)
        local aNow = acc + want * (acc < -0.5 and 0 or 1)
        for _, c in ipairs(slow) do
          local dist = c[1] - s
          if dist > -4 and v > c[2] then
            local need = (v * v - c[2] * c[2]) / (2 * math.max(dist, 0.5))
            if need > COMFORT_BRAKE * 0.7 then aNow = math.min(aNow, -math.min(need, 7)) end
          end
        end
        if lead then
          lead = lead + (leadSpeed - v) * h
          local safe = 2.5 + math.max(0, v * 1.1 + v * (v - leadSpeed) / (2 * math.sqrt(1.4 * 2.2)))
          aNow = math.min(aNow, 1.4 * (1 - (safe / math.max(lead, 0.5)) ^ 2))
        end
        if parked then aNow = 0 end
        v = math.max(0, v + clamp(aNow, -8, 3) * h)
        s = s + v * h
      end
      while seg < #line - 1 and s > at[seg + 1] do seg = seg + 1 end
      local k = (s - at[seg]) / math.max(at[seg + 1] - at[seg], 0.1)
      points[i] = {pos = lerp(line[seg], line[seg + 1], k), speed = v}
    end
    path.points = points
  end
  return paths
end

return M
