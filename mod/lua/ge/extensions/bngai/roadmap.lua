-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- Corrected road map: reads the signs placed in the scenery, classifies every road and works out speed limits
-- and who gives way. The game's own map is only read, never changed.
-- Travel direction matters everywhere, so results are stored per direction: M.edges[a][b] is the road from a to b.
local M = {}

local KMH = 1 / 3.6
local MPH = 0.44704
local nodes, neighbours, grid, signals, terrain
local CELL = 40

M.level = nil
M.edges = {}      -- [a][b] = {class, limit (m/s), limitFrom, urban, width, lanes}
M.approaches = {} -- [junction][from] = {rule = stop|yield|light|priority|right, from = sign|game|guess, pos = line position}
M.signs = {}      -- every sign understood, with the road it was tied to
M.stats = {}

-- What each kind of road is signed at when nothing else is known: Italian highway code, Californian practice.
-- `lane` is a country road too narrow for two cars side by side at speed, `alley` the same in town.
local DEFAULTS = {
  imperial = {motorway = 65 * MPH, highway = 55 * MPH, ramp = 45 * MPH, main = 45 * MPH, road = 40 * MPH, lane = 30 * MPH, avenue = 35 * MPH, street = 25 * MPH, alley = 15 * MPH, service = 15 * MPH, track = 20 * MPH},
  metric = {motorway = 130 * KMH, highway = 110 * KMH, ramp = 60 * KMH, main = 90 * KMH, road = 70 * KMH, lane = 50 * KMH, avenue = 50 * KMH, street = 50 * KMH, alley = 30 * KMH, service = 20 * KMH, track = 40 * KMH},
}
local RANK = {motorway = 8, highway = 7, ramp = 6, main = 5, avenue = 5, road = 4, street = 3.5, lane = 3, alley = 2.5, service = 2, track = 1}
local FAST = {motorway = true, highway = true}

------------------------------------------------------------------ graph helpers
local function edge(a, b) return nodes[a].links[b] or nodes[b].links[a] end
local function posOf(a, b) local e = edge(a, b) return e[e.inNode == a and 'inPos' or 'outPos'] or nodes[a].pos end
local function radiusOf(a, b) local e = edge(a, b) return e[e.inNode == a and 'inRadius' or 'outRadius'] or nodes[a].radius end
local function legal(a, b) local e = edge(a, b) return not e.oneWay or e.inNode == a end
local function lanes(e) return math.max(1, #(e.lanes or '+')) end
local function direction(a, b) return (nodes[b].pos - nodes[a].pos):z0():normalized() end
local function isJunction(n) return tableSize(neighbours[n]) >= 3 end

-- Straightest way on after a -> b. With `same`, only onto a road of the same class.
local function onward(a, b, same)
  local d, best, score = direction(a, b), nil, 0.5
  for c in pairs(neighbours[b]) do
    if c ~= a and legal(b, c) and (not same or M.edges[b][c].class == same) then
      local s = d:dot(direction(b, c))
      if s > score or s == score and best and c < best then best, score = c, s end
    end
  end
  return best, score
end

local function buildIndex()
  neighbours, grid = {}, {}
  for a in pairs(nodes) do neighbours[a] = {} end
  for a, n in pairs(nodes) do for b in pairs(n.links) do neighbours[a][b] = true neighbours[b][a] = true end end
  for a, set in pairs(neighbours) do for b in pairs(set) do if a < b then
    local p, q = posOf(a, b), posOf(b, a)
    local steps = math.max(1, math.ceil(p:distance(q) / (CELL / 2)))
    local last
    for i = 0, steps do
      local s = lerp(p, q, i / steps)
      local key = math.floor(s.x / CELL) .. ':' .. math.floor(s.y / CELL)
      if key ~= last then grid[key] = grid[key] or {} table.insert(grid[key], {a, b}) last = key end
    end
  end end end
end

-- Calls f(a, b, distance to the road edge, signed side offset for travel a -> b) for roads near p, in both legal directions.
local function eachRoadNear(p, reach, f)
  local seen = {}
  for x = math.floor((p.x - reach) / CELL), math.floor((p.x + reach) / CELL) do
    for y = math.floor((p.y - reach) / CELL), math.floor((p.y + reach) / CELL) do
      for _, e in ipairs(grid[x .. ':' .. y] or {}) do
        if not seen[e] then
          seen[e] = true
          local a, b = e[1], e[2]
          local pa, pb = posOf(a, b), posOf(b, a)
          local t = clamp(p:xnormOnLine(pa, pb), 0, 1)
          local c = lerp(pa, pb, t)
          if math.abs(c.z - p.z) < 7 then
            local gap = (p - c):z0():length() - lerp(radiusOf(a, b), radiusOf(b, a), t)
            if gap <= reach then
              local d = direction(a, b)
              local side = (p - c):dot(vec3(d.y, -d.x, 0)) -- > 0: on the right when driving a -> b
              if legal(a, b) then f(a, b, gap, side, d, t) end
              if legal(b, a) then f(b, a, gap, -side, -d, 1 - t) end
            end
          end
        end
      end
    end
  end
end

------------------------------------------------------------------ signs
local function understand(shape)
  local s = shape:lower():match('([^/\\]+)%.%a+$')
  if not s or not (s:find('sign') or s:find('stop') or s:find('yield') or s:find('limit') or s:find('speed')) then return end
  if s:find('ahead') or s:find('warn') or s:find('bus') or s:find('camera') or s:find('cam$') or s:find('pit') or s:find('wheel') or s:find('advisory') or s:find('signal') then return end
  local value = tonumber(s:match('speed[_%-]?limit[_%-]?(%d%d+)$') or s:match('(%d+)[_%-]speed[_%-]?limit') or s:match('speed[_%-]?(%d+)$') or s:match('limit[_%-]?(%d%d+)$'))
  if value and value >= 5 and value <= 140 and value % 5 == 0 then return 'limit', value end
  local dist = tonumber(s:match('sign_dist_(%d+)m'))
  if dist then return 'dist', dist end
  if s:find('no_overtaking_end') then return 'overtakeEnd' end
  if s:find('no_overtaking') then return 'noOvertake' end
  if s:find('stop') then return 'stop' end
  if s:find('yield') or s:find('give_?way') then return 'yield' end
end

local function readSigns()
  local list = {}
  for _, id in ipairs(scenetree.findClassObjects('TSStatic')) do
    local o = scenetree.findObject(id)
    local shape = o and o.shapeName and tostring(o.shapeName)
    if shape then
      local kind, value = understand(shape)
      if kind then
        local r = quat(o:getRotation())
        list[#list + 1] = {kind = kind, value = value, shape = shape:lower():match('([^/\\]+)$'), pos = vec3(o:getPosition()), x = (r * vec3(1, 0, 0)):z0():normalized(), y = (r * vec3(0, 1, 0)):z0():normalized()}
      end
    end
  end
  -- A give-way or stop sign with a distance plate announces the junction, it is not at it.
  for _, s in ipairs(list) do if s.kind == 'yield' or s.kind == 'stop' then
    for _, d in ipairs(list) do if d.kind == 'dist' and d.pos:distance(s.pos) < 2.5 then s.ahead = d.value end end
  end end
  for i = #list, 1, -1 do if list[i].kind == 'dist' then table.remove(list, i) end end
  return list
end

local function junctionAhead(a, b, t, reach)
  local left = (1 - t) * nodes[a].pos:distance(nodes[b].pos)
  local from, at = a, b
  while left <= reach do
    if isJunction(at) then return at, from, left end
    local n = onward(from, at)
    if not n then return end
    left = left + nodes[at].pos:distance(nodes[n].pos)
    from, at = at, n
  end
end

local REACH = {stop = 9, yield = 9, limit = 8, noOvertake = 8, overtakeEnd = 8}
local GUARDS = {stop = true, yield = true}
-- The road a sign speaks to when its reader drives along `travel`, or nil.
local function roadFor(sign, travel)
  local best
  local kerb = map.getRoadRules().rightHandDrive and -1 or 1
  eachRoadNear(sign.pos, REACH[sign.kind], function(a, b, gap, side, d, t)
    local facing = d:dot(travel)
    if facing < 0.7 or edge(a, b).drivability < 0.3 then return end
    local score = math.max(0, gap) + (1 - facing) * 12 + (side * kerb > 0 and 0 or 7) + (gap < -1.5 and 3 or 0)
    local node, from, dist
    if GUARDS[sign.kind] then
      node, from, dist = junctionAhead(a, b, t, sign.ahead and sign.ahead + 70 or 32)
      if sign.ahead then dist = 0 end
      if not node and not sign.ahead then
        -- the sign may stand slightly past the junction node of a wide crossing
        if isJunction(a) and t * nodes[a].pos:distance(nodes[b].pos) < 14 then
          local back, s = nil, 0.7
          for c in pairs(neighbours[a]) do if c ~= b and legal(c, a) and direction(c, a):dot(travel) > s then back, s = c, direction(c, a):dot(travel) end end
          if back then node, from, dist = a, back, 6 end
        end
      end
      if not node then return end
      score = score + dist * 0.12
    end
    if not best or score < best.score then best = {a = a, b = b, score = score, node = node, from = from, right = side * kerb > 0, gap = gap} end
  end)
  return best
end

local AXES = {
  {'+y', function(s) return s.y end}, {'-y', function(s) return -s.y end},
  {'+x', function(s) return s.x end}, {'-x', function(s) return -s.x end},
}
-- Mod maps bring their own sign models, so the readable side of each model is learned: it is the axis for which
-- most copies end up beside a road, on the correct side.
local function learnFacing(list)
  local groups = {}
  for _, s in ipairs(list) do groups[s.shape] = groups[s.shape] or {} table.insert(groups[s.shape], s) end
  local facing = {}
  for shape, group in pairs(groups) do
    local best
    for _, axis in ipairs(AXES) do
      local score = 0
      for _, s in ipairs(group) do
        local r = roadFor(s, axis[2](s))
        if r then score = score + (r.right and 1 or 0.2) - math.min(r.score, 20) * 0.01 end
      end
      if not best or score > best.score then best = {score = score, axis = axis} end
    end
    best.count = #group
    facing[shape] = best
  end
  -- a model seen only a few times borrows the axis that wins for the rest of the map
  local votes = {}
  for _, f in pairs(facing) do votes[f.axis[1]] = (votes[f.axis[1]] or 0) + f.score end
  local common for _, a in ipairs(AXES) do if not common or (votes[a[1]] or 0) > (votes[common[1]] or 0) then common = a end end
  for _, f in pairs(facing) do if f.count < 4 then f.axis = common end end
  return facing
end

------------------------------------------------------------------ road classes
-- Edges that are one and the same road: they carry straight on into each other with the same shape.
local function gatherRoads()
  local parent = {}
  local function id(a, b) return a < b and a .. '|' .. b or b .. '|' .. a end
  local function find(x) while parent[x] ~= x do parent[x] = parent[parent[x]] x = parent[x] end return x end
  for a, set in pairs(neighbours) do for b in pairs(set) do parent[id(a, b)] = id(a, b) end end
  for n, set in pairs(neighbours) do
    local arms = {}
    for m in pairs(set) do arms[#arms + 1] = {m = m, d = direction(n, m), e = edge(n, m), w = radiusOf(n, m)} end
    table.sort(arms, function(x, y) return x.m < y.m end)
    local pairsOf = {}
    for i = 1, #arms do for k = i + 1, #arms do
      local x, y = arms[i], arms[k]
      local straight = -x.d:dot(y.d)
      local same = (x.e.oneWay or false) == (y.e.oneWay or false) and (x.e.type or 'public') == (y.e.type or 'public')
        and math.abs(x.e.drivability - y.e.drivability) < 0.15 and math.abs(lanes(x.e) - lanes(y.e)) <= 1 and math.max(x.w, y.w) / math.min(x.w, y.w) < 1.45
      if same and (#arms == 2 and straight > 0 or straight > 0.86) then pairsOf[#pairsOf + 1] = {straight, x.m, y.m} end
    end end
    table.sort(pairsOf, function(p, q) return p[1] > q[1] end)
    local used = {}
    for _, p in ipairs(pairsOf) do if not used[p[2]] and not used[p[3]] then
      used[p[2]], used[p[3]] = true, true
      parent[find(id(n, p[2]))] = find(id(n, p[3]))
    end end
  end
  local roads, of = {}, {}
  for a, set in pairs(neighbours) do for b in pairs(set) do if a < b then
    local root = find(id(a, b))
    local g = roads[root]
    if not g then g = {id = root, edges = {}, len = 0, width = 0, driv = 0, dirt = 0, paved = 0, centre = 0, solid = 0, parking = 0, lanes = 0} roads[root] = g end
    local e, p, q = edge(a, b), nodes[a].pos, nodes[b].pos
    local len = p:distance(q)
    local w = radiusOf(a, b) + radiusOf(b, a)
    local mid = (p + q) * 0.5
    local surface = terrain.surface(mid)
    local centre, solid = false, false
    for _, l in ipairs(terrain.section(mid, direction(a, b), w * 0.5 + 1)) do
      if math.abs(l[1]) < w * 0.12 + 0.2 and not e.oneWay then centre = true solid = solid or l[2] ~= 'dashed' end
    end
    g.edges[#g.edges + 1] = {a, b, len, mid}
    g.len, g.width, g.driv, g.lanes = g.len + len, g.width + w * len, g.driv + e.drivability * len, g.lanes + lanes(e) * len
    if surface then g[surface] = g[surface] + len end
    if centre then g.centre = g.centre + len end
    if solid then g.solid = g.solid + len end
    if terrain.hasKind(mid, w * 0.5 + 6, 'parking') >= 3 then g.parking = g.parking + len end
    g.oneWay, g.private = e.oneWay or false, (e.type or 'public') == 'private'
    of[a] = of[a] or {} of[b] = of[b] or {}
    of[a][b], of[b][a] = {g = g, centre = centre, solid = solid}, {g = g, centre = centre, solid = solid}
  end end end
  for _, g in pairs(roads) do g.width, g.driv, g.lanes, g.centre, g.solid, g.dirt, g.paved, g.parking = g.width / g.len, g.driv / g.len, g.lanes / g.len, g.centre / g.len, g.solid / g.len, g.dirt / g.len, g.paved / g.len, g.parking / g.len end
  return roads, of
end

-- Town or country, from the buildings along the road, averaged over 300 m so that it does not flicker.
local function findTowns()
  local raw = {}
  for a, set in pairs(neighbours) do for b in pairs(set) do if a < b then
    local p = (nodes[a].pos + nodes[b].pos) * 0.5
    raw[#raw + 1] = {p = p, n = math.min(12, terrain.builtUp(p, 65)), a = a, b = b, len = math.min(nodes[a].pos:distance(nodes[b].pos), 60)}
  end end end
  local cells = {}
  for _, x in ipairs(raw) do local k = math.floor(x.p.x / 100) .. ':' .. math.floor(x.p.y / 100) cells[k] = cells[k] or {} table.insert(cells[k], x) end
  local out = {}
  for _, x in ipairs(raw) do
    local sum, total, cx, cy = 0, 0, math.floor(x.p.x / 100), math.floor(x.p.y / 100)
    for i = -1, 1 do for j = -1, 1 do for _, o in ipairs(cells[(cx + i) .. ':' .. (cy + j)] or {}) do
      local d = (o.p - x.p):z0():length()
      if d < 110 then local w = o.len * (1 - d / 130) sum = sum + o.n * w total = total + w end
    end end end
    local v = sum / math.max(total, 0.01)
    out[x.a] = out[x.a] or {} out[x.b] = out[x.b] or {}
    out[x.a][x.b], out[x.b][x.a] = v, v
  end
  return out
end

-- How far a one-way road runs, forward and back, without meeting two-way traffic, lights or stops; and how much it bends.
local function freeRun(a, b)
  local function clean(n)
    for c in pairs(neighbours[n]) do
      local e = edge(n, c)
      if not e.oneWay and e.drivability >= 0.7 and (e.type or 'public') ~= 'private' then return false end
    end
    return true
  end
  local len, bend = nodes[a].pos:distance(nodes[b].pos), 0
  for _, back in ipairs({false, true}) do
    local from, at, run, seen = back and b or a, back and a or b, 0, {}
    while run < 1500 and not seen[at] and clean(at) do
      seen[at] = true
      local best, score = nil, 0.5
      for c in pairs(neighbours[at]) do
        if c ~= from and edge(at, c).oneWay and (back and legal(c, at) or not back and legal(at, c)) then
          local v = direction(from, at):dot(direction(at, c))
          if v > score then best, score = c, v end
        end
      end
      if not best then break end
      local s = back and {best, at} or {at, best}
      if signals[s[1]] and signals[s[1]][s[2]] then break end
      bend = bend + math.acos(clamp(score, -1, 1))
      run = run + nodes[at].pos:distance(nodes[best].pos)
      from, at = at, best
    end
    len = len + run
  end
  return len, bend
end

-- Zones drawn by hand over the pictures: {poly = {{x, y}, ...}, urban =, class =, limit = km/h, only = {class = true}}
local function inside(poly, p)
  local hit, j = false, #poly
  for i = 1, #poly do
    local a, b = poly[i], poly[j]
    if (a[2] > p.y) ~= (b[2] > p.y) and p.x < (b[1] - a[1]) * (p.y - a[2]) / (b[2] - a[2]) + a[1] then hit = not hit end
    j = i
  end
  return hit
end
local function eachInZones(zones, f)
  for _, z in ipairs(zones or {}) do
    local only
    if z.only then only = {} for _, c in ipairs(z.only) do only[c] = true end end
    for a, set in pairs(M.edges) do for b, q in pairs(set) do
      local mid = (nodes[a].pos + nodes[b].pos) * 0.5
      if (not only or only[q.class]) and (not z.below or mid.z < z.below) and (not z.above or mid.z > z.above) and inside(z.poly, mid) then f(q, z) end
    end end
  end
end

local TOWN = 3.0
local function classify(zones)
  M.edges = {}
  local town = findTowns()
  local roads, of = gatherRoads()
  M.roads = roads
  for _, g in pairs(roads) do
    if g.driv < 0.55 and g.paved > 0.5 and g.dirt < 0.2 then g.base = 'service'
    elseif g.driv < 0.55 or g.dirt > 0.5 and g.dirt > g.paved then g.base = 'track'
    elseif g.private then g.base = 'service'
    elseif g.parking > 0.4 and g.len < 400 then g.base = 'service'
    elseif g.oneWay and (g.lanes >= 1.6 or g.width >= 6.8) then
      -- judged where the road runs freest
      local best = 0
      for i = 1, #g.edges, math.max(1, math.floor(#g.edges / 12)) do
        local e = g.edges[i]
        local a, b = e[1], e[2]
        if not legal(a, b) then a, b = b, a end
        local len, bend = freeRun(a, b)
        if bend / len < 0.010 then best = math.max(best, len) end
      end
      g.free = best
      g.base = best >= 900 and (g.lanes >= 2.6 and 'motorway' or 'highway') or 'dual'
    else g.base = 'plain' end
  end

  for a, set in pairs(neighbours) do
    M.edges[a] = {}
    for b in pairs(set) do if legal(a, b) then
      local e, x = edge(a, b), of[a][b]
      local g, u = x.g, town[a][b] >= TOWN
      for _, z in ipairs(zones or {}) do if z.urban ~= nil and inside(z.poly, (nodes[a].pos + nodes[b].pos) * 0.5) then u = z.urban end end
      local w = radiusOf(a, b) + radiusOf(b, a)
      local class = g.base
      if class == 'dual' then class = u and 'avenue' or 'main'
      elseif class == 'plain' then
        local wide = g.lanes >= 2.6
        if u then class = wide and 'avenue' or g.width < 4.3 and not g.oneWay and 'alley' or 'street'
        else class = (wide or g.width >= 6.2) and 'main' or (g.width >= 4.8 or g.oneWay) and 'road' or 'lane' end
      end
      M.edges[a][b] = {class = class, urban = u, town = town[a][b], width = w, lanes = lanes(e), oneWay = e.oneWay or false, road = g, centre = x.centre, solid = x.solid}
    end end
  end
  M.of = of

  -- Both carriageways are the same kind of road.
  local twins = {}
  for a, set in pairs(M.edges) do for b, r in pairs(set) do
    if r.oneWay and not FAST[r.class] and r.lanes >= 2 and r.class ~= 'track' and r.class ~= 'service' then
      local d, mid, twin, clean = direction(a, b), (nodes[a].pos + nodes[b].pos) * 0.5, nil, true
      eachRoadNear(mid, 30, function(c, e, _, _, dir) local q = M.edges[c][e] if q and FAST[q.class] and dir:dot(d) < -0.9 then twin = q.class end end)
      for _, n in ipairs({a, b}) do for c in pairs(neighbours[n]) do local e = edge(n, c) if not e.oneWay and e.drivability >= 0.7 then clean = false end end end
      if twin and clean and not (signals[a] and signals[a][b]) then twins[#twins + 1] = {r, twin} end
    end
  end end
  for _, t in ipairs(twins) do t[1].class = t[2] end

  -- Short pieces between two pieces of motorway belong to it.
  for _ = 1, 4 do
    local change = {}
    for a, set in pairs(M.edges) do for b, r in pairs(set) do
      if r.oneWay and not FAST[r.class] and r.class ~= 'track' and r.lanes >= 2 then
        local before, after
        for c in pairs(neighbours[a]) do local q = M.edges[c][a] if q and FAST[q.class] and direction(c, a):dot(direction(a, b)) > 0.95 then before = q.class end end
        for c, q in pairs(M.edges[b]) do if FAST[q.class] and direction(a, b):dot(direction(b, c)) > 0.95 then after = q.class end end
        if before and after then change[#change + 1] = {r, before} end
      end
    end end
    for _, t in ipairs(change) do t[1].class = t[2] end
  end

  -- Single-lane one-way roads that join or leave a motorway are its slip roads.
  local queue = {}
  for a, set in pairs(M.edges) do for b, r in pairs(set) do if FAST[r.class] then queue[#queue + 1] = {a, 0} queue[#queue + 1] = {b, 0} end end end
  local seen, i = {}, 1
  while queue[i] do
    local at, dist = queue[i][1], queue[i][2]
    i = i + 1
    if not seen[at] then
      seen[at] = true
      for c in pairs(neighbours[at]) do
        local r = M.edges[at][c] or M.edges[c][at]
        local len = nodes[at].pos:distance(nodes[c].pos)
        if r and r.oneWay and not FAST[r.class] and r.class ~= 'track' and r.class ~= 'service' and r.lanes == 1 and dist + len < 900 then
          r.class = 'ramp'
          queue[#queue + 1] = {c, dist + len}
        end
      end
    end
  end
end

-- Between two junctions a road is one thing: the kind covering most of the stretch wins, and a short stretch
-- between two equal ones takes their kind.
local function smooth()
  local stretches, at_ = {}, {}
  for a, set in pairs(M.edges) do for b, r in pairs(set) do
    if not at_[r] and (isJunction(a) or tableSize(neighbours[a]) == 1) then
      local run, sum, from, at, len = {}, {}, a, b, 0
      while true do
        local q = M.edges[from][at]
        if not q or at_[q] then break end
        run[#run + 1] = q
        at_[q] = run
        local l = nodes[from].pos:distance(nodes[at].pos)
        len = len + l
        sum[q.class] = (sum[q.class] or 0) + l
        if isJunction(at) then break end
        local n for c in pairs(neighbours[at]) do if c ~= from then n = c end end
        if not n then break end
        from, at = at, n
      end
      -- long stretches may really enter or leave a town; short ones are one thing
      if len < 500 then
        local best for c, l in pairs(sum) do if not best or l > sum[best] then best = c end end
        for _, q in ipairs(run) do q.class = best end
      end
      run.len, run.first, run.second, run.last, run.before = len, a, b, at, from
      stretches[#stretches + 1] = run
    end
  end end
  for _ = 1, 3 do for _, run in ipairs(stretches) do
    if run.len < 160 and run[1] then
      local before, after
      for c in pairs(neighbours[run.first]) do local q = M.edges[c][run.first] if q and c ~= run.second and q.road == run[1].road then before = q.class end end
      for c, q in pairs(M.edges[run.last] or {}) do if c ~= run.before and q.road == run[#run].road then after = q.class end end
      if before and before == after and before ~= run[1].class then for _, q in ipairs(run) do q.class = before end end
    end
  end end
end

------------------------------------------------------------------ speed limits
local function storedLimits()
  -- Limits a map author really wrote; the game mixes them with its own guesses in map.nodes.
  local written = {}
  for _, name in ipairs(scenetree.findClassObjects('DecalRoad')) do
    local road = scenetree.findObject(name)
    local v = road and tonumber(road.speedLimit)
    if v and v > 0 and (tonumber(road.drivability) or 0) > 0 then
      for i = 0, road:getNodeCount() - 1 do written[#written + 1] = {pos = vec3(road:getNodePosition(i)), limit = v} end
    end
  end
  return written
end

local function applyLimits(signs, skipSign, skipStored)
  local unit = M.units == 'metric' and KMH or MPH
  -- A sign marks an exception, so it never changes what unsigned roads are worth: those follow the highway code.
  local default = DEFAULTS[M.units]
  M.defaults = default
  for a, set in pairs(M.edges) do for b, r in pairs(set) do r.limit, r.limitFrom = default[r.class], 'guess' end end
  if not skipStored then
    local index = {}
    for _, w in ipairs(M.written) do
      local key = math.floor(w.pos.x / 10) .. ':' .. math.floor(w.pos.y / 10)
      index[key] = index[key] or {} table.insert(index[key], w)
    end
    local function near(p, limit)
      for i = -1, 1 do for j = -1, 1 do
        for _, w in ipairs(index[(math.floor(p.x / 10) + i) .. ':' .. (math.floor(p.y / 10) + j)] or {}) do
          if math.abs(w.limit - limit) < 0.05 and w.pos:squaredDistance(p) < 9 then return true end
        end
      end end
    end
    for a, set in pairs(M.edges) do for b, r in pairs(set) do
      local v = edge(a, b).speedLimit
      if near(posOf(a, b), v) or near(posOf(b, a), v) then r.limit, r.limitFrom, r.written = v, 'map', v end
    end end
  end
  -- A sign holds in its driving direction until the next sign or a different kind of road.
  local starts = {}
  for _, s in ipairs(signs) do if s.kind == 'limit' and s.road and s ~= skipSign then
    starts[s.road.a] = starts[s.road.a] or {} starts[s.road.a][s.road.b] = s
  end end
  for a, set in pairs(starts) do for b, s in pairs(set) do
    local from, at, len, class = a, b, 0, M.edges[a][b].class
    local value, seen = s.value * unit, {}
    -- A low limit out in the country guards one spot (a bend, a crossing), not the whole road.
    local reach = not M.edges[a][b].urban and not FAST[class] and value < default[class] * 0.72 and 500 or 4000
    while len < reach do
      local r = M.edges[from][at]
      if seen[from .. '>' .. at] or len > 0 and starts[from] and starts[from][at] then break end
      seen[from .. '>' .. at] = true
      if r.limitFrom ~= 'map' then r.limit, r.limitFrom = value, 'sign' end
      len = len + nodes[from].pos:distance(nodes[at].pos)
      local n = onward(from, at, class)
      if not n then break end
      -- In Europe a limit ends at the next junction with a public road; in America it holds until the next sign.
      if M.units == 'metric' and not FAST[class] and isJunction(at) then
        local arms = 0
        for c in pairs(neighbours[at]) do local e = edge(at, c) if e.drivability >= 0.7 and (e.type or 'public') ~= 'private' then arms = arms + 1 end end
        if arms >= 3 and len > 12 then break end
      end
      from, at = at, n
    end
  end end
  -- the other direction of a signed two-way road carries the same limit unless told otherwise
  for a, set in pairs(M.edges) do for b, r in pairs(set) do
    local q = M.edges[b][a]
    if r.limitFrom == 'guess' and q and (q.limitFrom == 'sign' or q.limitFrom == 'map') then r.limit, r.limitFrom = q.limit, 'other side' end
  end end
  -- and so does the other carriageway of a motorway
  local found = {}
  for a, set in pairs(M.edges) do for b, r in pairs(set) do
    if FAST[r.class] and r.limitFrom == 'guess' then
      local d = direction(a, b)
      eachRoadNear((nodes[a].pos + nodes[b].pos) * 0.5, 30, function(c, e, _, _, dir)
        local q = M.edges[c][e]
        if q and FAST[q.class] and q.limitFrom == 'sign' and dir:dot(d) < -0.9 then found[r] = q.limit end
      end)
    end
  end end
  for r, v in pairs(found) do r.limit, r.limitFrom = v, 'other side' end
  -- The two carriageways of one road share the higher of their guesses.
  found = {}
  for a, set in pairs(M.edges) do for b, r in pairs(set) do
    if r.oneWay and r.limitFrom == 'guess' and r.lanes >= 2 and r.class ~= 'service' and r.class ~= 'track' then
      local d = direction(a, b)
      eachRoadNear((nodes[a].pos + nodes[b].pos) * 0.5, 14, function(c, e, _, _, dir)
        local q = M.edges[c][e]
        if q and q.oneWay and q.lanes >= 2 and q.limitFrom == 'guess' and dir:dot(d) < -0.95 and q.limit > r.limit then found[r] = math.max(found[r] or 0, q.limit) end
      end)
    end
  end end
  for r, v in pairs(found) do r.limit = v end
  -- Nobody signs a faster stretch of a few metres between two slow ones.
  for a, set in pairs(M.edges) do for b, r in pairs(set) do
    if r.limitFrom == 'guess' then
      local before
      for c in pairs(neighbours[a]) do local q = c ~= b and M.edges[c][a] if q and q.limitFrom ~= 'guess' and q.limit < r.limit and direction(c, a):dot(direction(a, b)) > 0.7 then before = q.limit end end
      if before then
        local run, from, at, len, after = {r}, a, b, nodes[a].pos:distance(nodes[b].pos), nil
        while len < 180 do
          local n = onward(from, at)
          local q = n and M.edges[at][n]
          if not q then break end
          if q.limitFrom ~= 'guess' then after = q.limit break end
          run[#run + 1] = q
          len = len + nodes[at].pos:distance(nodes[n].pos)
          from, at = at, n
        end
        if after and after < r.limit then for _, q in ipairs(run) do q.limit, q.limitFrom = math.max(before, after), 'other side' end end
      end
    end
  end end
end

------------------------------------------------------------------ who gives way
-- Trust, best first: a light, the sign that really stands there, the paint on the road, the game's own list, a guess.
local TRUST = {light = 5, correction = 6, sign = 4, paint = 3, game = 2, guess = 1}
local INSIDE = 20 -- metres: links this short between two junction nodes lie inside one crossing

-- Roundabouts: closed one-way loops of up to 260 m that turn the way the country drives. M.rings = {{nodes in driving order}, ...}
local function findRings()
  M.rings = {}
  local rule = map.getRoadRules and map.getRoadRules() or {}
  local way = rule.rightHandDrive and -1 or 1 -- the ring turns left where people drive on the right
  local used = {}
  for start, set in pairs(neighbours) do if not used[start] then
    local open, steps = {}, 0
    for b in pairs(set) do if edge(start, b).oneWay and legal(start, b) then open[#open + 1] = {ids = {start, b}, len = nodes[start].pos:distance(nodes[b].pos), turn = 0} end end
    while open[1] and steps < 600 do
      steps = steps + 1
      local p = table.remove(open)
      local a, b = p.ids[#p.ids - 1], p.ids[#p.ids]
      local d = direction(a, b)
      for c in pairs(neighbours[b]) do if c ~= a and edge(b, c).oneWay and legal(b, c) then
        local e = direction(b, c)
        local t = math.atan2(d.x * e.y - d.y * e.x, d:dot(e)) * way
        local len = p.len + nodes[b].pos:distance(nodes[c].pos)
        if t > -0.15 and t < 1.3 and len < 260 and #p.ids < 40 then
          if c == start then
            local f = direction(p.ids[1], p.ids[2])
            local total = p.turn + t + math.atan2(e.x * f.y - e.y * f.x, e:dot(f)) * way
            local area = 0 -- round: a block of houses with one-way streets all round it is no roundabout
            for i, id in ipairs(p.ids) do local u, v = nodes[id].pos, nodes[p.ids[i % #p.ids + 1]].pos area = area + (u.x * v.y - v.x * u.y) * 0.5 end
            if len > 25 and math.abs(total - 2 * math.pi) < 0.4 and 4 * math.pi * math.abs(area) / (len * len) > 0.87 then
              for _, id in ipairs(p.ids) do used[id] = #M.rings + 1 end
              M.rings[#M.rings + 1] = p.ids
              open = {}
              break
            end
          elseif not used[c] then
            local ids = {} for i, id in ipairs(p.ids) do ids[i] = id end
            ids[#ids + 1] = c
            open[#open + 1] = {ids = ids, len = len, turn = p.turn + t}
          end
        end
      end end
    end
  end end
  return used
end

-- A roundabout is one slow road all the way round, whatever arrives there.
local ringOf
local function slowRings()
  ringOf = findRings()
  for _, r in ipairs(M.rings) do for i, a in ipairs(r) do
    local q = M.edges[a][r[i % #r + 1]]
    if q then q.ring = true end
    if q and RANK[q.class] > RANK.road then q.class = 'road' end
  end end
end
local function limitRings()
  for _, r in ipairs(M.rings) do for i, a in ipairs(r) do
    local q = M.edges[a][r[i % #r + 1]]
    if q and q.limitFrom ~= 'sign' then q.limit, q.limitFrom = math.min(q.limit, M.units == 'imperial' and 25 * MPH or 40 * KMH), 'roundabout' end
  end end
end

local function applyRules(signs)
  M.approaches = {}
  local function set(node, from, rule, source, line)
    if not (neighbours[node] and neighbours[node][from]) or not legal(from, node) then return end
    M.approaches[node] = M.approaches[node] or {}
    local old = M.approaches[node][from]
    if old and TRUST[old.from] >= TRUST[source] then old.line = old.line or line return end
    M.approaches[node][from] = {rule = rule, from = source, line = line or old and old.line}
  end
  -- Metres before the junction node of a point beside the road.
  local function before(node, from, p) return math.max(0, (nodes[node].pos - p):dot(direction(from, node))) end

  local gameStops = {}
  for a, t in pairs(signals) do for b, l in pairs(t) do for _, i in ipairs(l) do
    if nodes[a] and nodes[b] and neighbours[a][b] and legal(a, b) then
      local node, from = b, a
      if not isJunction(b) then local n, f = junctionAhead(a, b, 0.5, 40) if n then node, from = n, f end end
      if i.action == 3 then gameStops[#gameStops + 1] = {node, from, before(node, from, i.pos)} else set(node, from, 'light', 'light', before(node, from, i.pos)) end
    end
  end end end
  for _, s in ipairs(signs) do if GUARDS[s.kind] and s.road then
    set(s.road.node, s.road.from, s.kind, s.shape == 'correction' and 'correction' or 'sign', not s.ahead and before(s.road.node, s.road.from, s.pos) or nil)
  end end

  -- Paint: teeth across the lane mean give way, a thick bar means stop. It also tells exactly where to wait.
  if terrain.stats then
    -- Bars around a signalled crossing belong to its lights.
    local lit = {}
    for node, t in pairs(M.approaches) do for _, k in pairs(t) do if k.from == 'light' then lit[#lit + 1] = nodes[node].pos break end end end
    local function atLights(p) for _, q in ipairs(lit) do if q:squaredDistance(p) < 35 * 35 then return true end end end
    -- Nobody paints a stop bar on a road for the sake of a driveway.
    local function realJunction(node)
      local arms = 0
      for c in pairs(neighbours[node]) do local q = M.edges[node][c] or M.edges[c][node] if q and q.class ~= 'track' and q.class ~= 'service' then arms = arms + 1 end end
      return arms >= 3
    end
    for node, set_ in pairs(neighbours) do if isJunction(node) then for from in pairs(set_) do
      local q = M.edges[from][node]
      if q and edge(from, node).drivability >= 0.6 and (realJunction(node) or q.class == 'service' or q.class == 'track') and not atLights(nodes[node].pos) then
      local far = isJunction(from) and nodes[from].pos:distance(nodes[node].pos) or 24
      local d, half = direction(from, node), radiusOf(node, from)
      local best
      for _, x in ipairs(terrain.across(nodes[node].pos, d, half, 24, 1)) do
        local onLane = edge(from, node).oneWay or x.side > -half * 0.2
        local kind = x.kind == 'teeth' and 'yield' or (x.kind == 'thick' or x.kind == 'solid' and x.w >= 0.28) and x.len < half * 2.4 and 'stop'
        -- the paint belongs to this road only if the road itself runs over it
        if kind and onLane and -x.along <= far and (not best or x.along > best.along) then best = {rule = kind, along = x.along} end
      end
      if best then
        local known = M.approaches[node] and M.approaches[node][from]
        if known then known.line = -best.along known.painted = best.rule
        else set(node, from, best.rule, 'paint', -best.along) end
      end
      end
    end end end
  end

  -- The game's own stops count only where the scenery is silent: where real signs stand, they are the whole truth.
  local silent = {}
  for _, g in ipairs(gameStops) do
    local spoken = false
    for _, k in pairs(M.approaches[g[1]] or {}) do if k.from == 'sign' or k.from == 'paint' or k.from == 'correction' then spoken = true end end
    if not spoken then silent[#silent + 1] = g end
  end
  for _, g in ipairs(silent) do set(g[1], g[2], 'stop', 'game', g[3]) end

  -- In America two crossing roads that both have a stop make an all-way stop.
  if M.units == 'imperial' then
    for node, t in pairs(M.approaches) do
      local all = false
      for f, k in pairs(t) do for g, l in pairs(t) do if k.rule == 'stop' and l.rule == 'stop' and math.abs(direction(f, node):dot(direction(g, node))) < 0.5 then all = true end end end
      if all and tableSize(neighbours[node]) >= 4 then for f in pairs(neighbours[node]) do set(node, f, 'stop', 'guess') end end
    end
  end

  -- whoever is in a roundabout goes first, whoever comes to it waits; a sign or a light that is really there says it better
  local rings = ringOf
  for node, ring in pairs(rings) do if isJunction(node) then
    for from in pairs(neighbours[node]) do set(node, from, rings[from] == ring and 'priority' or 'yield', 'guess') end
  end end

  for node, set_ in pairs(neighbours) do if isJunction(node) then
    local arms, signed, light = {}, false, false
    for from in pairs(set_) do
      local r = M.edges[from][node]
      if r then arms[#arms + 1] = {from = from, r = r, d = direction(from, node)} end
      local known = M.approaches[node] and M.approaches[node][from]
      if known then signed = signed or known.rule ~= 'light' light = light or known.rule == 'light' end
    end
    for _, arm in ipairs(arms) do
      if not (M.approaches[node] and M.approaches[node][arm.from]) then
        local rule = 'right'
        local inside = isJunction(arm.from) and nodes[arm.from].pos:distance(nodes[node].pos) < INSIDE
        local controlled = false
        if inside then for c in pairs(neighbours[arm.from]) do local k = M.approaches[arm.from] and M.approaches[arm.from][c] if k and k.from ~= 'guess' then controlled = true end end end
        if controlled then rule = 'inside'
        elseif light then rule = 'inside'
        elseif signed then rule = 'priority'
        else
          -- the arm that runs straight through on the bigger road keeps going, the others give way
          local function weight(x)
            local through, bigger, equal = 0, 0, 0
            for c in pairs(set_) do if c ~= x.from then
              if direction(node, c):dot(x.d) > 0.87 then through = 1 end
              local q = M.edges[c][node] or M.edges[node][c]
              if q and RANK[q.class] > RANK[x.r.class] then bigger = bigger + 1 elseif q and math.abs(RANK[q.class] - RANK[x.r.class]) < 0.3 then equal = equal + 1 end
            end end
            -- a road that merely bends here stays one road
            if bigger == 0 and equal == 1 then through = 1 end
            return RANK[x.r.class] * 2 + math.min(x.r.width, 16) * 0.15 + through * 1.5
          end
          local mine, best = weight(arm), 0
          for _, o in ipairs(arms) do if o ~= arm and (math.abs(o.d:dot(arm.d)) < 0.9 or arm.r.oneWay and o.r.oneWay) then best = math.max(best, weight(o)) end end
          if best - mine > 1 then rule = 'yield' elseif mine - best > 1 then rule = 'priority' end
        end
        set(node, arm.from, rule, 'guess')
      end
    end
  end end

  -- Two one-way roads that run together side by side are no crossroads: nobody slows down for a look there. One keeps going,
  -- the one from the right fits in at speed, as from a slip road.
  local FAST = {motorway = true, highway = true, dual = true, ramp = true}
  for node, t in pairs(M.approaches) do
    local a, b = next(t)
    local c, d
    if a then c, d = next(t, a) end
    if c and not next(t, c) then
      local q, r = M.edges[a][node], M.edges[c][node]
      local da, dc = direction(a, node), direction(c, node)
      if q and r and q.oneWay and r.oneWay and (FAST[q.class] or FAST[r.class]) and da:dot(dc) > 0.7 then
        if b.rule == 'right' and d.rule == 'right' then
          local side = nodes[a].pos - nodes[c].pos
          if side.x * dc.y - side.y * dc.x > 0 then b.rule, d.rule = 'yield', 'priority' else b.rule, d.rule = 'priority', 'yield' end
        end
        b.merge, d.merge = b.rule == 'yield' or nil, d.rule == 'yield' or nil
      end
    end
  end
end

-- Where crossing the middle line to overtake is allowed.
local function applyOvertaking(signs)
  for a, set in pairs(M.edges) do for b, r in pairs(set) do
    r.pass = not r.oneWay and not r.solid and r.width >= 5.2 and not r.urban or r.oneWay and r.lanes >= 2
  end end
  for _, s in ipairs(signs) do if s.kind == 'noOvertake' and s.road then
    local from, at, len = s.road.a, s.road.b, 0
    while from and at and len < 2500 do
      M.edges[from][at].pass = false
      local stop = false
      for _, e in ipairs(signs) do if e.kind == 'overtakeEnd' and e.road and e.road.a == from and e.road.b == at then stop = true end end
      if stop then break end
      len = len + nodes[from].pos:distance(nodes[at].pos)
      from, at = at, onward(from, at)
    end
  end end
end

------------------------------------------------------------------ manual corrections
-- One optional file per map: {"signs": [{"kind":"stop","pos":[x,y,z],"travel":[x,y]}], "ignore": [[x,y,z]],
-- "roads": [{"pos":[x,y,z],"class":"motorway","limit":100}]} with limits in km/h.
local function corrections() return jsonReadFile('/lua/ge/extensions/bngai/maps/' .. M.level .. '.json') or {} end
M.unitsFor = function(info)
  local c = tostring(info and info.country or ''):lower()
  return (c:find('united states') or c:find('usa') or c:find('us$') or c:find('united kingdom')) and 'imperial' or 'metric'
end

-- Tracks and service lanes that lead nowhere (building sites, back yards): the game must not make traffic appear there.
-- Only the copy in memory is touched, and put back when the mod is unloaded.
local function restoreSpurs()
  for e, d in pairs(M.spurs or {}) do e.drivability = d end
  M.spurs = {}
end
local SPUR = {track = true, service = true, alley = true}
-- Roads of the map that lead straight up or down a bank, or a flight of stairs: two roads that only pass close to each other were joined there.
-- The ground itself says so: more than 42 % over 2.5 m. The steepest street in the world has 35.
local BANK = 0.42
local function closeBanks()
  local n, from = 0, vec3()
  for a, set in pairs(M.edges) do for b, r in pairs(set) do
    local p, q = nodes[a].pos, nodes[b].pos
    local len = math.sqrt((q.x - p.x) ^ 2 + (q.y - p.y) ^ 2)
    if a < b or not (M.edges[b] or {})[a] then
      local steep, h1, h2 = false, nil, nil
      if len > 2 and SPUR[r.class] then
        local step = len / math.max(1, math.floor(len / 1.25 + 0.5))
        local z = p.z
        for s = 0, len + 0.01, step do
          from:set(p.x + (q.x - p.x) * s / len, p.y + (q.y - p.y) * s / len, z + 1.5)
          local h = be:getSurfaceHeightBelow(from)
          if h < z - 4 then h = p.z + (q.z - p.z) * s / len end -- a hole in the ground, or a bridge that is not solid
          if h2 and math.abs(h - h2) > BANK * 2 * step then steep = true break end
          h2, h1, z = h1, h, h
        end
      end
      if steep then
        n = n + 1
        r.bank = true
        if (M.edges[b] or {})[a] then M.edges[b][a].bank = true end
        for _, e in ipairs({nodes[a].links[b] or false, nodes[b].links[a] or false}) do if e and not M.spurs[e] then M.spurs[e] = e.drivability e.drivability = math.min(e.drivability, 0.05) end end
      end
    end
  end end
  return n
end
local function closeSpurs()
  local degree, queue, n = {}, {}, 0
  local function bank(a, b) local q = (M.edges[a] or {})[b] or (M.edges[b] or {})[a] return q and q.bank end
  for a, set in pairs(neighbours) do degree[a] = 0 for b in pairs(set) do if not bank(a, b) then degree[a] = degree[a] + 1 end end if degree[a] == 1 then queue[#queue + 1] = a end end
  local gone = {}
  while #queue > 0 do
    local a = table.remove(queue)
    if not gone[a] then
      for b in pairs(neighbours[a]) do if not gone[b] and not bank(a, b) then
        local q = (M.edges[a] or {})[b] or (M.edges[b] or {})[a]
        if q and SPUR[q.class] then
          gone[a] = true
          for _, e in ipairs({nodes[a].links[b] or false, nodes[b].links[a] or false}) do if e and not M.spurs[e] then M.spurs[e] = e.drivability e.drivability = math.min(e.drivability, 0.25) n = n + 1 end end
          degree[b] = degree[b] - 1
          if degree[b] == 1 then queue[#queue + 1] = b end
        end
      end end
    end
  end
  return n
end

function M.build()
  local clock = hptimer()
  M.restoreSpurs()
  M.level = getCurrentLevelIdentifier()
  nodes, signals = map.getMap().nodes, core_trafficSignals.getMapNodeSignals() or {}
  if not nodes or not next(nodes) then return false end
  M.units = M.unitsFor(core_levels.getLevelByName(M.level))
  extensions.load('bngai_terrain')
  terrain = bngai_terrain
  terrain.read()
  buildIndex()
  local fix = corrections()
  local signs = readSigns()
  for _, p in ipairs(fix.ignore or {}) do
    local at = vec3(p[1], p[2], p[3])
    for i = #signs, 1, -1 do if signs[i].pos:distance(at) < 3 then table.remove(signs, i) end end
  end
  local facing = learnFacing(signs)
  for _, s in ipairs(signs) do s.travel = facing[s.shape].axis[2](s) end
  for _, f in ipairs(fix.signs or {}) do signs[#signs + 1] = {kind = f.kind, value = f.value, shape = 'correction', pos = vec3(f.pos[1], f.pos[2], f.pos[3]), travel = vec3(f.travel[1], f.travel[2], 0):normalized()} end
  for _, s in ipairs(signs) do
    -- a model that hardly ever stands beside a road is scenery (stacks of spare signs), not signage
    local f = facing[s.shape]
    if not f or f.count < 4 or f.score / f.count > 0.25 then s.road = roadFor(s, s.travel) end
  end
  M.signs = signs
  classify(fix.zones)
  smooth()
  slowRings()
  eachInZones(fix.zones, function(q, z) if z.class then q.class = z.class end end)
  for _, f in ipairs(fix.roads or {}) do eachRoadNear(vec3(f.pos[1], f.pos[2], f.pos[3]), 0, function(a, b) if f.class then M.edges[a][b].class = f.class end end) end
  -- A sign turned askew on the corner of a junction speaks to the smallest road arriving there.
  local spoken = {}
  for _, s in ipairs(signs) do if s.road and GUARDS[s.kind] then spoken[s.road.node .. '<' .. s.road.from] = true end end
  M.moved = {}
  -- One that seems to stop a big road right where a small one joins it from the same side was meant for the small one.
  for _, s in ipairs(signs) do if s.road and GUARDS[s.kind] and s.shape ~= 'correction' then
    local node, from = s.road.node, s.road.from
    local q = M.edges[from] and M.edges[from][node]
    local through = false
    for c in pairs(neighbours[node]) do if c ~= from and direction(node, c):dot(direction(from, node)) > 0.87 then through = true end end
    if q and through then
      local small
      eachRoadNear(s.pos, 20, function(x, y) for _, e in ipairs({{x, y}, {y, x}}) do
        local a, b = e[1], e[2]
        local o = M.edges[a] and M.edges[a][b]
        if o and isJunction(b) and nodes[b].pos:distance(s.pos) < 26 and RANK[q.class] - RANK[o.class] >= 1.9 and direction(a, b):dot(s.travel) > 0.2 and not spoken[b .. '<' .. a] then
          local joins = false
          for c, w in pairs(M.edges[b]) do if RANK[w.class] >= RANK[q.class] - 0.5 then joins = true end end
          if joins then small = {a = a, b = b, node = b, from = a, corner = true} end
        end
      end end)
      if small then
        M.moved[#M.moved + 1] = {s.kind, s.pos.x, s.pos.y, q.class, M.edges[small.a][small.b].class}
        spoken[node .. '<' .. from] = nil spoken[small.node .. '<' .. small.from] = true
        s.road = small
      end
    end
  end end
  for _, s in ipairs(signs) do if GUARDS[s.kind] and not s.road and not s.ahead then
    local best
    eachRoadNear(s.pos, 20, function(x, y) for _, e in ipairs({{x, y}, {y, x}}) do
      local a, b = e[1], e[2]
      if isJunction(b) and legal(a, b) and M.edges[a][b] and nodes[b].pos:distance(s.pos) < 24 and not spoken[b .. '<' .. a] then
        local f = direction(a, b):dot(s.travel)
        local score = f - RANK[M.edges[a][b].class] * 0.15
        if f > 0.35 and (not best or score > best.score) then best = {a = a, b = b, node = b, from = a, score = score, corner = true} end
      end
    end end)
    if best then s.road = best spoken[best.node .. '<' .. best.from] = true end
  end end
  M.written = storedLimits()
  applyLimits(signs)
  limitRings()
  for _, f in ipairs(fix.roads or {}) do if f.limit then eachRoadNear(vec3(f.pos[1], f.pos[2], f.pos[3]), 0, function(a, b) M.edges[a][b].limit, M.edges[a][b].limitFrom = f.limit * KMH, 'correction' end) end end
  eachInZones(fix.zones, function(q, z) if z.limit then q.limit, q.limitFrom = z.limit * KMH, 'correction' end end)
  applyRules(signs)
  applyOvertaking(signs)
  local c2 = hptimer()
  local banks = closeBanks()
  M.msBanks = c2:stop()
  local closed = closeSpurs()

  local st = {level = M.level, units = M.units, km = {}, limitFrom = {}, rules = {}, signs = {}, tied = {}, facing = {}, spurs = closed, banks = banks, rings = #M.rings}
  for a, set in pairs(M.edges) do for b, r in pairs(set) do
    local km = nodes[a].pos:distance(nodes[b].pos) / 1000
    st.km[r.class] = (st.km[r.class] or 0) + km
    st.limitFrom[r.limitFrom] = (st.limitFrom[r.limitFrom] or 0) + km
  end end
  for _, t in pairs(M.approaches) do for _, p in pairs(t) do local k = p.rule .. '/' .. p.from st.rules[k] = (st.rules[k] or 0) + 1 end end
  for _, s in ipairs(signs) do st.signs[s.kind] = (st.signs[s.kind] or 0) + 1 if s.road then st.tied[s.kind] = (st.tied[s.kind] or 0) + 1 end end
  for k, f in pairs(facing) do st.facing[k] = f.axis[1] .. ' ' .. string.format('%.1f/%d', f.score, f.count) end
  st.defaults = {} for k, v in pairs(M.defaults) do st.defaults[k] = v * 3.6 end
  st.ms = clock:stop()
  M.share()
  M.stats = st
  return st
end

-- Hands the corrected map to every vehicle, in the compact form they read.
function M.share()
  local e, p = {}, {}
  for a, set in pairs(M.edges) do e[a] = {} for b, r in pairs(set) do e[a][b] = {c = r.class, l = r.limit, u = r.urban or nil, p = r.pass or nil, w = r.width, n = r.lanes, m = r.centre or nil, o = r.ring, b = r.bank} end end
  for n, set in pairs(M.approaches) do p[n] = {} for f, r in pairs(set) do p[n][f] = {r = r.rule, f = r.from, d = r.line, m = r.merge} end end
  be:sendToMailbox('bngaiMap', lpack.encodeBinWorkBuffer({edges = e, approaches = p}))
end

------------------------------------------------------------------ checks against what map authors wrote
function M.audit()
  local out = {}
  -- 1. official stops: did reading the scenery find the same approach?
  local official, found, wrong, extra = 0, 0, 0, 0
  local stops = {}
  for a, t in pairs(signals) do for b, l in pairs(t) do for _, i in ipairs(l) do if i.action == 3 and nodes[a] and nodes[b] then stops[#stops + 1] = {pos = i.pos, d = direction(a, b)} end end end end
  local missing = {}
  for _, o in ipairs(stops) do
    official = official + 1
    local near, right
    for _, s in ipairs(M.signs) do if s.kind == 'stop' and s.pos:distance(o.pos) < 22 then
      near = true
      if s.road and direction(s.road.from, s.road.node):dot(o.d) > 0.7 then right = true end
    end end
    if right then found = found + 1 elseif near then wrong = wrong + 1 missing[#missing + 1] = string.format('%.0f,%.0f', o.pos.x, o.pos.y) end
  end
  for _, s in ipairs(M.signs) do if s.kind == 'stop' and s.road then
    local ok for _, o in ipairs(stops) do if s.pos:distance(o.pos) < 25 and direction(s.road.from, s.road.node):dot(o.d) > 0.7 then ok = true end end
    if not ok then extra = extra + 1 end
  end end
  out.stops = {official = official, sameApproach = found, signNearButOtherApproach = wrong, noSignNear = official - found - wrong, readButNotOfficial = extra, disagree = missing}

  -- 2. limits written by the author, compared with what we would have said without them, and with the game's own formula
  local errOurs, errGame, km = 0, 0, 0
  local list = {}
  for a, set in pairs(M.edges) do for b, r in pairs(set) do if r.written then list[#list + 1] = {a, b, r.written} end end end
  applyLimits(M.signs, nil, true)
  local metric = settings.getValue('uiUnitLength') ~= 'imperial'
  local steps = metric and {30, 50, 60, 80, 100, 120} or {20, 35, 40, 50, 60, 70}
  for _, w in ipairs(list) do
    local e = edge(w[1], w[2])
    local auto = 19.444 * clamp((((radiusOf(w[1], w[2]) + radiusOf(w[2], w[1])) * 0.5 * (e.oneWay and 2 or 1) + 5) / 8) * e.drivability, 0.4, 2) * (metric and 3.6 or 2.24)
    local game = steps[1] for _, v in ipairs(steps) do if v <= auto then game = v end end
    game = game / (metric and 3.6 or 2.24)
    local len = nodes[w[1]].pos:distance(nodes[w[2]].pos)
    errOurs = errOurs + math.abs(M.edges[w[1]][w[2]].limit - w[3]) * 3.6 * len
    errGame = errGame + math.abs(game - w[3]) * 3.6 * len
    km = km + len
  end
  if km > 0 then out.written = {km = km / 1000, meanErrorOurs = errOurs / km, meanErrorGame = errGame / km} end

  -- 3. each limit sign hidden in turn: what would we have said there?
  local sum, sumGame, n = 0, 0, 0
  local unit = M.units == 'metric' and KMH or MPH
  for _, s in ipairs(M.signs) do if s.kind == 'limit' and s.road then
    applyLimits(M.signs, s, true)
    sum = sum + math.abs(M.edges[s.road.a][s.road.b].limit - s.value * unit) * 3.6
    sumGame = sumGame + math.abs(edge(s.road.a, s.road.b).speedLimit - s.value * unit) * 3.6
    n = n + 1
  end end
  if n > 0 then out.hiddenSign = {signs = n, meanErrorOurs = sum / n, meanErrorGame = sumGame / n} end
  applyLimits(M.signs)

  -- 4. signs hidden: would the guess make signed approaches give way?
  local real = M.approaches
  local keep = signals
  signals = {}
  applyRules({})
  local agree, total = 0, 0
  for node, t in pairs(real) do for from, p in pairs(t) do if (p.rule == 'stop' or p.rule == 'yield') and p.from ~= 'guess' then
    total = total + 1
    local g = M.approaches[node] and M.approaches[node][from]
    if g and g.rule == 'yield' then agree = agree + 1 end
  end end end
  signals = keep
  M.approaches = real
  out.guessedRules = {signed = total, guessGivesWay = agree}
  return out
end

-- Everything a drawing needs, one row per road and direction.
function M.dump(file)
  local rows = {}
  for a, set in pairs(M.edges) do for b, r in pairs(set) do
    local p, q = posOf(a, b), posOf(b, a)
    rows[#rows + 1] = {p.x, p.y, q.x, q.y, r.class, r.limit * 3.6, r.limitFrom, r.width, r.lanes, r.oneWay, edge(a, b).speedLimit * 3.6, r.town, r.solid and 2 or r.centre and 1 or 0, edge(a, b).drivability}
  end end
  local rules = {}
  for n, t in pairs(M.approaches) do for f, r in pairs(t) do if nodes[n] and nodes[f] then local d = direction(f, n) rules[#rules + 1] = {nodes[n].pos.x, nodes[n].pos.y, d.x, d.y, r.rule, r.from} end end end
  local signs = {}
  for _, g in ipairs(M.signs) do signs[#signs + 1] = {g.pos.x, g.pos.y, g.kind, g.value or 0, g.road ~= nil, g.travel and g.travel.x or 0, g.travel and g.travel.y or 0, g.pos.z} end
  jsonWriteFile(file, {edges = rows, rules = rules, signs = signs})
end

M.restoreSpurs = restoreSpurs
function M.onExtensionUnloaded() restoreSpurs() end
function M.onNavgraphReloaded() if M.level then M.build() end end
return M
